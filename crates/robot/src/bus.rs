//! gRPC bus client: implements every `hal` trait over the `HardwareBus.Cycle` stream.

use hal::{
    Bus, Clock, ControllerStatus, CycleInfo, Diagnostics, DriveStatus, EncoderReading, Encoders,
    ForceTorqueSensor, HalError, MotorCommand, MotorDrivers, TargetReading, TargetTracker,
    WrenchReading, JOINTS,
};
use proto::v1::hardware_bus_client::HardwareBusClient;
use proto::v1::{Command, SensorFrame};
use std::time::Duration;
use tokio::sync::mpsc;
use tokio_stream::wrappers::ReceiverStream;
use tonic::transport::Channel;
use tonic::Streaming;

/// The bus: command k goes out, frame k comes back; readings are those of the last frame that arrived.
pub struct GrpcBus {
    client: HardwareBusClient<Channel>,
    stream: Option<(mpsc::Sender<Command>, Streaming<SensorFrame>)>,
    seq: u64,
    command: MotorCommand,
    status: ControllerStatus,
    now: Duration,
    encoders: [EncoderReading; JOINTS],
    drives: [DriveStatus; JOINTS],
    wrench: WrenchReading,
    target: TargetReading,
}

fn disconnected(why: impl ToString) -> HalError {
    HalError::Disconnected(why.to_string())
}

impl GrpcBus {
    /// Connect to the hardware at `addr`, e.g. `http://127.0.0.1:8300`.
    pub async fn connect(addr: String) -> Result<Self, HalError> {
        Ok(GrpcBus {
            client: HardwareBusClient::connect(addr)
                .await
                .map_err(disconnected)?,
            stream: None,
            seq: 0,
            command: MotorCommand::default(),
            status: ControllerStatus::default(),
            now: Duration::ZERO,
            encoders: Default::default(),
            drives: Default::default(),
            wrench: WrenchReading::default(),
            target: TargetReading::default(),
        })
    }

    /// Send command `seq` and wait for its frame; the stream opens with the first command already queued.
    async fn exchange(&mut self, command: Command) -> Result<SensorFrame, HalError> {
        let incoming = match &mut self.stream {
            Some((outgoing, incoming)) => {
                outgoing.send(command).await.map_err(disconnected)?;
                incoming
            }
            None => {
                let (outgoing, queue) = mpsc::channel(1);
                outgoing.send(command).await.map_err(disconnected)?;
                let incoming = self
                    .client
                    .cycle(ReceiverStream::new(queue))
                    .await
                    .map_err(disconnected)?
                    .into_inner();
                &mut self.stream.insert((outgoing, incoming)).1
            }
        };
        incoming
            .message()
            .await
            .map_err(disconnected)?
            .ok_or_else(|| disconnected("the hardware closed the bus"))
    }

    /// Take the readings of a frame that arrived.
    fn read(&mut self, frame: SensorFrame) -> Result<(), HalError> {
        let joints = |n: usize| match n {
            JOINTS => Ok(()),
            n => Err(disconnected(format!("frame {} has {n} joints", frame.seq))),
        };
        joints(frame.encoders.len())?;
        joints(frame.drives.len())?;
        let wrench = frame.wrench.unwrap_or_default();
        let target = frame.target.unwrap_or_default();
        self.encoders = std::array::from_fn(|i| EncoderReading {
            counts: frame.encoders[i].counts,
            valid: frame.encoders[i].valid,
        });
        self.drives = std::array::from_fn(|i| DriveStatus {
            enabled: frame.drives[i].enabled,
            torque_limited: frame.drives[i].torque_limited,
            torque_nm: frame.drives[i].torque_nm,
        });
        self.wrench = WrenchReading {
            force: array(&wrench.force)?,
            torque: array(&wrench.torque)?,
            stamp: Duration::from_nanos(wrench.stamp_ns),
        };
        // An invalid tracker sample may come without a pose.
        self.target = match target.valid {
            true => TargetReading {
                position: array(&target.position)?,
                quat_wxyz: array(&target.quat_wxyz)?,
                stamp: Duration::from_nanos(target.stamp_ns),
                valid: true,
            },
            false => TargetReading {
                valid: false,
                ..self.target
            },
        };
        Ok(())
    }
}

fn array<const N: usize>(values: &[f64]) -> Result<[f64; N], HalError> {
    values.try_into().map_err(|_| {
        disconnected(format!(
            "{} values in a frame field, expected {N}",
            values.len()
        ))
    })
}

impl Bus for GrpcBus {
    async fn cycle(&mut self) -> Result<CycleInfo, HalError> {
        let seq = self.seq;
        let command = Command {
            seq,
            joint_velocity: self.command.joint_velocity.to_vec(),
            drives_enabled: self.command.enabled,
            status: Some(proto::v1::ControllerStatus {
                state: self.status.state.clone(),
                fault: self.status.fault.clone(),
                tool_target: self.status.tool_target.to_vec(),
            }),
        };
        let frame = self.exchange(command).await?;
        if frame.seq != seq {
            return Err(disconnected(format!(
                "frame {} answers command {seq}",
                frame.seq
            )));
        }
        self.seq += 1;
        self.now = Duration::from_nanos(frame.sim_time_ns);
        if frame.frame_lost {
            return Err(HalError::FrameLost { seq });
        }
        let applied_command_seq = frame.applied_command_seq;
        self.read(frame)?;
        Ok(CycleInfo {
            seq,
            applied_command_seq,
        })
    }
}

impl Clock for GrpcBus {
    fn now(&self) -> Duration {
        self.now
    }
}

impl Encoders for GrpcBus {
    fn encoders(&self) -> [EncoderReading; JOINTS] {
        self.encoders
    }
}

impl MotorDrivers for GrpcBus {
    fn command(&mut self, cmd: &MotorCommand) {
        self.command = *cmd;
    }

    fn drive_status(&self) -> [DriveStatus; JOINTS] {
        self.drives
    }
}

impl ForceTorqueSensor for GrpcBus {
    fn wrench(&self) -> WrenchReading {
        self.wrench
    }
}

impl TargetTracker for GrpcBus {
    fn target(&self) -> TargetReading {
        self.target
    }
}

impl Diagnostics for GrpcBus {
    fn publish_status(&mut self, status: &ControllerStatus) {
        self.status = status.clone();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fake::{frame, serve};

    #[tokio::test]
    async fn frames_become_readings_and_commands_reach_the_bus() {
        let (addr, received) = serve(|command| frame(command.seq)).await;
        let mut bus = GrpcBus::connect(addr).await.unwrap();
        bus.command(&MotorCommand {
            joint_velocity: [0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
            enabled: true,
        });
        bus.publish_status(&ControllerStatus {
            state: "Approach".into(),
            ..Default::default()
        });
        assert_eq!(
            bus.cycle().await,
            Ok(CycleInfo {
                seq: 0,
                applied_command_seq: 0
            })
        );
        assert_eq!(
            bus.cycle().await,
            Ok(CycleInfo {
                seq: 1,
                applied_command_seq: 1
            })
        );
        assert_eq!(bus.now(), Duration::from_millis(4));
        assert_eq!(
            bus.encoders()[5],
            EncoderReading {
                counts: 15,
                valid: true
            }
        );
        assert_eq!(bus.wrench().force, [1.0, 2.0, 3.0]);
        assert_eq!(bus.target().stamp, Duration::from_millis(4));
        let received = received.lock().unwrap();
        assert_eq!(received.len(), 2);
        assert_eq!(
            received[1].joint_velocity,
            vec![0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        );
        assert_eq!(received[1].status.as_ref().unwrap().state, "Approach");
    }

    #[tokio::test]
    async fn a_lost_frame_keeps_the_previous_readings() {
        let (addr, _) = serve(|command| SensorFrame {
            frame_lost: command.seq == 1,
            ..frame(command.seq)
        })
        .await;
        let mut bus = GrpcBus::connect(addr).await.unwrap();
        bus.cycle().await.unwrap();
        let before = bus.encoders();
        assert_eq!(bus.cycle().await, Err(HalError::FrameLost { seq: 1 }));
        assert_eq!(bus.encoders(), before);
        assert_eq!(bus.now(), Duration::from_millis(4));
        assert_eq!(bus.cycle().await.unwrap().seq, 2);
    }

    #[tokio::test]
    async fn a_frame_for_another_command_is_an_error() {
        let (addr, _) = serve(|command| frame(command.seq + 1)).await;
        let mut bus = GrpcBus::connect(addr).await.unwrap();
        assert!(matches!(bus.cycle().await, Err(HalError::Disconnected(_))));
    }
}
