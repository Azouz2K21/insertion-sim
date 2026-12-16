//! gRPC bus client: implements every `hal::thread` trait over the `ThreadBus.Cycle` stream.

use hal::thread::{
    Bus, Camera, CameraReading, Clock, CycleInfo, DepthReading, DepthSensor, Diagnostics,
    DriveStatus, EncoderReading, ForceReading, HalError, NeedleForce, StageCommand, StageDrives,
    StageEncoders, SurfaceMap, Target, ThreadStatus, Vessel, AXES,
};
use proto::thread::v1::thread_bus_client::ThreadBusClient;
use proto::thread::v1::{Command, SensorFrame};
use std::time::Duration;
use tokio::sync::mpsc;
use tokio_stream::wrappers::ReceiverStream;
use tonic::transport::Channel;
use tonic::Streaming;

/// The bus: command k goes out, frame k comes back; readings are those of the last frame.
pub struct GrpcBus {
    client: ThreadBusClient<Channel>,
    stream: Option<(mpsc::Sender<Command>, Streaming<SensorFrame>)>,
    seq: u64,
    command: StageCommand,
    status: ThreadStatus,
    now: Duration,
    encoders: [EncoderReading; AXES],
    drives: [DriveStatus; AXES],
    depth: DepthReading,
    force: ForceReading,
    camera: CameraReading,
    map: Option<(u32, SurfaceMap)>,
}

fn disconnected(why: impl ToString) -> HalError {
    HalError::Disconnected(why.to_string())
}

fn ns(v: u64) -> Duration {
    Duration::from_nanos(v)
}

impl GrpcBus {
    pub async fn connect(addr: String) -> Result<Self, HalError> {
        Ok(GrpcBus {
            client: ThreadBusClient::connect(addr).await.map_err(disconnected)?,
            stream: None,
            seq: 0,
            command: StageCommand::default(),
            status: ThreadStatus::default(),
            now: Duration::ZERO,
            encoders: Default::default(),
            drives: Default::default(),
            depth: DepthReading::default(),
            force: ForceReading::default(),
            camera: CameraReading::default(),
            map: None,
        })
    }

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

    fn read(&mut self, frame: SensorFrame) -> Result<(), HalError> {
        if frame.encoders.len() != AXES || frame.drives.len() != AXES {
            return Err(disconnected(format!(
                "frame {} does not carry {AXES} axes",
                frame.seq
            )));
        }
        self.encoders = std::array::from_fn(|a| EncoderReading {
            counts: frame.encoders[a].counts,
            valid: frame.encoders[a].valid,
        });
        self.drives = std::array::from_fn(|a| DriveStatus {
            enabled: frame.drives[a].enabled,
            force_limited: frame.drives[a].force_limited,
            force_n: frame.drives[a].force_n,
        });
        let d = frame.depth.unwrap_or_default();
        self.depth = DepthReading {
            valid: d.valid,
            gap_um: d.gap_um,
            stamp: ns(d.stamp_ns),
            count: d.count,
        };
        let f = frame.needle_force.unwrap_or_default();
        self.force = ForceReading {
            force_mn: f.force_mn,
            stamp: ns(f.stamp_ns),
        };
        let c = frame.camera.unwrap_or_default();
        if c.valid {
            let offset: [f64; 2] = c
                .tissue_offset_px
                .as_slice()
                .try_into()
                .map_err(|_| disconnected("camera offset needs u and v"))?;
            self.camera = CameraReading {
                valid: true,
                stamp: ns(c.stamp_ns),
                count: c.count,
                tissue_offset_px: offset,
                placed: c.placed,
            };
        }
        if let Some(m) = c.map {
            let origin: [f64; 2] = m
                .origin_um
                .as_slice()
                .try_into()
                .map_err(|_| disconnected("map origin needs x and y"))?;
            let map = SurfaceMap {
                um_per_px: m.um_per_px,
                origin_um: origin,
                targets: m
                    .targets
                    .iter()
                    .map(|t| Target {
                        id: t.id,
                        u_px: t.u_px,
                        v_px: t.v_px,
                        depth_um: t.depth_um,
                    })
                    .collect(),
                vessels: m
                    .vessels
                    .iter()
                    .map(|v| Vessel {
                        u_px: v.u_px.clone(),
                        v_px: v.v_px.clone(),
                        radius_px: v.radius_px,
                    })
                    .collect(),
                threads: m.threads,
            };
            self.map = Some((c.map_version, map));
        }
        Ok(())
    }
}

impl Bus for GrpcBus {
    async fn cycle(&mut self) -> Result<CycleInfo, HalError> {
        let seq = self.seq;
        let s = &self.status;
        let command = Command {
            seq,
            axis_velocity: self.command.velocity.to_vec(),
            drives_enabled: self.command.enabled,
            status: Some(proto::thread::v1::ControllerStatus {
                state: s.state.clone(),
                fault: s.fault.clone(),
                target: s.target,
                mode: s.mode.clone(),
                surface_ref_um: s.surface_ref_um,
                surface_vel_ref_um_s: s.surface_vel_ref_um_s,
                tip_ref_um: s.tip_ref_um,
                depth_est_um: s.depth_est_um,
                cardiac_hz: s.cardiac_hz,
                respiratory_hz: s.respiratory_hz,
                gate_open: s.gate_open,
                innovation_um: s.innovation_um,
                stiffness_est_n_m: s.stiffness_est_n_m,
                skipped: s.skipped.clone(),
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
        self.now = ns(frame.sim_time_ns);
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

impl StageEncoders for GrpcBus {
    fn encoders(&self) -> [EncoderReading; AXES] {
        self.encoders
    }
}

impl StageDrives for GrpcBus {
    fn command(&mut self, cmd: &StageCommand) {
        self.command = *cmd;
    }
    fn drive_status(&self) -> [DriveStatus; AXES] {
        self.drives
    }
}

impl DepthSensor for GrpcBus {
    fn depth(&self) -> DepthReading {
        self.depth
    }
}

impl NeedleForce for GrpcBus {
    fn needle_force(&self) -> ForceReading {
        self.force
    }
}

impl Camera for GrpcBus {
    fn camera(&self) -> CameraReading {
        self.camera.clone()
    }
    fn surface_map(&self) -> Option<(u32, SurfaceMap)> {
        self.map.clone()
    }
}

impl Diagnostics for GrpcBus {
    fn publish_status(&mut self, status: &ThreadStatus) {
        self.status = status.clone();
    }
}
