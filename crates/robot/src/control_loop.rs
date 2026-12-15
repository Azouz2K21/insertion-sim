//! The control loop: cycle the bus, read the devices, step the controller, latch its outputs.

use controller::{Controller, Inputs};
use hal::{ControllerStatus, CycleInfo, Hal, HalError};

/// Run until the controller has held Done or SafeStop long enough; returns its last status.
pub async fn run(
    hal: &mut impl Hal,
    controller: &mut Controller,
) -> Result<ControllerStatus, HalError> {
    let (command, status) = controller.output();
    hal.command(&command);
    hal.publish_status(&status);
    loop {
        let (cycle, frame_lost) = match hal.cycle().await {
            Ok(cycle) => (cycle, false),
            Err(HalError::FrameLost { seq }) => (
                CycleInfo {
                    seq,
                    applied_command_seq: seq,
                },
                true,
            ),
            Err(error) => return Err(error),
        };
        let inputs = Inputs {
            cycle,
            frame_lost,
            encoders: hal.encoders(),
            drives: hal.drive_status(),
            wrench: hal.wrench(),
            target: hal.target(),
        };
        let now = hal.now();
        let (command, status) = controller.step(now, &inputs);
        hal.command(&command);
        hal.publish_status(&status);
        if controller.finished(now) {
            return Ok(status);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::GrpcBus;
    use crate::fake::{frame, serve};
    use controller::config::test_config;
    use proto::v1::SensorFrame;

    #[tokio::test]
    async fn encoder_failure_ends_in_safe_stop_with_drives_off() {
        let (addr, received) = serve(|command| {
            let mut frame = frame(command.seq);
            frame.encoders[3].valid = command.seq < 3;
            frame
        })
        .await;
        let mut bus = GrpcBus::connect(addr).await.unwrap();
        let config = test_config();
        let status = run(&mut bus, &mut Controller::new(&config)).await.unwrap();
        assert_eq!(
            (status.state.as_str(), status.fault.as_str()),
            ("SafeStop", "encoder_dropout")
        );
        let received = received.lock().unwrap();
        let held = (config.controller.end_hold_s / 0.002).round() as usize;
        assert_eq!(received.len(), 4 + held);
        let last = received.last().unwrap();
        assert!(!last.drives_enabled);
        assert_eq!(last.status.as_ref().unwrap().fault, "encoder_dropout");
    }

    #[tokio::test]
    async fn bus_errors_end_the_loop() {
        let (addr, _) = serve(|command| match command.seq {
            0 => frame(0),
            _ => SensorFrame {
                seq: 99,
                ..frame(0)
            },
        })
        .await;
        let mut bus = GrpcBus::connect(addr).await.unwrap();
        let result = run(&mut bus, &mut Controller::new(&test_config())).await;
        assert!(matches!(result, Err(HalError::Disconnected(_))));
    }
}
