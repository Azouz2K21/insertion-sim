//! The control loop: cycle the bus, read the devices, step the controller, latch its outputs.

use hal::thread::{HalError, ThreadHal, ThreadStatus};
use thread_robot::{Controller, Inputs};

/// Run until the controller has held Done or SafeStop long enough; returns its last status.
pub async fn run(
    hal: &mut impl ThreadHal,
    controller: &mut Controller,
) -> Result<ThreadStatus, HalError> {
    loop {
        match hal.cycle().await {
            Ok(_) | Err(HalError::FrameLost { .. }) => {}
            Err(error) => return Err(error),
        }
        let inputs = Inputs {
            encoders: hal.encoders(),
            drives: hal.drive_status(),
            depth: hal.depth(),
            force: hal.needle_force(),
            camera: hal.camera(),
            map: hal.surface_map(),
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
