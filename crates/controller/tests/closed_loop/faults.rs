//! Each fault of the architecture table injected into the inputs during Approach: SafeStop names it.

use crate::plant::{run, Outcome, Plant};
use controller::config::test_config;
use controller::Inputs;
use hal::JOINTS;
use std::time::Duration;

const FROM: Duration = Duration::from_millis(500);
const MS: Duration = Duration::from_millis(1);

fn run_with(plant: &mut Plant, mut fault: impl FnMut(&mut Inputs, Duration)) -> Outcome {
    run(plant, 10.0, |inputs, now| {
        if now >= FROM {
            fault(inputs, now - FROM)
        }
    })
}

fn inject(fault: impl FnMut(&mut Inputs, Duration)) -> Outcome {
    run_with(&mut Plant::new(&test_config()), fault)
}

/// Stopped with the fault named, at rest; drives off only when a joint cannot be measured.
fn assert_safe_stop(out: &Outcome, fault: &str) {
    assert_eq!(
        (out.status.state.as_str(), out.status.fault.as_str()),
        ("SafeStop", fault)
    );
    assert_eq!(out.command.joint_velocity, [0.0; JOINTS]);
    assert_eq!(out.command.enabled, fault != "encoder_dropout");
}

#[test]
fn encoder_invalid() {
    assert_safe_stop(
        &inject(|inputs, _| inputs.encoders[2].valid = false),
        "encoder_dropout",
    );
}

#[test]
fn encoder_frozen() {
    let mut frozen = None;
    let out = inject(|inputs, _| {
        inputs.encoders[1].counts = *frozen.get_or_insert(inputs.encoders[1].counts)
    });
    assert_safe_stop(&out, "encoder_dropout");
}

#[test]
fn stuck_joint() {
    let mut plant = Plant::new(&test_config());
    plant.stuck = Some((1, FROM));
    assert_safe_stop(&run_with(&mut plant, |_, _| {}), "stuck_joint");
}

#[test]
fn ft_bias() {
    assert_safe_stop(
        &inject(|inputs, _| inputs.wrench.force[2] += 25.0),
        "ft_bias",
    );
}

#[test]
fn latency_spike_on_the_force_sensor() {
    assert_safe_stop(
        &inject(|inputs, _| inputs.wrench.stamp = inputs.wrench.stamp.saturating_sub(60 * MS)),
        "latency_spike",
    );
}

#[test]
fn latency_spike_on_the_tracker() {
    let mut held = None;
    assert_safe_stop(
        &inject(|inputs, _| inputs.target = *held.get_or_insert(inputs.target)),
        "latency_spike",
    );
}

#[test]
fn torque_limit() {
    assert_safe_stop(
        &inject(|inputs, _| inputs.drives[1].torque_limited = true),
        "torque_limit",
    );
}

#[test]
fn lost_frames() {
    assert_safe_stop(
        &inject(|inputs, t| inputs.frame_lost = t < 6 * MS),
        "message_loss",
    );
}

#[test]
fn dropped_commands() {
    let out = inject(|inputs, t| {
        if t < 6 * MS {
            inputs.cycle.applied_command_seq = inputs.cycle.seq - 1;
        }
    });
    assert_safe_stop(&out, "message_loss");
}

#[test]
fn two_lost_frames_are_tolerated() {
    let out = inject(|inputs, t| inputs.frame_lost = t < 4 * MS);
    assert_eq!(
        (out.status.state.as_str(), out.status.fault.as_str()),
        ("Done", "")
    );
}
