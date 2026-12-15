//! Closed loop against the kinematic fake plant: approach, align, insert into the moving socket.

use crate::plant::{run, Plant};
use controller::config::test_config;

#[test]
fn inserts_into_the_moving_socket() {
    let mut plant = Plant::new(&test_config());
    let out = run(&mut plant, 20.0, |_, _| {});
    println!(
        "t={:?} insert={:.2}s peak={:.1}N seat_err={:.2}mm lateral={:.2}mm",
        plant.now,
        out.insert_s,
        plant.peak_force_n,
        plant.seat_error() * 1e3,
        plant.max_lateral_m * 1e3
    );
    assert_eq!(out.status.state, "Done");
    assert_eq!(out.status.fault, "");
    assert!(plant.peak_force_n < 136.0);
    assert!(out.insert_s < 7.5);
    assert!(plant.seat_error() < 0.0005);
    assert!(plant.max_lateral_m < 0.002);
}

#[test]
fn stubbed_pin_aborts_on_force_and_backs_out() {
    let mut plant = Plant::new(&test_config());
    // The pre-charge pin engages 26 mm before the seat; stubbed, it meets the connector's float mount (150 N/mm).
    plant.jam = Some((plant.config.socket.seat_depth_m - 0.026, 1.5e5));
    let out = run(&mut plant, 20.0, |_, _| {});
    assert_eq!(
        (out.status.state.as_str(), out.status.fault.as_str()),
        ("SafeStop", "force_limit")
    );
    println!("jam peak={:.1}N", plant.peak_force_n);
    // 16 N of margin under the 136 N limit.
    assert!(plant.peak_force_n < 120.0);
    assert!(plant.axial_force() < plant.config.controller.release_force_n);
    assert_eq!(out.command.joint_velocity, [0.0; 6]);
}

#[test]
fn soft_jam_times_out_and_pulls_out() {
    let mut plant = Plant::new(&test_config());
    // A cocked payload wedging in the rails: the force settles at the push setpoint and never reaches the abort.
    plant.jam = Some((0.1, 5e3));
    let out = run(&mut plant, 20.0, |_, _| {});
    assert_eq!(
        (out.status.state.as_str(), out.status.fault.as_str()),
        ("SafeStop", "insert_timeout")
    );
    assert!(plant.peak_force_n < plant.config.controller.abort_force_n);
    assert!(plant.axial_force() < plant.config.controller.release_force_n);
    // The arm is healthy after a timeout, so it pulls the payload out of the moving socket.
    assert!(plant.depth() < 0.0, "depth {}", plant.depth());
    assert_eq!(out.command.joint_velocity, [0.0; 6]);
}

/// Stopped 40 mm into the moving socket by a fault at 4 s; `fault` alters the inputs from then on.
fn stop_in_the_socket(fault: impl Fn(&mut controller::Inputs)) -> (Plant, crate::plant::Outcome) {
    let mut plant = Plant::new(&test_config());
    let out = run(&mut plant, 20.0, |inputs, now| {
        if now.as_secs_f64() >= 4.0 {
            fault(inputs)
        }
    });
    (plant, out)
}

#[test]
fn impaired_arm_stopped_in_the_socket_holds_still() {
    let (plant, out) = stop_in_the_socket(|inputs| inputs.drives[1].torque_limited = true);
    assert_eq!(out.status.fault, "torque_limit");
    assert!(plant.depth() > 0.0, "depth {}", plant.depth());
    assert_eq!(out.command.joint_velocity, [0.0; 6]);
}

#[test]
fn sound_arm_stopped_in_the_socket_rides_it() {
    let (plant, out) = stop_in_the_socket(|inputs| {
        inputs.wrench.stamp = inputs
            .wrench
            .stamp
            .saturating_sub(std::time::Duration::from_millis(60))
    });
    assert_eq!(out.status.fault, "latency_spike");
    assert!(plant.depth() > 0.0, "depth {}", plant.depth());
    assert!(out.command.joint_velocity.iter().any(|v| *v != 0.0));
    assert!(
        plant.max_lateral_m < 0.002,
        "lateral {}",
        plant.max_lateral_m
    );
}
