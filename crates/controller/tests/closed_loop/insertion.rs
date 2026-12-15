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
fn jammed_plug_aborts_on_force_and_backs_out() {
    let mut plant = Plant::new(&test_config());
    plant.friction_n = 150.0;
    plant.lead_in_m = 0.0002;
    let out = run(&mut plant, 20.0, |_, _| {});
    assert_eq!(
        (out.status.state.as_str(), out.status.fault.as_str()),
        ("SafeStop", "force_limit")
    );
    println!("jam peak={:.1}N", plant.peak_force_n);
    assert!(plant.peak_force_n < 136.0);
    assert!(plant.axial_force() < plant.config.controller.release_force_n);
    assert_eq!(out.command.joint_velocity, [0.0; 6]);
}
