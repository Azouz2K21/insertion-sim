//! Links the MuJoCo release through the sim crate's safe wrapper and checks its version.

#[test]
fn links_mujoco_4_1_0() {
    let version = sim::mujoco::version();
    assert!(version.starts_with("4.1.0"), "{version}");
}
