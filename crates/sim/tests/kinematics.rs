//! The robot's own kinematics (`controller::kinematics`) against MuJoCo at random joint vectors.

use controller::config::Config;
use controller::kinematics::Arm;
use rand::{Rng, SeedableRng};
use rand_chacha::ChaCha8Rng;
use sim::hardware::default_models;
use sim::kinematics::ArmKinematics;
use std::f64::consts::PI;

#[test]
fn controller_kinematics_match_mujoco_at_100_random_joint_vectors() {
    let text = std::fs::read_to_string(default_models().join("robot.toml")).unwrap();
    let config = Config::from_toml(&text).unwrap();
    let arm = Arm::new(&config.arm, config.tool.as_ref().unwrap());
    let mut mujoco = ArmKinematics::load(&default_models().join("cell.xml")).unwrap();
    let mut rng = ChaCha8Rng::seed_from_u64(7);
    for _ in 0..100 {
        // Elbow within +-pi (its model range), the other joints within one turn.
        let q: [f64; 6] = std::array::from_fn(|i| {
            let range = if i == 2 { PI } else { 2.0 * PI };
            rng.random_range(-range..range)
        });
        for (rust, mj) in [
            (arm.flange(&q), mujoco.flange(&q)),
            (arm.tip(&q), mujoco.plug_tip(&q)),
        ] {
            let r = rust.rotation.to_rotation_matrix();
            for i in 0..3 {
                assert!(
                    (rust.translation.vector[i] - mj.position[i]).abs() < 1e-9,
                    "{q:?}"
                );
                for j in 0..3 {
                    assert!((r[(i, j)] - mj.rotation[3 * i + j]).abs() < 1e-9, "{q:?}");
                }
            }
        }
    }
}
