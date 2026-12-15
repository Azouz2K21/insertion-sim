//! Links the MuJoCo release the way crates/sim does and checks its version.

use std::ffi::c_int;

unsafe extern "C" {
    safe fn mj_version() -> c_int;
}

#[test]
fn links_mujoco_4_1_0() {
    assert_eq!(mj_version(), 4001000);
}
