// Links the MuJoCo release named by MUJOCO_DIR; on Windows also copies mujoco.dll next to the binaries and tests.
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-env-changed=MUJOCO_DIR");
    let dir = PathBuf::from(
        std::env::var("MUJOCO_DIR").expect("set MUJOCO_DIR to the MuJoCo 4.1.0 release folder"),
    );
    println!(
        "cargo:rustc-link-search=native={}",
        dir.join("lib").display()
    );
    println!("cargo:rustc-link-lib=dylib=mujoco");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        let dll = dir.join("bin").join("mujoco.dll");
        let out = PathBuf::from(std::env::var("OUT_DIR").unwrap());
        let build = out
            .ancestors()
            .find(|p| p.file_name().is_some_and(|n| n == "build"))
            .expect("build folder in OUT_DIR");
        let profile = build.parent().unwrap().to_path_buf();
        for target in [
            profile.join("mujoco.dll"),
            profile.join("deps").join("mujoco.dll"),
        ] {
            std::fs::create_dir_all(target.parent().unwrap()).unwrap();
            std::fs::copy(&dll, &target)
                .unwrap_or_else(|e| panic!("copy {} to {}: {e}", dll.display(), target.display()));
        }
    } else {
        println!(
            "cargo:rustc-link-arg=-Wl,-rpath,{}",
            dir.join("lib").display()
        );
    }
}
