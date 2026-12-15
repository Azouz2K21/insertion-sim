// Generates the message and service code; protoc comes from the vendored binary so no install is needed.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    std::env::set_var("PROTOC", protoc_bin_vendored::protoc_bin_path()?);
    let out = std::path::PathBuf::from(std::env::var("OUT_DIR")?);
    tonic_prost_build::configure()
        .file_descriptor_set_path(out.join("insertion_descriptor.bin"))
        .compile_protos(&["../../proto/insertion/v1/hal.proto"], &["../../proto"])?;
    println!("cargo:rerun-if-changed=../../proto/insertion/v1/hal.proto");
    Ok(())
}
