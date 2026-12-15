//! Bus and telemetry messages generated from `proto/insertion/v1/hal.proto`.

#[allow(clippy::all, missing_docs)]
pub mod v1 {
    tonic::include_proto!("insertion.v1");
}

/// Serialized file descriptor set, used to embed the schema in MCAP files.
pub const FILE_DESCRIPTOR_SET: &[u8] = tonic::include_file_descriptor_set!("insertion_descriptor");
