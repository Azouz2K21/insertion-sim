//! Bus and telemetry messages generated from `proto/insertion/v1/hal.proto`.

#[allow(clippy::all, missing_docs)]
pub mod v1 {
    tonic::include_proto!("insertion.v1");
}

/// Serialized file descriptor set, used to embed the schema in MCAP files.
pub const FILE_DESCRIPTOR_SET: &[u8] = tonic::include_file_descriptor_set!("insertion_descriptor");

/// Thread-insertion cell messages generated from `proto/thread/v1/thread.proto`.
pub mod thread {
    #[allow(clippy::all, missing_docs)]
    pub mod v1 {
        tonic::include_proto!("thread.v1");
    }

    /// Serialized file descriptor set of the thread-insertion messages, embedded in their MCAP files.
    pub const FILE_DESCRIPTOR_SET: &[u8] = tonic::include_file_descriptor_set!("thread_descriptor");
}
