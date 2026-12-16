//! MCAP log of a thread-cell run: protobuf messages with the schema from `proto/thread`, `log_time` = sim time in ns.

use mcap::records::MessageHeader;
use mcap::{WriteOptions, Writer};
use std::collections::BTreeMap;
use std::fs::File;
use std::io::BufWriter;
use std::path::Path;

/// The channels of a run log.
#[derive(Clone, Copy, Debug)]
pub enum Topic {
    Run,
    Command,
    Sensors,
    Truth,
    Events,
    Insertions,
}

/// Topic and message type of each channel, in the order of `Topic`.
pub const TOPICS: [(&str, &str); 6] = [
    ("/thread/run", "thread.v1.RunInfo"),
    ("/thread/bus/command", "thread.v1.Command"),
    ("/thread/bus/sensors", "thread.v1.SensorFrame"),
    ("/thread/truth", "thread.v1.Truth"),
    ("/thread/events", "thread.v1.Event"),
    ("/thread/insertions", "thread.v1.Insertion"),
];

/// An open run log.
pub struct Telemetry {
    writer: Writer<BufWriter<File>>,
    channels: [u16; 6],
    sequence: [u32; 6],
}

fn err(e: impl std::fmt::Display) -> String {
    format!("mcap: {e}")
}

impl Telemetry {
    pub fn create(path: &Path) -> Result<Telemetry, String> {
        let file = File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut writer = WriteOptions::new()
            .compression(None)
            .create(BufWriter::new(file))
            .map_err(err)?;
        let mut channels = [0; 6];
        for (i, (topic, schema)) in TOPICS.iter().enumerate() {
            let schema_id = writer
                .add_schema(schema, "protobuf", proto::thread::FILE_DESCRIPTOR_SET)
                .map_err(err)?;
            channels[i] = writer
                .add_channel(schema_id, topic, "protobuf", &BTreeMap::new())
                .map_err(err)?;
        }
        Ok(Telemetry {
            writer,
            channels,
            sequence: [0; 6],
        })
    }

    pub fn write(
        &mut self,
        topic: Topic,
        log_time_ns: u64,
        msg: &impl prost::Message,
    ) -> Result<(), String> {
        let i = topic as usize;
        let header = MessageHeader {
            channel_id: self.channels[i],
            sequence: self.sequence[i],
            log_time: log_time_ns,
            publish_time: log_time_ns,
        };
        self.sequence[i] += 1;
        self.writer
            .write_to_known_channel(&header, &msg.encode_to_vec())
            .map_err(err)
    }

    pub fn finish(mut self) -> Result<(), String> {
        self.writer.finish().map(|_| ()).map_err(err)
    }
}
