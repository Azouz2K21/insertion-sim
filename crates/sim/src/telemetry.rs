//! MCAP log of a run: protobuf messages with the schema from `proto/`, `log_time` = sim time in ns.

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
}

/// Topic and message type of each channel, in the order of `Topic`.
const TOPICS: [(&str, &str); 5] = [
    ("/run", "insertion.v1.RunInfo"),
    ("/bus/command", "insertion.v1.Command"),
    ("/bus/sensors", "insertion.v1.SensorFrame"),
    ("/truth", "insertion.v1.Truth"),
    ("/events", "insertion.v1.Event"),
];

/// An open run log.
pub struct Telemetry {
    writer: Writer<BufWriter<File>>,
    channels: [u16; 5],
    sequence: [u32; 5],
}

fn err(e: impl std::fmt::Display) -> String {
    format!("mcap: {e}")
}

impl Telemetry {
    /// Create the log file with its schemas and channels.
    pub fn create(path: &Path) -> Result<Telemetry, String> {
        let file = File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut writer = WriteOptions::new()
            .compression(None)
            .create(BufWriter::new(file))
            .map_err(err)?;
        let mut channels = [0; 5];
        for (i, (topic, schema)) in TOPICS.iter().enumerate() {
            let schema_id = writer
                .add_schema(schema, "protobuf", proto::FILE_DESCRIPTOR_SET)
                .map_err(err)?;
            channels[i] = writer
                .add_channel(schema_id, topic, "protobuf", &BTreeMap::new())
                .map_err(err)?;
        }
        Ok(Telemetry {
            writer,
            channels,
            sequence: [0; 5],
        })
    }

    /// Write one message at sim time `log_time_ns`.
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

    /// Write the summary and close the file.
    pub fn finish(mut self) -> Result<(), String> {
        self.writer.finish().map(|_| ()).map_err(err)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proto::v1::Event;

    #[test]
    fn messages_come_back_in_order_with_their_topics() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("t.mcap");
        let mut t = Telemetry::create(&path).unwrap();
        for k in 0..3u64 {
            let e = Event {
                sim_time_ns: k,
                kind: "fault_start".into(),
                ..Default::default()
            };
            t.write(Topic::Events, k * 10, &e).unwrap();
        }
        t.finish().unwrap();
        let bytes = std::fs::read(&path).unwrap();
        let msgs: Vec<_> = mcap::MessageStream::new(&bytes)
            .unwrap()
            .map(|m| m.unwrap())
            .collect();
        assert_eq!(msgs.len(), 3);
        assert_eq!(msgs[2].channel.topic, "/events");
        assert_eq!(msgs[2].log_time, 20);
        let schema = msgs[0].channel.schema.as_ref().unwrap();
        assert_eq!(
            (schema.name.as_str(), schema.encoding.as_str()),
            ("insertion.v1.Event", "protobuf")
        );
        let e: Event = prost::Message::decode(&msgs[1].data[..]).unwrap();
        assert_eq!(e.sim_time_ns, 1);
    }
}
