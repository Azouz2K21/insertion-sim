//! Run log: JSON messages in an MCAP file (`log_time` = sim time), hashed as they are written; and a small JSON writer.

use mcap::records::MessageHeader;
use mcap::{WriteOptions, Writer};
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;
use std::fs::File;
use std::io::BufWriter;
use std::path::Path;

/// Channels of the log.
pub const TOPICS: [&str; 3] = ["/swap/run", "/swap/state", "/swap/event"];

/// An open run log.
pub struct Log {
    writer: Writer<BufWriter<File>>,
    channels: [u16; 3],
    sequence: [u32; 3],
    hash: Sha256,
}

fn err(e: impl std::fmt::Display) -> String {
    format!("mcap: {e}")
}

impl Log {
    pub fn create(path: &Path) -> Result<Log, String> {
        let file = File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut writer = WriteOptions::new()
            .compression(None)
            .create(BufWriter::new(file))
            .map_err(err)?;
        let mut channels = [0; 3];
        for (c, topic) in channels.iter_mut().zip(TOPICS) {
            *c = writer
                .add_channel(0, topic, "json", &BTreeMap::new())
                .map_err(err)?;
        }
        Ok(Log {
            writer,
            channels,
            sequence: [0; 3],
            hash: Sha256::new(),
        })
    }

    /// Write one JSON message on channel `topic` (an index into TOPICS) at sim time `t_ns`.
    pub fn write(&mut self, topic: usize, t_ns: u64, json: &str) -> Result<(), String> {
        let header = MessageHeader {
            channel_id: self.channels[topic],
            sequence: self.sequence[topic],
            log_time: t_ns,
            publish_time: t_ns,
        };
        self.sequence[topic] += 1;
        self.hash.update(TOPICS[topic].as_bytes());
        self.hash.update(t_ns.to_le_bytes());
        self.hash.update(json.as_bytes());
        self.writer
            .write_to_known_channel(&header, json.as_bytes())
            .map_err(err)
    }

    /// Close the file; returns the run hash (first 12 hex digits of the SHA-256 of topic, time and data of every message).
    pub fn finish(mut self) -> Result<String, String> {
        self.writer.finish().map_err(err)?;
        let digest = std::mem::take(&mut self.hash).finalize();
        Ok(digest.iter().take(6).map(|b| format!("{b:02x}")).collect())
    }
}

/// A number with at most `decimals` decimals and no trailing zeros; `null` when not finite.
pub fn num(v: f64, decimals: usize) -> String {
    if !v.is_finite() {
        return "null".into();
    }
    let s = format!("{v:.decimals$}");
    let s = if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.')
    } else {
        &s
    };
    if s == "-0" {
        "0".into()
    } else {
        s.into()
    }
}

/// A JSON string.
pub fn text(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// A JSON array of numbers.
pub fn nums(v: &[f64], decimals: usize) -> String {
    format!(
        "[{}]",
        v.iter()
            .map(|x| num(*x, decimals))
            .collect::<Vec<_>>()
            .join(",")
    )
}

/// A JSON object from keys and already-encoded values, in order.
pub fn object(fields: &[(&str, String)]) -> String {
    let inner: Vec<String> = fields
        .iter()
        .map(|(k, v)| format!("{}:{v}", text(k)))
        .collect();
    format!("{{{}}}", inner.join(","))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_are_short_and_stable() {
        assert_eq!(num(1.5, 3), "1.5");
        assert_eq!(num(2.0, 3), "2");
        assert_eq!(num(-0.0001, 3), "0");
        assert_eq!(num(f64::NAN, 3), "null");
        assert_eq!(nums(&[0.1234567, -3.0], 4), "[0.1235,-3]");
    }

    #[test]
    fn strings_and_objects_are_escaped() {
        assert_eq!(text("a \"b\"\n"), "\"a \\\"b\\\"\\n\"");
        assert_eq!(
            object(&[("x", num(1.0, 1)), ("s", text("y"))]),
            "{\"x\":1,\"s\":\"y\"}"
        );
    }

    #[test]
    fn the_log_reads_back_and_its_hash_follows_the_content() {
        let dir = tempfile::tempdir().unwrap();
        let write = |name: &str, last: &str| {
            let path = dir.path().join(name);
            let mut log = Log::create(&path).unwrap();
            log.write(0, 0, "{\"a\":1}").unwrap();
            log.write(2, 5, last).unwrap();
            (log.finish().unwrap(), std::fs::read(&path).unwrap())
        };
        let (h1, bytes) = write("a.mcap", "{\"b\":2}");
        let (h2, _) = write("b.mcap", "{\"b\":2}");
        let (h3, _) = write("c.mcap", "{\"b\":3}");
        assert_eq!(h1, h2);
        assert_ne!(h1, h3);
        assert_eq!(h1.len(), 12);
        let msgs: Vec<_> = mcap::MessageStream::new(&bytes)
            .unwrap()
            .map(|m| m.unwrap())
            .collect();
        assert_eq!(msgs.len(), 2);
        assert_eq!(msgs[1].channel.topic, "/swap/event");
        assert_eq!(&msgs[1].data[..], b"{\"b\":2}");
    }
}
