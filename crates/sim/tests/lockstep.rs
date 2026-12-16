//! Drives the sim server with a scripted robot (zero velocity): frame order, sim time and determinism.

use proto::v1::hardware_bus_client::HardwareBusClient;
use proto::v1::{Command, Event};
use sim::hardware::{default_models, Hardware, RunStats, Setup};
use sim::scenario::Scenario;
use std::net::{Ipv4Addr, SocketAddr};
use std::path::Path;
use tokio::sync::mpsc;
use tokio_stream::wrappers::ReceiverStream;

const PERIOD_NS: u64 = 2_000_000;

/// Serve a 0.1 s nominal run on `port` and drive it for at most `max_cycles`; returns the frames' (seq, time).
async fn run(port: u16, out: &Path, max_cycles: u64) -> (Vec<(u64, u64)>, RunStats) {
    let text = include_str!("../../../scenarios/nominal.toml").to_string();
    let mut scenario = Scenario::parse(&text).unwrap();
    scenario.duration_s = 0.1;
    let setup = Setup {
        scenario,
        scenario_text: text,
        models: default_models(),
        seed: 5,
        out: out.to_path_buf(),
        fidelity: None,
    };
    let hardware = Hardware::new(setup).unwrap();
    let addr = SocketAddr::from((Ipv4Addr::LOCALHOST, port));
    let server = tokio::spawn(sim::server::serve(hardware, addr, |_| {}));
    let mut client = loop {
        match HardwareBusClient::connect(format!("http://127.0.0.1:{port}")).await {
            Ok(c) => break c,
            Err(_) => tokio::task::yield_now().await,
        }
    };
    let (tx, rx) = mpsc::channel(1);
    let command = |seq| Command {
        seq,
        joint_velocity: vec![0.0; 6],
        drives_enabled: true,
        status: None,
    };
    tx.send(command(0)).await.unwrap();
    let mut frames = client
        .cycle(ReceiverStream::new(rx))
        .await
        .unwrap()
        .into_inner();
    let mut seen = Vec::new();
    while let Some(frame) = frames.message().await.unwrap() {
        assert_eq!(frame.applied_command_seq, frame.seq);
        seen.push((frame.seq, frame.sim_time_ns));
        let next = frame.seq + 1;
        if next == max_cycles {
            break;
        }
        let _ = tx.send(command(next)).await;
    }
    drop(tx);
    let stats = server.await.unwrap().unwrap();
    (seen, stats)
}

/// (topic, log time, bytes) of every message in a run log.
fn messages(path: &Path) -> Vec<(String, u64, Vec<u8>)> {
    let bytes = std::fs::read(path).unwrap();
    mcap::MessageStream::new(&bytes)
        .unwrap()
        .map(|m| m.unwrap())
        .map(|m| (m.channel.topic.clone(), m.log_time, m.data.to_vec()))
        .collect()
}

fn run_end(msgs: &[(String, u64, Vec<u8>)]) -> Event {
    let (_, _, data) = msgs
        .iter()
        .rev()
        .find(|(topic, _, _)| topic == "/events")
        .unwrap();
    prost::Message::decode(&data[..]).unwrap()
}

#[tokio::test(flavor = "current_thread")]
async fn frames_answer_commands_in_order_and_runs_repeat_bit_for_bit() {
    let dir = tempfile::tempdir().unwrap();
    let (a, b) = (dir.path().join("a.mcap"), dir.path().join("b.mcap"));
    let (frames, stats) = run(8371, &a, u64::MAX).await;
    let expected: Vec<(u64, u64)> = (0..50).map(|k| (k, (k + 1) * PERIOD_NS)).collect();
    assert_eq!(frames, expected);
    // Eight 0.25 ms physics steps per 2 ms period at high fidelity, the default.
    assert_eq!(
        (stats.cycles, stats.physics_steps, stats.sim_time_ns),
        (50, 400, 100_000_000)
    );
    run(8372, &b, u64::MAX).await;
    let (ma, mb) = (messages(&a), messages(&b));
    assert_eq!(ma.len(), 1 + 3 * 50 + 1);
    assert!(ma == mb, "runs differ");
    assert_eq!(run_end(&ma).detail, "duration reached");
    let topics: Vec<&str> = ma[..4].iter().map(|(t, _, _)| t.as_str()).collect();
    assert_eq!(topics, ["/run", "/bus/command", "/bus/sensors", "/truth"]);
}

#[tokio::test(flavor = "current_thread")]
async fn robot_closing_the_stream_ends_the_run() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("c.mcap");
    let (frames, stats) = run(8373, &path, 10).await;
    assert_eq!(frames.len(), 10);
    assert_eq!(stats.cycles, 10);
    assert_eq!(run_end(&messages(&path)).detail, "robot closed the stream");
}
