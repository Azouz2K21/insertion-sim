//! In-process `HardwareBus` server for tests: answers each command with a frame from a closure.

use proto::v1::hardware_bus_server::{HardwareBus, HardwareBusServer};
use proto::v1::{Command, Drive, Encoder, SensorFrame, TargetPose, Wrench};
use std::sync::{Arc, Mutex};
use tokio::sync::mpsc;
use tokio_stream::wrappers::{ReceiverStream, TcpListenerStream};
use tonic::{Request, Response, Status, Streaming};

type Received = Arc<Mutex<Vec<Command>>>;

struct Fake {
    answer: Arc<dyn Fn(&Command) -> SensorFrame + Send + Sync>,
    received: Received,
}

#[tonic::async_trait]
impl HardwareBus for Fake {
    type CycleStream = ReceiverStream<Result<SensorFrame, Status>>;

    async fn cycle(
        &self,
        request: Request<Streaming<Command>>,
    ) -> Result<Response<Self::CycleStream>, Status> {
        let mut commands = request.into_inner();
        let (frames, stream) = mpsc::channel(1);
        let (answer, received) = (self.answer.clone(), self.received.clone());
        tokio::spawn(async move {
            while let Ok(Some(command)) = commands.message().await {
                let frame = answer(&command);
                received.lock().unwrap().push(command);
                if frames.send(Ok(frame)).await.is_err() {
                    break;
                }
            }
        });
        Ok(Response::new(ReceiverStream::new(stream)))
    }
}

/// Serve on the first free port in 8360..8400; returns the address and the commands received.
pub async fn serve(
    answer: impl Fn(&Command) -> SensorFrame + Send + Sync + 'static,
) -> (String, Received) {
    let received = Received::default();
    for port in 8360..8400 {
        if let Ok(listener) = tokio::net::TcpListener::bind(("127.0.0.1", port)).await {
            let fake = Fake {
                answer: Arc::new(answer),
                received: received.clone(),
            };
            let server =
                tonic::transport::Server::builder().add_service(HardwareBusServer::new(fake));
            tokio::spawn(server.serve_with_incoming(TcpListenerStream::new(listener)));
            return (format!("http://127.0.0.1:{port}"), received);
        }
    }
    panic!("no free port in 8360..8400");
}

/// A healthy frame for command `seq`: time (seq + 1) * 2 ms, encoder i at 10 seq + i counts.
pub fn frame(seq: u64) -> SensorFrame {
    let now_ns = (seq + 1) * 2_000_000;
    SensorFrame {
        seq,
        sim_time_ns: now_ns,
        frame_lost: false,
        applied_command_seq: seq,
        encoders: (0..6)
            .map(|i| Encoder {
                counts: 10 * seq as i64 + i,
                valid: true,
            })
            .collect(),
        drives: vec![
            Drive {
                enabled: true,
                torque_limited: false,
                torque_nm: 0.0
            };
            6
        ],
        wrench: Some(Wrench {
            force: vec![1.0, 2.0, 3.0],
            torque: vec![0.0; 3],
            stamp_ns: now_ns,
        }),
        target: Some(TargetPose {
            position: vec![0.8, 0.0, 0.4],
            quat_wxyz: vec![1.0, 0.0, 0.0, 0.0],
            stamp_ns: now_ns,
            valid: true,
        }),
    }
}
