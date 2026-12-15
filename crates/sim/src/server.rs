//! gRPC bus server: one robot drives the hardware in lockstep through `HardwareBus.Cycle`.

use crate::hardware::{Hardware, RunStats};
use proto::v1::hardware_bus_server::{HardwareBus, HardwareBusServer};
use proto::v1::{Command, SensorFrame};
use std::net::SocketAddr;
use std::sync::Mutex;
use tokio::net::TcpListener;
use tokio::sync::{mpsc, oneshot};
use tokio_stream::wrappers::{ReceiverStream, TcpListenerStream};
use tonic::{Request, Response, Status, Streaming};

type Done = oneshot::Sender<Result<RunStats, String>>;

/// The service: holds the hardware until the robot opens its stream.
struct Bus {
    run: Mutex<Option<(Hardware, Done)>>,
}

#[tonic::async_trait]
impl HardwareBus for Bus {
    type CycleStream = ReceiverStream<Result<SensorFrame, Status>>;

    async fn cycle(
        &self,
        request: Request<Streaming<Command>>,
    ) -> Result<Response<Self::CycleStream>, Status> {
        let (hardware, done) = self
            .run
            .lock()
            .unwrap()
            .take()
            .ok_or_else(|| Status::failed_precondition("this run has already been driven"))?;
        let (tx, rx) = mpsc::channel(1);
        tokio::spawn(lockstep(hardware, request.into_inner(), tx, done));
        Ok(Response::new(ReceiverStream::new(rx)))
    }
}

/// Answer each command with one frame until the robot closes the stream or the scenario ends.
async fn lockstep(
    mut hardware: Hardware,
    mut commands: Streaming<Command>,
    frames: mpsc::Sender<Result<SensorFrame, Status>>,
    done: Done,
) {
    let reason = loop {
        let cmd = match commands.message().await {
            Ok(Some(cmd)) => cmd,
            Ok(None) => break "robot closed the stream".to_string(),
            Err(status) => break format!("bus error: {}", status.message()),
        };
        let frame = match hardware.cycle(&cmd) {
            Ok(frame) => frame,
            Err(e) => {
                let _ = frames.send(Err(Status::internal(e.clone()))).await;
                break e;
            }
        };
        if frames.send(Ok(frame)).await.is_err() {
            break "robot closed the stream".to_string();
        }
        if hardware.done() {
            break "duration reached".to_string();
        }
    };
    drop(frames);
    let _ = done.send(hardware.finish(&reason));
}

/// Serve one run on `addr`; `ready` is called once the port is bound. Returns when the run has ended.
pub async fn serve(
    hardware: Hardware,
    addr: SocketAddr,
    ready: impl FnOnce(SocketAddr),
) -> Result<RunStats, String> {
    let listener = TcpListener::bind(addr)
        .await
        .map_err(|e| format!("bind {addr}: {e}"))?;
    ready(listener.local_addr().map_err(|e| e.to_string())?);
    let (done_tx, done_rx) = oneshot::channel();
    let (stop_tx, stop_rx) = oneshot::channel::<()>();
    let bus = Bus {
        run: Mutex::new(Some((hardware, done_tx))),
    };
    let server = tokio::spawn(
        tonic::transport::Server::builder()
            .add_service(HardwareBusServer::new(bus))
            .serve_with_incoming_shutdown(TcpListenerStream::new(listener), async {
                let _ = stop_rx.await;
            }),
    );
    let stats = done_rx
        .await
        .map_err(|_| "the run ended without a result".to_string())?;
    let _ = stop_tx.send(());
    server
        .await
        .map_err(|e| e.to_string())?
        .map_err(|e| e.to_string())?;
    stats
}
