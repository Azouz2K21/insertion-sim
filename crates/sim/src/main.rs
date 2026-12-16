//! The simulated hardware process: `sim --scenario <file> --seed <n> --port <p> --out <run.mcap> [--pace 1]`.

use clap::Parser;
use sim::hardware::{default_models, Hardware, Setup};
use sim::scenario::Scenario;
use std::net::{Ipv4Addr, SocketAddr};
use std::path::PathBuf;
use std::process::ExitCode;

/// Simulated insertion cell served on the HardwareBus gRPC interface at 127.0.0.1.
#[derive(Parser)]
struct Args {
    /// Scenario file (TOML).
    #[arg(long)]
    scenario: PathBuf,
    /// Run seed; the scenario's seed when absent.
    #[arg(long)]
    seed: Option<u64>,
    /// TCP port to listen on.
    #[arg(long)]
    port: u16,
    /// Run log to write (MCAP).
    #[arg(long)]
    out: PathBuf,
    /// Folder with cell.xml and robot.toml.
    #[arg(long, default_value_os_t = default_models())]
    models: PathBuf,
    /// Device model fidelity, ideal or high; overrides the scenario and robot.toml.
    #[arg(long)]
    fidelity: Option<sim::devices::Fidelity>,
    /// Hold each cycle to the wall clock at this multiple of real time (1 = real time); 0 runs as fast as possible.
    #[arg(long, default_value_t = 0.0)]
    pace: f64,
    /// Per-cycle wall-clock timing of a paced run (CSV); never part of the run log.
    #[arg(long)]
    timing: Option<PathBuf>,
}

#[tokio::main(flavor = "current_thread")]
async fn main() -> ExitCode {
    match run(Args::parse()).await {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("sim: {e}");
            ExitCode::FAILURE
        }
    }
}

async fn run(args: Args) -> Result<(), String> {
    if args.timing.is_some() && args.pace == 0.0 {
        return Err("--timing needs --pace".into());
    }
    let (scenario, scenario_text) = Scenario::load(&args.scenario)?;
    let seed = args.seed.unwrap_or(scenario.seed);
    let setup = Setup {
        scenario,
        scenario_text,
        models: args.models,
        seed,
        out: args.out,
        fidelity: args.fidelity,
    };
    let hardware = Hardware::new(setup)?;
    let addr = SocketAddr::from((Ipv4Addr::LOCALHOST, args.port));
    let (stats, timing) = sim::server::serve(hardware, addr, args.pace, |a| {
        println!("sim: listening on {a}")
    })
    .await?;
    let sim_s = stats.sim_time_ns as f64 * 1e-9;
    println!(
        "{{\"cycles\": {}, \"sim_time_s\": {sim_s:.3}, \"wall_time_s\": {:.3}, \"real_time_factor\": {:.2}, \"physics_steps_per_s\": {:.0}}}",
        stats.cycles,
        stats.wall_s,
        sim_s / stats.wall_s,
        stats.physics_steps as f64 / stats.wall_s
    );
    if let Some(timing) = timing {
        if let Some(path) = &args.timing {
            std::fs::write(path, timing.csv()).map_err(|e| format!("{}: {e}", path.display()))?;
        }
        println!("{{\"realtime\": {}}}", timing.report().json());
    }
    Ok(())
}
