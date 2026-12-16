//! `swap --seed <n> --out <folder>`: run the two-arm battery swap once, write `run.mcap` and `summary.json`; `swap --live` runs it paced to the wall clock.

use clap::Parser;
use std::path::PathBuf;
use std::process::ExitCode;
use swap::cell::Params;
use swap::live::live;
use swap::run::{default_models, run};

/// Two-arm drone battery swap in MuJoCo, deterministic and faster than real time.
#[derive(Parser)]
struct Args {
    /// Run seed: the drone's arrival offset (up to 3 mm and 1 degree).
    #[arg(long, default_value_t = 1)]
    seed: u64,
    /// Output folder for run.mcap and summary.json.
    #[arg(long, default_value = "out/swap/run")]
    out: PathBuf,
    /// Folder with swap_cell.xml, robot.toml and swap_checks.toml.
    #[arg(long, default_value_os_t = default_models())]
    models: PathBuf,
    /// Also write the live protocol's JSON lines (hello, state every 33 ms of sim time, events) here.
    #[arg(long)]
    log_jsonl: Option<PathBuf>,
    /// Run paced to the wall clock: JSON lines on stdout, commands on stdin.
    #[arg(long)]
    live: bool,
    /// Sim seconds per wall second in --live (0.1 to 10).
    #[arg(long, default_value_t = 1.0)]
    speed: f64,
    /// Device model fidelity, ideal or high (default: models/robot.toml).
    #[arg(long)]
    fidelity: Option<sim::devices::Fidelity>,
    /// Physics step, s; a whole fraction of the 2 ms control period (default: 0.5 ms at ideal fidelity, 0.25 ms at high).
    #[arg(long)]
    physics_dt: Option<f64>,
}

fn main() -> ExitCode {
    let args = Args::parse();
    let params = Params {
        fidelity: args.fidelity,
        physics_dt_s: args.physics_dt,
        ..Params::default()
    };
    if args.live {
        return match live(&args.models, args.seed, args.speed, params) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("swap: {e}");
                ExitCode::FAILURE
            }
        };
    }
    let jsonl = args.log_jsonl.as_deref();
    match run(&args.models, args.seed, params, &args.out, jsonl) {
        Ok(o) => {
            print!("{}", o.summary);
            if o.passed_sequence {
                ExitCode::SUCCESS
            } else {
                ExitCode::FAILURE
            }
        }
        Err(e) => {
            eprintln!("swap: {e}");
            ExitCode::FAILURE
        }
    }
}
