//! `swap --seed <n> --out <folder>`: run the two-arm battery swap once, write `run.mcap` and `summary.json`.

use clap::Parser;
use std::path::PathBuf;
use std::process::ExitCode;
use swap::cell::Params;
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
}

fn main() -> ExitCode {
    let args = Args::parse();
    match run(&args.models, args.seed, Params::default(), &args.out) {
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
