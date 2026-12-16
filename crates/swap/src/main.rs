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
    /// Change a setting of a batch run, e.g. --set speed_scale=1.5 (repeatable; clamped to its range).
    #[arg(long = "set", value_name = "NAME=VALUE")]
    set: Vec<String>,
}

/// Default settings with each NAME=VALUE applied; a clamped value is reported on stderr.
fn settings(pairs: &[String]) -> Result<Params, String> {
    let mut p = Params::default();
    for pair in pairs {
        let (name, value) = pair
            .split_once('=')
            .ok_or(format!("--set {pair}: expected NAME=VALUE"))?;
        let v: f64 = value
            .trim()
            .parse()
            .map_err(|_| format!("--set {pair}: {value} is not a number"))?;
        let got = p
            .set(name.trim(), v)
            .ok_or(format!("--set {pair}: unknown setting or not finite"))?;
        if got != v {
            eprintln!("swap: {name} = {got} (clamped from {v})");
        }
    }
    Ok(p)
}

fn main() -> ExitCode {
    let args = Args::parse();
    let fixed = |p: Params| Params {
        fidelity: args.fidelity,
        physics_dt_s: args.physics_dt,
        ..p
    };
    if args.live {
        return match live(
            &args.models,
            args.seed,
            args.speed,
            fixed(Params::default()),
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("swap: {e}");
                ExitCode::FAILURE
            }
        };
    }
    let jsonl = args.log_jsonl.as_deref();
    let params = match settings(&args.set) {
        Ok(p) => fixed(p),
        Err(e) => {
            eprintln!("swap: {e}");
            return ExitCode::FAILURE;
        }
    };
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_apply_by_name_and_refuse_bad_pairs() {
        let p = settings(&["speed_scale=1.5".into(), " hover_m = 0.8".into()]).unwrap();
        assert_eq!((p.speed_scale, p.hover_m), (1.5, 0.8));
        assert_eq!(
            settings(&["grip_force_n=500".into()]).unwrap().grip_force_n,
            80.0
        );
        assert_eq!(settings(&[]).unwrap(), Params::default());
        for bad in ["speed_scale", "nope=1", "hover_m=x", "hover_m=nan"] {
            assert!(settings(&[bad.into()]).is_err(), "{bad}");
        }
    }
}
