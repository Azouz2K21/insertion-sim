//! Thread-insertion robot process: connects to the hardware bus and runs the controller until done or stopped.

mod bus;
mod control_loop;

use std::process::ExitCode;
use thread_robot::{Config, Controller, Mode};

const USAGE: &str =
    "usage: thread_robot --addr http://127.0.0.1:<port> --config models/thread_robot.toml [--compensation predict|delayed|none]";

#[derive(Debug, PartialEq)]
struct Args {
    addr: String,
    config: String,
    mode: Mode,
}

fn parse_args(mut args: impl Iterator<Item = String>) -> Result<Args, String> {
    let (mut addr, mut config, mut mode) = (None, None, Mode::Predict);
    while let Some(flag) = args.next() {
        let value = args.next().ok_or(USAGE)?;
        match flag.as_str() {
            "--addr" => addr = Some(value),
            "--config" => config = Some(value),
            "--compensation" => {
                mode =
                    Mode::parse(&value).ok_or(format!("unknown compensation {value}\n{USAGE}"))?
            }
            _ => return Err(format!("unknown argument {flag}\n{USAGE}")),
        }
    }
    Ok(Args {
        addr: addr.ok_or(USAGE)?,
        config: config.ok_or(USAGE)?,
        mode,
    })
}

/// Control period of the bus, s (the sim answers one frame per period).
const PERIOD_S: f64 = 0.002;

async fn run(args: Args) -> Result<String, Box<dyn std::error::Error>> {
    let config = Config::from_toml(&std::fs::read_to_string(&args.config)?)?;
    let mut bus = bus::GrpcBus::connect(args.addr).await?;
    let mut controller = Controller::new(&config, args.mode, PERIOD_S);
    let status = control_loop::run(&mut bus, &mut controller).await?;
    Ok(format!("{} {}", status.state, status.fault))
}

#[tokio::main(flavor = "current_thread")]
async fn main() -> ExitCode {
    let result = match parse_args(std::env::args().skip(1)) {
        Ok(args) => run(args).await,
        Err(usage) => Err(usage.into()),
    };
    match result {
        Ok(end) => {
            println!("thread_robot: {end}");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("thread_robot: {error}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_flags_and_the_compensation_mode() {
        let args = |text: &str| parse_args(text.split_whitespace().map(String::from));
        let a = args("--config c.toml --addr http://x:1 --compensation delayed").unwrap();
        assert_eq!((a.addr.as_str(), a.mode), ("http://x:1", Mode::Delayed));
        assert_eq!(args("--addr a --config c").unwrap().mode, Mode::Predict);
        assert!(args("--addr a --config c --compensation fast").is_err());
        assert!(args("--addr a").is_err());
    }
}
