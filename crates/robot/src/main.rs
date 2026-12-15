//! Robot process: connects to the hardware bus and runs the insertion controller until it is done or stopped.

mod bus;
mod control_loop;
#[cfg(test)]
mod fake;

use controller::{Config, Controller};
use std::process::ExitCode;

const USAGE: &str = "usage: robot --addr http://127.0.0.1:<port> --config models/robot.toml";

/// Command-line arguments.
#[derive(Debug, PartialEq)]
struct Args {
    addr: String,
    config: String,
}

fn parse_args(mut args: impl Iterator<Item = String>) -> Result<Args, String> {
    let (mut addr, mut config) = (None, None);
    while let Some(flag) = args.next() {
        let slot = match flag.as_str() {
            "--addr" => &mut addr,
            "--config" => &mut config,
            _ => return Err(format!("unknown argument {flag}\n{USAGE}")),
        };
        *slot = Some(args.next().ok_or(USAGE)?);
    }
    Ok(Args {
        addr: addr.ok_or(USAGE)?,
        config: config.ok_or(USAGE)?,
    })
}

async fn run(args: Args) -> Result<String, Box<dyn std::error::Error>> {
    let config = Config::from_toml(&std::fs::read_to_string(&args.config)?)?;
    if config.tool.is_none() {
        return Err(format!(
            "{}: [tool] is missing; the model export writes it",
            args.config
        )
        .into());
    }
    let mut bus = bus::GrpcBus::connect(args.addr).await?;
    let status = control_loop::run(&mut bus, &mut Controller::new(&config)).await?;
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
            println!("robot: {end}");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("robot: {error}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(text: &str) -> Result<Args, String> {
        parse_args(text.split_whitespace().map(String::from))
    }

    #[test]
    fn parses_both_flags_in_any_order() {
        let expected = Args {
            addr: "http://127.0.0.1:8300".into(),
            config: "models/robot.toml".into(),
        };
        assert_eq!(
            args("--addr http://127.0.0.1:8300 --config models/robot.toml"),
            Ok(expected)
        );
        assert!(args("--config models/robot.toml --addr").is_err());
        assert!(args("--addr x --config y --verbose").is_err());
    }
}
