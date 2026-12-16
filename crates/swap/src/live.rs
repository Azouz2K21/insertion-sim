//! `swap --live`: the same cell paced to the wall clock, state lines on stdout and commands on stdin.

use crate::cell::{Fault, Level, Note, Params, Swap};
use crate::json::{parse, Json};
use crate::run::limits;
use crate::stream;
use std::io::{BufRead, Write};
use std::path::Path;
use std::sync::mpsc;
use std::time::{Duration, Instant};

/// Wall time between state lines.
const STATE_WALL: Duration = Duration::from_millis(33);
/// Most wall time spent stepping before a state line is due anyway.
const BUDGET: Duration = Duration::from_millis(25);

/// One command line from stdin.
#[derive(Clone, Debug, PartialEq)]
pub enum Command {
    Set(Vec<(String, f64)>),
    Fault(String, bool),
    Pause(bool),
    Speed(f64),
    Restart,
}

/// Parse a command line.
pub fn command(line: &str) -> Result<Command, String> {
    let v = parse(line)?;
    let flag = |k: &str| match v.get(k) {
        Some(Json::Bool(b)) => Ok(*b),
        _ => Err(format!("\"{k}\" needs true or false")),
    };
    if let Some(set) = v.get("set") {
        let Json::Obj(fields) = set else {
            return Err("\"set\" needs an object of name: number".into());
        };
        return fields
            .iter()
            .map(|(k, v)| match v {
                Json::Num(x) => Ok((k.clone(), *x)),
                _ => Err(format!("{k} needs a number")),
            })
            .collect::<Result<_, _>>()
            .map(Command::Set);
    }
    if let Some(f) = v.get("fault") {
        let Json::Str(name) = f else {
            return Err("\"fault\" needs a name".into());
        };
        return Ok(Command::Fault(name.clone(), flag("on")?));
    }
    if v.get("pause").is_some() {
        return flag("pause").map(Command::Pause);
    }
    if let Some(s) = v.get("speed") {
        return match s {
            Json::Num(x) if x.is_finite() => Ok(Command::Speed(*x)),
            _ => Err("\"speed\" needs a number".into()),
        };
    }
    if v.get("restart") == Some(&Json::Bool(true)) {
        return Ok(Command::Restart);
    }
    Err("unknown command".into())
}

/// Pace of sim time to wall time.
pub fn clamp_speed(x: f64) -> f64 {
    x.clamp(0.1, 10.0)
}

fn note(s: &mut Swap, text: String, level: Level) {
    s.notes.push(Note {
        t: s.t,
        text,
        level,
    });
}

/// Apply a command; returns whether the run must restart.
fn apply(s: &mut Swap, cmd: Command, speed: &mut f64, paused: &mut bool) -> bool {
    match cmd {
        Command::Set(pairs) => {
            let mut p = s.params.clone();
            for (name, v) in pairs {
                match p.set(&name, v) {
                    Some(got) if got != v => note(
                        s,
                        format!("set {name} = {got} (clamped from {v})"),
                        Level::Warn,
                    ),
                    Some(got) => note(s, format!("set {name} = {got}"), Level::Info),
                    None => note(s, format!("unknown setting {name}"), Level::Warn),
                }
            }
            s.set_params(p);
        }
        Command::Fault(name, on) => match Fault::from_name(&name) {
            Some(f) => s.set_fault(f, on),
            None => note(s, format!("unknown fault {name}"), Level::Warn),
        },
        Command::Pause(p) => {
            *paused = p;
            note(s, if p { "paused" } else { "resumed" }.into(), Level::Info);
        }
        Command::Speed(x) => {
            *speed = clamp_speed(x);
            note(s, format!("speed {:.2}x wall clock", *speed), Level::Info);
        }
        Command::Restart => return true,
    }
    false
}

/// Run the cell live until stdout closes.
pub fn live(models: &Path, seed: u64, speed: f64, params: Params) -> Result<(), String> {
    let limits = limits(models)?;
    let mut s = Swap::new(models, seed, params, limits)?;
    let (tx, rx) = mpsc::channel::<String>();
    std::thread::spawn(move || {
        for line in std::io::stdin().lock().lines().map_while(Result::ok) {
            if tx.send(line).is_err() {
                break;
            }
        }
    });
    let mut out = std::io::stdout().lock();
    let mut emit =
        |line: &str| -> bool { writeln!(out, "{line}").and_then(|_| out.flush()).is_ok() };
    if !emit(&stream::hello(&s)) {
        return Ok(());
    }
    let (mut speed, mut paused) = (clamp_speed(speed), false);
    let (mut wall0, mut sim0) = (Instant::now(), s.t);
    let mut next_state = Instant::now();
    loop {
        while let Ok(line) = rx.try_recv() {
            if line.trim().is_empty() {
                continue;
            }
            let restart = match command(&line) {
                Ok(cmd) => apply(&mut s, cmd, &mut speed, &mut paused),
                Err(e) => {
                    note(&mut s, format!("bad command: {e}"), Level::Warn);
                    false
                }
            };
            if restart {
                let params = s.params.clone();
                s = Swap::new(models, seed, params, limits)?;
                note(&mut s, "restarted".into(), Level::Info);
            }
            (wall0, sim0) = (Instant::now(), s.t);
        }
        if !paused {
            let begun = Instant::now();
            let target = sim0 + wall0.elapsed().as_secs_f64() * speed;
            while s.t < target && begun.elapsed() < BUDGET {
                s.period();
            }
            if s.t < target - 0.1 {
                (wall0, sim0) = (Instant::now(), s.t);
            }
        }
        for n in std::mem::take(&mut s.notes) {
            if !emit(&stream::event(&n)) {
                return Ok(());
            }
        }
        let now = Instant::now();
        if now >= next_state {
            if !emit(&stream::state(&s)) {
                return Ok(());
            }
            next_state = (next_state + STATE_WALL).max(now);
        }
        std::thread::sleep(Duration::from_millis(2));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::run::default_models;

    #[test]
    fn parses_every_command() {
        let set = command(r#"{"set":{"speed_scale":1.5,"hover_m":0.8}}"#).unwrap();
        assert_eq!(
            set,
            Command::Set(vec![("speed_scale".into(), 1.5), ("hover_m".into(), 0.8)])
        );
        assert_eq!(
            command(r#"{"fault":"latch_stuck","on":true}"#),
            Ok(Command::Fault("latch_stuck".into(), true))
        );
        assert_eq!(command(r#"{"pause":false}"#), Ok(Command::Pause(false)));
        assert_eq!(command(r#"{"speed": 4}"#), Ok(Command::Speed(4.0)));
        assert_eq!(command(r#"{"restart":true}"#), Ok(Command::Restart));
        for bad in [
            r#"{"set":{"a":"x"}}"#,
            r#"{"fault":"latch_stuck"}"#,
            r#"{"pause":1}"#,
            r#"{"jump":1}"#,
            "nope",
        ] {
            assert!(command(bad).is_err(), "{bad}");
        }
        assert_eq!(clamp_speed(50.0), 10.0);
        assert_eq!(clamp_speed(0.0), 0.1);
    }

    #[test]
    fn set_clamps_and_faults_switch_with_events() {
        let models = default_models();
        let mut s = Swap::new(&models, 1, Params::default(), limits(&models).unwrap()).unwrap();
        s.notes.clear();
        let (mut speed, mut paused) = (1.0, false);
        let cmd = command(r#"{"set":{"speed_scale":9,"nope":1}}"#).unwrap();
        assert!(!apply(&mut s, cmd, &mut speed, &mut paused));
        assert_eq!(s.params.speed_scale, 2.0);
        let cmd = command(r#"{"fault":"latch_stuck","on":true}"#).unwrap();
        apply(&mut s, cmd, &mut speed, &mut paused);
        assert!(s.world.button_jammed(0) && !s.world.button_jammed(1));
        assert_eq!(s.faults, vec![Fault::LatchStuck]);
        let texts: Vec<&str> = s.notes.iter().map(|n| n.text.as_str()).collect();
        assert!(texts[0].contains("clamped") && texts[1].contains("unknown setting nope"));
        assert!(texts[2].starts_with("fault latch_stuck on"));
    }

    #[test]
    fn hello_lists_the_model_steps_params_faults_and_checks() {
        let models = default_models();
        let s = Swap::new(&models, 1, Params::default(), limits(&models).unwrap()).unwrap();
        let hello = parse(&stream::hello(&s)).unwrap();
        assert_eq!(hello.get("type"), Some(&Json::Str("hello".into())));
        assert_eq!(
            hello.get("nq"),
            Some(&Json::Num(s.world.data.qpos().len() as f64))
        );
        let Some(Json::Arr(steps)) = hello.get("steps") else {
            panic!("steps")
        };
        assert_eq!(steps.len(), 8);
        let Some(Json::Obj(params)) = hello.get("params") else {
            panic!("params")
        };
        assert!(params.len() >= 5);
        for (_, p) in params {
            let n = |k| match p.get(k) {
                Some(Json::Num(x)) => *x,
                _ => panic!("{k}"),
            };
            assert!(n("min") <= n("value") && n("value") <= n("max"));
        }
        let Some(Json::Obj(faults)) = hello.get("faults") else {
            panic!("faults")
        };
        assert!(faults.len() >= 3);
        let checks = hello.get("checks").unwrap();
        assert_eq!(
            checks.get("arm_contacts").unwrap().get("limit"),
            Some(&Json::Num(0.0))
        );
        let state = parse(&stream::state(&s)).unwrap();
        let qpos = state.get("qpos").unwrap();
        assert!(matches!(qpos, Json::Arr(q) if q.len() == s.world.data.qpos().len()));
        assert!(state
            .get("arms")
            .unwrap()
            .get("B")
            .unwrap()
            .get("torque_limit")
            .is_some());
    }
}
