//! The fidelity switch, `--fidelity` or `[fidelity] mode` in robot.toml: the same name, values and default as `sim::devices::Fidelity`.

use serde::Deserialize;

/// How much of the cell is modelled.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Fidelity {
    /// Welds hold grasps and the latch, charge rises linearly in a slot (the original model).
    Ideal,
    /// Friction-only grasps, the latch held by its tooth, charging through contacts on a CC-CV curve.
    #[default]
    High,
}

impl std::str::FromStr for Fidelity {
    type Err = String;
    fn from_str(s: &str) -> Result<Fidelity, String> {
        match s {
            "ideal" => Ok(Fidelity::Ideal),
            "high" => Ok(Fidelity::High),
            _ => Err(format!("fidelity must be ideal or high, not {s}")),
        }
    }
}

impl Fidelity {
    pub fn name(self) -> &'static str {
        match self {
            Fidelity::Ideal => "ideal",
            Fidelity::High => "high",
        }
    }

    /// The cell model of this fidelity, relative to the models folder.
    pub fn model(self) -> &'static str {
        match self {
            Fidelity::Ideal => "swap_cell.xml",
            Fidelity::High => "swap_cell_high.xml",
        }
    }
}

#[derive(Deserialize)]
struct Toml {
    fidelity: Option<Section>,
}

#[derive(Deserialize)]
struct Section {
    #[serde(default)]
    mode: Fidelity,
}

/// `[fidelity] mode` of robot.toml; high when the table or key is absent.
pub fn from_robot_toml(text: &str) -> Result<Fidelity, String> {
    let t: Toml = toml::from_str(text).map_err(|e| format!("robot.toml: {e}"))?;
    Ok(t.fidelity.map_or(Fidelity::default(), |s| s.mode))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_parse_and_robot_toml_defaults_to_high() {
        assert_eq!("ideal".parse::<Fidelity>(), Ok(Fidelity::Ideal));
        assert_eq!("high".parse::<Fidelity>(), Ok(Fidelity::High));
        assert!("low".parse::<Fidelity>().is_err());
        assert_eq!(from_robot_toml("[arm]\nx = 1\n"), Ok(Fidelity::High));
        assert_eq!(
            from_robot_toml("[fidelity]\nmode = \"ideal\"\nother = 2\n"),
            Ok(Fidelity::Ideal)
        );
        assert_eq!(Fidelity::Ideal.model(), "swap_cell.xml");
    }
}
