//! The fidelity switch, `--fidelity` or `[fidelity] mode` in robot.toml: the joint drives' `sim::devices::Fidelity`, which also picks the cell model.

use serde::Deserialize;
pub use sim::devices::Fidelity;

/// The swap cell model of a fidelity.
pub trait CellModel {
    /// Welds and a linear charge at ideal fidelity; friction grasps, the latch's tooth and contact charging at high.
    fn model(self) -> &'static str;
}

impl CellModel for Fidelity {
    /// The cell model of this fidelity, relative to the models folder.
    fn model(self) -> &'static str {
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
