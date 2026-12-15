# insertion-sim

Simulation test bench for a force-limited robotic insertion into a moving target. The robot software (Rust, async) runs unchanged against simulated hardware (MuJoCo physics plus device models) over the same bus interface a hardware driver would use. Every run is deterministic, recorded and checked automatically.

Work in progress. Architecture: [docs/architecture.md](docs/architecture.md). Scenario files: [docs/scenario-format.md](docs/scenario-format.md).
