# Third-party components

| Component | Use | Licence |
|---|---|---|
| MuJoCo 4.1.0 (Google DeepMind) | physics engine, linked from the official release | Apache-2.0 |
| UR10e model from MuJoCo Menagerie (ROS-Industrial) | arm geometry, inertias and meshes in `models/` | BSD-3-Clause, see `models/ur10e/LICENSE` |

Rust crates are pinned in `Cargo.lock` and Python packages in `tools/requirements*.txt`; their licences are in each package's metadata (`cargo metadata`, `pip show`).
