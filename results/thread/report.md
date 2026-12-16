# Thread insertion results

## Single run: thread_nominal seed 1 (predict)

Outcome success, determinism hash `4f4497e118a0`, repeat `4f4497e118a0`

| Target | Depth error (um) | Lateral error (um) | Vessel clearance (um) | Peak force (mN) | Dimple (um) | Surface speed at puncture (um/s) |
|---|---|---|---|---|---|---|
| 9 | 2.5 | 1.6 | 550 | 1.75 | 107 | -152 |
| 8 | 0.9 | 1.8 | 935 | 1.76 | 107 | -117 |
| 12 | -1.8 | 2.1 | 1508 | 1.76 | 107 | 404 |
| 13 | -0.8 | 1.5 | 797 | 1.74 | 107 | -40 |
| 14 | -1.2 | 1.3 | 104 | 1.76 | 108 | 19 |
| 15 | 3.2 | 1.5 | 193 | 1.76 | 108 | 29 |

![telemetry](telemetry.png)

## Sweep and ablation (same seeds, one column per motion compensation)

| Metric | predict | delayed | none |
|---|---|---|---|
| Runs passing all criteria | 195 / 200 | 193 / 200 | 0 / 200 |
| Threads placed (of requested) | 1183 / 1200 | 1179 / 1200 | 981 / 1200 |
| Failed insertions (not placed or out of tolerance) | 17 | 21 | 757 |
| Depth error, mean signed (um) | 4.0 | 4.7 | 1.3 |
| Depth error, mean / p95 / max abs (um) | 4.5 / 11.6 / 32.7 | 6.4 / 19.6 / 35.0 | 49.7 / 117.6 / 180.6 |
| Lateral error, mean / p95 / max (um) | 1.6 / 2.7 / 4.1 | 2.7 / 6.5 / 12.2 | 7.5 / 18.1 / 33.4 |
| Surface speed at puncture, p95 (um/s) | 311 | 740 | 798 |
| Needle-surface speed error at puncture, p95 (um/s) | 377 | 568 | 799 |
| Closest placed thread to a vessel wall (um) | 56.9 | 56.5 | 44.2 |
| Peak needle force, p95 (mN) | 3.51 | 3.51 | 3.54 |
| Dimple depth at puncture, p95 (um) | 284 | 284 | 284 |
| Tracking error RMS, mean (um) | 1.6 | 5.5 | 69.9 |
| Threads per minute, mean | 56.5 | 61.6 | 57.1 |
| Runs ending failure (motion_anomaly) | 5 | 6 | 47 |
| Runs ending success | 195 | 194 | 153 |

![distributions](distributions.png)

## Faults (seed 1)

| Scenario | Injected | Outcome | Named | Detection (ms) | Needle out after detection (ms) | Placed | Result |
|---|---|---|---|---|---|---|---|
| thread_fault_arrhythmia | arrhythmia | safe_abort | motion_anomaly | 280 | 0 | 2 | pass |
| thread_fault_depth_dropout | depth_dropout | safe_abort | depth_dropout | 24 | 24 | 1 | pass |
| thread_fault_encoder_glitch | encoder_glitch | safe_abort | encoder_glitch | 0 | 16 | 1 | pass |
| thread_fault_latency_spike | latency_spike | safe_abort | latency_spike | 1 | 4 | 1 | pass |
| thread_fault_motion_surge | motion_surge | safe_abort | motion_anomaly | 97 | 46 | 2 | pass |
| thread_fault_needle_stuck | needle_stuck | safe_abort | needle_stuck | 43 | 306 | 2 | pass |
| thread_fault_thread_not_released | thread_not_released | safe_abort | thread_not_released | 508 | 0 | 1 | pass |
| thread_fault_vessel_too_close | vessel_too_close | success | 8:vessel_too_close | 65 | 24 | 6 | pass |

