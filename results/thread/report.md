# Thread insertion results

## Single run: thread_nominal seed 1 (predict)

Outcome success, determinism hash `6b40979ebea7`, repeat `6b40979ebea7`

| Target | Depth error (um) | Lateral error (um) | Vessel clearance (um) | Peak force (mN) | Dimple (um) | Surface speed at puncture (um/s) |
|---|---|---|---|---|---|---|
| 9 | 2.4 | 1.7 | 550 | 1.75 | 107 | -152 |
| 8 | 1.5 | 1.8 | 935 | 1.76 | 107 | -117 |
| 12 | -1.7 | 2.1 | 1508 | 1.77 | 108 | 404 |
| 13 | 0.1 | 1.4 | 797 | 1.75 | 108 | -34 |
| 14 | -1.6 | 1.3 | 104 | 1.76 | 108 | 19 |
| 15 | 3.4 | 1.5 | 193 | 1.75 | 107 | 29 |

![telemetry](telemetry.png)

## Sweep and ablation (same seeds, one column per motion compensation)

| Metric | predict | delayed | none |
|---|---|---|---|
| Runs passing all criteria | 197 / 200 | 194 / 200 | 0 / 200 |
| Threads placed (of requested) | 1188 / 1200 | 1184 / 1200 | 1044 / 1200 |
| Failed insertions (not placed or out of tolerance) | 12 | 16 | 724 |
| Depth error, mean signed (um) | 3.9 | 4.9 | 0.6 |
| Depth error, mean / p95 / max abs (um) | 4.5 / 11.4 / 27.5 | 6.6 / 20.3 / 35.5 | 49.4 / 117.1 / 182.7 |
| Lateral error, mean / p95 / max (um) | 1.6 / 2.7 / 4.1 | 2.7 / 6.5 / 12.2 | 7.4 / 17.8 / 33.4 |
| Surface speed at puncture, p95 (um/s) | 311 | 736 | 794 |
| Needle-surface speed error at puncture, p95 (um/s) | 283 | 462 | 795 |
| Closest placed thread to a vessel wall (um) | 56.9 | 56.5 | 44.2 |
| Peak needle force, p95 (mN) | 3.52 | 3.52 | 3.54 |
| Dimple depth at puncture, p95 (um) | 285 | 284 | 270 |
| Tracking error RMS, mean (um) | 1.6 | 5.5 | 69.9 |
| Threads per minute, mean | 56.6 | 61.8 | 59.1 |
| Runs ending failure (motion_anomaly) | 3 | 5 | 34 |
| Runs ending success | 197 | 195 | 166 |

![distributions](distributions.png)

## Faults (seed 1)

| Scenario | Injected | Outcome | Named | Detection (ms) | Needle out after detection (ms) | Placed | Result |
|---|---|---|---|---|---|---|---|
| thread_fault_arrhythmia | arrhythmia | safe_abort | motion_anomaly | 280 | 0 | 2 | pass |
| thread_fault_depth_dropout | depth_dropout | safe_abort | depth_dropout | 24 | 24 | 1 | pass |
| thread_fault_encoder_glitch | encoder_glitch | safe_abort | encoder_glitch | 0 | 16 | 1 | pass |
| thread_fault_latency_spike | latency_spike | safe_abort | latency_spike | 1 | 4 | 1 | pass |
| thread_fault_motion_surge | motion_surge | safe_abort | motion_anomaly | 105 | 50 | 2 | pass |
| thread_fault_needle_stuck | needle_stuck | safe_abort | needle_stuck | 43 | 312 | 2 | pass |
| thread_fault_thread_not_released | thread_not_released | safe_abort | thread_not_released | 510 | 0 | 1 | pass |
| thread_fault_vessel_too_close | vessel_too_close | success | 8:vessel_too_close | 65 | 24 | 6 | pass |

## Faults over seeds

| Scenario | Runs | Passing all criteria | Right outcome and fault named | Detection min / median / max (ms) | Needle out after detection, max (ms) | Checks failed (runs) |
|---|---|---|---|---|---|---|
| thread_fault_arrhythmia | 20 | 20 | 20 | 280 / 359 / 419 | 16 | - |
| thread_fault_depth_dropout | 20 | 20 | 20 | 24 / 27 / 31 | 36 | - |
| thread_fault_encoder_glitch | 20 | 20 | 20 | 0 / 1 / 2 | 28 | - |
| thread_fault_latency_spike | 20 | 20 | 20 | 0 / 1 / 1 | 4 | - |
| thread_fault_motion_surge | 20 | 18 | 20 | 105 / 188 / 253 | 108 | max_depth_error_um (2), max_lateral_error_um (1) |
| thread_fault_needle_stuck | 20 | 20 | 20 | 31 / 43 / 70 | 654 | - |
| thread_fault_thread_not_released | 20 | 20 | 20 | 488 / 561 / 617 | 0 | - |
| thread_fault_vessel_too_close | 20 | 20 | 20 | 38 / 56 / 69 | 28 | - |

