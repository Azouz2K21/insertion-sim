# Scenario format (TOML)

A scenario is data: the sim reads it, the tools read its criteria. Units: SI unless the key says otherwise.

```toml
name = "nominal"
description = "One insertion into the socket moving with breathing and heartbeat motion"
seed = 1                      # base seed; a sweep adds the run index
duration_s = 20.0             # sim time limit
physics_dt_s = 0.0005
control_period_s = 0.002

[start]
joint_positions_rad = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]   # replaced by the model's start pose if omitted

[socket]                      # nominal socket pose in the robot base frame
position_m = [0.80, 0.00, 0.40]
rpy_deg = [0.0, 0.0, 0.0]
# debris = true               # optional: a soft foreign object 24 mm before the seat (a jam)

[[socket.motion]]             # periodic motion of the socket carrier, summed
axis = [0.0, 0.0, 1.0]        # in the base frame
amplitude_mm = 2.0
frequency_hz = 0.25           # breathing
phase_deg = 0.0

[[socket.motion]]
axis = [0.0, 0.0, 1.0]
amplitude_mm = 0.5
frequency_hz = 1.2            # heartbeat
phase_deg = 0.0

[devices]
encoder_noise_counts = 1.0
ft_noise_n = 0.5
ft_latency_periods = 1
tracker_noise_mm = 0.2
tracker_rate_hz = 100.0
tracker_latency_periods = 5

[randomize]                   # drawn per run from the run's seed; ranges are uniform [lo, hi]
rail_friction = [0.15, 0.40]
socket_offset_mm = [-2.0, 2.0]          # per axis, added to the nominal position
socket_yaw_deg = [-1.0, 1.0]
motion_phase_deg = [0.0, 360.0]

[[faults]]                    # zero or more
kind = "encoder_dropout"      # encoder_dropout, stuck_joint, ft_bias, latency_spike, torque_limit, message_loss
start_s = 4.0
duration_s = 0.5
joint = 2                     # encoder_dropout, stuck_joint, torque_limit
# force_n = [0.0, 0.0, 25.0]  # ft_bias
# delay_ms = 60               # latency_spike
# sensor = "ft"               # latency_spike: ft, tracker or all
# limit_nm = 20.0             # torque_limit
# direction = "command"       # message_loss: command or sensor
# count = 3                   # message_loss: consecutive messages lost

[criteria]
outcome = "success"           # success or safe_abort
expected_fault = ""           # with safe_abort: the fault the controller must name
max_push_n = 136.0            # peak axial force; sweep: 95th percentile
max_insert_time_s = 7.5       # entering Insert to seated
max_final_position_error_mm = 0.5
max_final_side_load_n = 40.0  # payload still pressed into the rails at the end
max_misalignment_deg = 1.0
max_tracking_rms_mm = 1.0
max_tracking_max_mm = 2.0
max_seated_pull_n = 15.0      # under half the 34 N connector friction that holds the plug, so a pull cannot unseat it
```

The precision limits come from the connector: it floats ±3 mm, so the plug must arrive well inside that while the socket moves. They are requirements, not values fitted to results. The side load limit says the rails only guide the payload: at rest the arm carries the tool, so the payload presses on the rails with well under the tool's 62 N weight.
