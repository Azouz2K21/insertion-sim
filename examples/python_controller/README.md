# Bring your own controller: Python over gRPC

The robot in this repo is Rust, but the sim does not care what drives it. Anything that speaks the `HardwareBus.Cycle` stream in `proto/insertion/v1/hal.proto` can be the controller. `controller.py` is one in about 100 lines of Python. It:

1. Opens the stream with command 0 (drives on, zero velocity). The robot always speaks first; frame 0 answers with the start pose.
2. Each cycle reads frame k and checks that its `seq` answers command k.
3. Sends command k + 1: joint velocities from a joint-space P controller that turns the three wrist joints by 0.05, -0.05 and 0.2 rad, then holds.
4. After the requested sim time, closes its side of the stream. The sim then ends the run and writes its log.

It uses `tools/gen/insertion/v1/hal_pb2.py` for the messages and `channel.stream_stream` for the call, so no gRPC stubs are generated.

## Run it

Build the sim first (`cargo build --release`). Then, from the repo root:

```
python examples/python_controller/run.py                       # lockstep, as fast as the controller answers
python examples/python_controller/run.py --pace 1 --seconds 10 # each 2 ms cycle held to the wall clock
```

`run.py` starts the sim on a free port in 8350-8379 with `scenarios/examples/free_motion.toml` (the arm in free space, no faults, no pass criteria) and runs the controller in the same process. It prints:

- the controller's report: sim time, cycles, worst time from a frame in to the next command out, final joint error
- with `--pace`, the sim's view: deadline misses and response time percentiles (see `docs/realtime.md`)

The run log is `out/python_controller/run.mcap` (`python tools/dethash.py` hashes it like any other run), the per-cycle timing `out/python_controller/timing.csv`.

To drive a sim you started yourself:

```
target/release/sim --scenario scenarios/examples/free_motion.toml --port 8350 --out out/mine.mcap --pace 1
python examples/python_controller/controller.py --addr 127.0.0.1:8350 --seconds 5
```

## Writing your own

The contract, per cycle:

- Send exactly one `Command` per `SensorFrame`, with `seq` one higher than the last.
- `joint_velocity` is 6 joint speeds in rad/s; `drives_enabled = false` brakes the arm.
- Encoders are absolute counts, 2^20 per revolution (`models/robot.toml`).
- A frame with `frame_lost` set carries no readings: keep the last ones.
- With `--pace 1` the next command is due within the 2 ms period. A late one is counted as a deadline miss but still applied, so the run stays reproducible.
