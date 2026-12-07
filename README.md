# gimbal-stabilization-sim

An educational, dependency-free C++20 simulator of a **two-axis camera gimbal**
(pan and tilt) holding a commanded pointing angle while a simulated platform
shakes it. It models rigid-body axis dynamics, a bounded torque actuator, a PID
controller with anti-windup, noisy angle and gyro sensors, and a repeatable CLI
that writes a CSV trace.

> **Non-weaponized, camera-only.** This is a control-systems teaching model for
> camera pointing. It contains no targeting, tracking, object detection, weapon,
> or hardware-interface code.

The simulator is deliberately small: one plant class per axis, one PID class,
one deterministic noise source, and a fixed-step driver. There are no runtime
dependencies beyond the C++20 standard library.

## What it simulates

- **Plant.** Each axis is a rigid rotor with inertia `J`, viscous damping `b`,
  and an external disturbance torque `tau_d`:
  `J * angle_ddot = torque_actuator - b * angle_dot + tau_d`.
  Pan and tilt are independent; there is no cross-coupling.
- **Bounded actuator.** The commanded torque is clamped to a per-axis limit and
  then slew-limited (`torque_rate_limit`, N m/s), so the applied torque cannot
  jump instantaneously.
- **PID control.** Proportional, integral and derivative terms; derivative acts
  on the measured gyro rate (not on the setpoint) and is low-pass filtered.
  Anti-windup combines conditional integration with an integral clamp. The
  effective controller output limit is the lower of the configured
  `output_limit` and the axis actuator limit, so a stricter PID limit is never
  widened by the axis.
- **Sensors.** Additive white Gaussian noise on both angle and rate channels.
  Noise is generated with `std::mt19937_64` plus an explicit Box-Muller
  transform, so a seed produces a fixed sequence without relying on
  implementation-defined standard distributions. Each of the four channels is
  seeded by mixing the full 64-bit user seed with its channel id (SplitMix64),
  so seeds that differ only in high bits do not collide.
- **Scenario.** `stabilize` holds zero pan/tilt against a two-tone disturbance
  torque that fades in over three seconds. `step` additionally commands a
  +10 deg pan step at 1 s and a -8 deg tilt step at 2 s.
- **Output.** Fixed-precision CSV at a configurable rate, plus a summary of RMS
  and peak pointing error, maximum torque and saturation counts on stderr.
  Summary statistics are accumulated at every physics step, so they do not
  depend on the CSV log rate; saturation counts are physics steps.

## Requirements

- A C++20 compiler (`c++`, `g++` or `clang++`)
- GNU Make

Tested with `g++` and `clang++` on Linux and macOS; CI builds with both
compilers on Ubuntu.

## Build, test and run

```sh
make            # build ./build/gimbal_sim
make test       # unit tests + end-to-end CLI tests
make demo       # run the default scenario, write build/demo.csv
```

`make test` builds both binaries, runs 43 C++ tests, then runs
`tests/cli_test.sh` against the real executable. A sanitizer build is also
available:

```sh
make test-sanitize   # rebuilds with ASan + UBSan and runs the same tests
```

Run the simulator directly:

```sh
./build/gimbal_sim --help
./build/gimbal_sim --duration 8 --seed 42 --output build/demo.csv
./build/gimbal_sim --duration 8 --seed 42 --open-loop --output build/open.csv
./build/gimbal_sim --duration 6 --scenario step --seed 7 --quiet > build/step.csv
```

With `--output -` (the default), CSV goes to stdout and the summary to stderr.
Use `--quiet` when piping CSV.

### CLI options

| Option | Default | Meaning |
| --- | --- | --- |
| `--duration SEC` | `8` | Simulated time; must be a whole number of physics steps |
| `--seed N` | `42` | Unsigned 64-bit noise seed |
| `--physics-hz HZ` | `1000` | Integration rate |
| `--control-hz HZ` | `200` | PID update rate; must divide the physics rate |
| `--log-hz HZ` | `100` | CSV rate; must divide the physics rate |
| `--noise-deg DEG` | `0.05` | Angle sensor noise, one sigma |
| `--noise-rate-dps DPS` | `0.5` | Gyro noise, one sigma |
| `--scenario NAME` | `stabilize` | `stabilize` or `step` |
| `--open-loop` | off | Disable feedback for a comparison run |
| `--output PATH` | `-` | CSV file path, or `-` for stdout |
| `--quiet` | off | Suppress the stderr summary |
| `--help` | - | Print usage |

Invalid options, impossible rates, non-finite numbers and unknown scenarios
exit non-zero with a message. Physics/control/log rates must be related by
integer ratios; this keeps row timing exact and the trace repeatable.

The duration must land exactly on the fixed-step grid: `duration * physics_hz`
must be a whole number of steps. Off-grid and sub-step durations are rejected
rather than silently rounded, and the check happens before any integer
conversion or sample allocation. Runs are capped at 5,000,000 physics steps and
1,000,000 CSV rows; anything larger is rejected with an error instead of
attempting a huge allocation.

### CSV columns

| Column | Unit | Meaning |
| --- | --- | --- |
| `time_s` | s | Sample time |
| `pan_ref_deg`, `tilt_ref_deg` | deg | Commanded pointing angle |
| `pan_angle_deg`, `tilt_angle_deg` | deg | Simulated axis angle |
| `pan_rate_dps`, `tilt_rate_dps` | deg/s | Simulated axis rate |
| `pan_torque_nm`, `tilt_torque_nm` | N m | Applied torque after limits |
| `pan_saturated`, `tilt_saturated` | 0/1 | Commanded torque was at the limit at this sample |

Values use six decimal places and the classic locale, so the file is stable
across runs and machine locale settings.

## Demo result

`make demo` runs the default 8 s stabilization scenario and prints:

```text
scenario=stabilize seed=42 samples=801 duration=8.000s
pan : rms=0.6029 deg peak=1.3141 deg max_torque=0.1582 Nm saturated=0 steps
tilt: rms=0.1793 deg peak=0.4545 deg max_torque=0.0513 Nm saturated=0 steps
```

For comparison, the same disturbance with feedback disabled:

```text
scenario=stabilize seed=42 samples=801 duration=8.000s
pan : rms=6.8970 deg peak=13.0763 deg max_torque=0.0000 Nm saturated=0 steps
tilt: rms=6.3719 deg peak=14.1578 deg max_torque=0.0000 Nm saturated=0 steps
```

The first rows of `build/demo.csv`:

```csv
time_s,pan_ref_deg,pan_angle_deg,pan_rate_dps,pan_torque_nm,pan_saturated,tilt_ref_deg,tilt_angle_deg,tilt_rate_dps,tilt_torque_nm,tilt_saturated
0.000000,0.000000,0.000000,0.000000,0.000000,0,0.000000,0.000000,0.000000,0.000000,0
0.010000,0.000000,-0.000656,-0.124857,-0.006066,0,0.000000,-0.000355,-0.033726,0.000996,0
0.020000,0.000000,-0.002208,-0.184039,-0.003173,0,0.000000,-0.001225,-0.136746,-0.003851,0
0.030000,0.000000,-0.003769,-0.111885,0.004841,0,0.000000,-0.002503,-0.099165,0.002376,0
```

The `step` scenario (6 s, seed 42) responds to the two commanded steps:

```text
scenario=step seed=42 samples=601 duration=6.000s
pan : rms=1.3263 deg peak=10.3436 deg max_torque=0.9607 Nm saturated=0 steps
tilt: rms=0.9258 deg peak=8.1584 deg max_torque=0.6130 Nm saturated=0 steps
```

The peak error in the step scenario includes the moment the reference jumps;
afterwards the error oscillates around the new reference while the controller
rejects the ongoing disturbance.

## Repeatability

For the same binary, seed and arguments, the CSV is byte-for-byte identical
(`tests/cli_test.sh` checks this with `cmp`). Noise uses a fixed integer engine
and an explicit uniform mapping, so changing the standard library does not
silently change the random stream. Byte identity across different operating
systems is not promised: `sin`, `cos` and `exp` can differ in the last bits
between math libraries.

## Tests

`make test` runs 43 C++ test cases and a shell-level CLI test:

- PID: proportional sign and gain, output clamp, integral accumulation and
  clamp, derivative on measurement (no setpoint kick), first-order derivative
  filtering, conditional-integration anti-windup, supplied gyro rate, reset.
- Axis: torque limit, torque slew limit, constant-torque rigid-body motion,
  viscous damping steady state, disturbance response, reset and invalid dt.
- Noise: same-seed equality, different-seed divergence, full 64-bit seed use,
  distinct per-channel streams, zero sigma, and mean/variance bounds over
  200,000 samples.
- CSV: exact header, 11 parsed fields, fixed precision, no stray newline.
- Simulation: sample timing and row count, final partial interval, determinism,
  seed sensitivity, step references, closed-loop improvement over open loop,
  actuator bounds, saturation reporting, PID output limits below and above the
  actuator limit, summary metrics independent of the log rate, rejection of
  huge/non-finite/off-grid/sub-step durations, and rejection of invalid
  configurations.
- CLI: same-argument byte equality, header, row count, seed sensitivity
  (including high seed bits), step references, summary sample count,
  log-rate-independent summary metrics, duration validation, `--help`, and
  non-zero exit for an unknown flag.

## Assumptions

- One independent rigid body per axis; inertia and damping are constant.
- Pan and tilt do not couple, and gravity is not modelled.
- The disturbance is an equivalent two-tone torque with a smooth start-up
  envelope, not a full moving-base or aerodynamic model.
- The motor delivers commanded torque immediately up to the torque and slew
  limits; there is no gear backlash, cogging, friction or back-EMF model.
- Sensors are the true state plus additive white Gaussian noise; there is no
  quantization, bias, drift or latency.
- The default gains are hand-tuned for the default plant. They are teaching
  values, not certified tuning for a physical gimbal.
- The simulator runs in simulated time only; it is not a real-time loop and has
  no hardware interface.

## Limitations

- No camera optics, image plane, target, or visual servoing: "pointing angle" is
  the only quantity controlled.
- No 3-D attitude model, gimbal lock, or cross-axis inertia coupling.
- The actuator is a torque source, not a detailed motor/gear model.
- Fixed-step semi-implicit Euler is used; very large timesteps or extreme gains
  can still produce unrealistic results even though the actuator is bounded.
- CSV output is a single trace per run; there is no plotting or analysis tool.
- This is not a flight-qualified or safety-critical simulation and must not be
  used to tune real hardware.

## License

MIT License, Copyright (c) 2026 Cem C. See [LICENSE](LICENSE).
