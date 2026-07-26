# Prometheus architecture

Prometheus is a process-separated software-in-the-loop laboratory for one reusable booster during powered descent. The simulator owns truth, sensors, actuators, environment, and telemetry. The flight-computer process receives only timestamped sensor envelopes and actuator acknowledgements and returns navigation, flight, and actuator-command messages.

```text
Versioned scenario and seed
            |
            v
  Simulator process  -- sensor batch and acknowledgements -->  Flight-computer process
        ^                                                        |
        |---------------- navigation, flight, commands -----------|
            |
            v
  HDF5 telemetry, terminal summary, canonical replay hash
```

## Runtime components

`prometheus_sim` runs the deterministic fixed-step RK4 six-degree-of-freedom model. It updates variable mass properties, gravity, atmosphere, aerodynamic forces and moments, wind and gusts, engine ignition and thrust, actuator limits and lag, failures, sensor models, touchdown detection, and terminal constraints.

`prometheus_fsw` runs navigation and control at 200 Hz and guidance at 20 Hz. Navigation is a right-multiplicative 15-state error-state EKF. Guidance solves constrained receding-horizon quadratic subproblems. The executive handles flight modes, shifted-plan and braking fallback, observed thrust-efficiency adaptation, fault monitors, quaternion attitude control, rate damping, and constrained engine allocation.

The optional Rust flight core is a dependency-free `no_std` static library with bounded state and a fixed C ABI. It covers flight-mode transitions, sensor timeout evaluation, fallback state and hover response, fault debounce and latching, and final actuator safety clamps. `prometheus_fsw_rust` uses that core, while `prometheus_fsw_compare` evaluates the C++ and Rust paths from the same inputs. `prometheus_fsw` remains the default C++ executable.

The simulator, EKF, guidance solver, and controller remain in C++. The Rust core receives fixed-size scalar and array values and does not own protocol buffers, optimizer storage, or Eigen objects.

The versioned protocol is the only runtime connection between the two processes. The paced laboratory uses its line encoding, while the Monte Carlo runner cross-connects both process pipes with a compact binary encoding of the same fields. The simulator never sends truth state to flight software. `tools/verify_boundary.py` enforces the boundary, and an equivalence test requires both transports to produce identical telemetry hashes and summaries.

## Determinism and time

Scenario time is signed integer nanoseconds. Events align to 5 ms tick boundaries. Given an identical build, platform, scenario, and seed, the simulator hashes a canonical little-endian telemetry stream with FNV-1a. Repeated runs must produce the same hash.

The real-time harness can pace several independent simulator and flight-computer pairs. On Windows it assigns the pacer, simulator, flight loop, and guidance worker to separate logical processors. The report includes flight-loop compute time, external process latency, scheduled-release latency, and host release lateness with sample counts, percentiles, maxima, and missed 5 ms reference intervals.

## Experiments

Monte Carlo runs use the real simulator and flight-computer executables for every trajectory. Each report records the seed, dispersions, executable hashes, runtime versions, estimator error, terminal state, confidence intervals, and ordered result hash. An append-only checkpoint lets an interrupted run continue when its inputs still match.

Fault experiments cover navigation degradation, propulsion loss, actuator restrictions, and guidance delays. Telemetry viewers embed their data and Plotly runtime so they can be opened without a server or network connection.

## Release boundary

The portable archive contains both executables, runtime libraries, scenarios, configuration files, tools, and documentation. Package verification extracts it to a temporary path, checks its file manifest, runs a process-separated landing, and verifies the generated viewer.
