# Prometheus

Prometheus is a deterministic software-in-the-loop laboratory for reusable launch-vehicle powered descent.

The simulator models six-degree-of-freedom vehicle motion, propulsion, atmosphere, wind, sensors, actuators, failures, and touchdown. A separate flight-computer process runs navigation, guidance, control, and fault handling without access to simulator truth.

The main components are:

- Fixed-step RK4 vehicle simulation with variable mass, aerodynamic forces and moments, ignition, thrust, actuator dynamics, and HDF5 telemetry
- IMU, GNSS, barometer, and radar-altimeter models with independent rates, noise, latency, dropout, and injected faults
- A 15-state error-state Kalman filter with covariance, innovation, and sensor-health telemetry
- A 200 Hz flight executive with 20 Hz receding-horizon guidance, quaternion attitude control, engine allocation, and recovery logic
- Deterministic replay, process-separated Monte Carlo runs, fault experiments, timing measurements, and a self-contained telemetry viewer

## Build

Create and activate a Python environment, then install the analysis and code-generation dependencies.

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r tools/requirements-viewer.txt -r tools/requirements-codegen.txt
```

The checked-in presets provide clean vcpkg and MSYS2 Release builds:

```powershell
cmake --preset windows-vcpkg
cmake --build --preset windows-vcpkg
ctest --preset windows-vcpkg
```

With vcpkg:

```powershell
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE="$env:VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake" -DVCPKG_TARGET_TRIPLET=x64-windows-static
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

With MSYS2 packages:

```powershell
$env:Path = "C:\msys64\mingw64\bin;$env:Path"
C:\msys64\mingw64\bin\cmake.exe -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=C:/msys64/mingw64 -DCMAKE_C_COMPILER=C:/msys64/mingw64/bin/gcc.exe -DCMAKE_CXX_COMPILER=C:/msys64/mingw64/bin/g++.exe
C:\msys64\mingw64\bin\cmake.exe --build build --parallel
C:\msys64\mingw64\bin\ctest.exe --test-dir build --output-on-failure
```

### Optional Rust flight core

`prometheus_fsw` is the default C++ flight computer. Enabling `PROMETHEUS_BUILD_RUST_CORE` also builds `prometheus_fsw_rust`, which uses the Rust executive core, and `prometheus_fsw_compare`, which runs the C++ and Rust cores from the same inputs and checks their outputs.

The Rust library is dependency-free and `no_std`. It keeps bounded state behind a fixed C ABI for flight modes, sensor timeouts, guidance fallback state and hover response, fault debounce and latching, and actuator safety clamps. The simulator, EKF, guidance solver, and controller remain C++.

With a Rust toolchain matching the selected C++ compiler:

```powershell
cmake --preset windows-msys2-rust
cmake --build --preset windows-msys2-rust
ctest --preset windows-msys2-rust -R "rust_core|RustExecutive|rust_process"
```

## Run

```powershell
python tools/run_lab.py --sim build/bin/prometheus_sim.exe --fsw build/bin/prometheus_fsw.exe --scenario scenarios/nominal.scn --output out/nominal.h5 --summary out/nominal.json
```

The simulator and flight computer run as separate processes. The flight computer receives timestamped sensor envelopes and actuator acknowledgements and returns navigation, flight, and actuator-command messages.

`run_lab.py` writes HDF5 telemetry and a JSON summary with navigation error, terminal state, guidance activity, fault masks, and timing data.

Run the navigation scenario with deterministic replay:

```powershell
python tools/run_lab.py --sim build/bin/prometheus_sim.exe --fsw build/bin/prometheus_fsw.exe --scenario scenarios/navigation.scn --output out/navigation.h5 --summary out/navigation.json --repeat 2
```

Run the complete powered-descent scenario:

```powershell
python tools/run_lab.py --sim build/bin/prometheus_sim.exe --fsw build/bin/prometheus_fsw.exe --scenario scenarios/powered_descent.scn --output out/powered-descent.h5 --summary out/powered-descent.json --repeat 2
```

Flight telemetry includes the active guidance source, solve outcome, constraint margins, objective value, iteration count, desired attitude, control saturation, thrust residual, mode, and latched faults.

Run the fault experiments:

```powershell
python tools/run_fault_lab.py --sim build/bin/prometheus_sim.exe --fsw build/bin/prometheus_fsw.exe --manifest config/fault_campaign_v1.json --output out/fault-campaign --repeat 2
```

The campaign covers severe winds, GNSS dropout and bias, radar freeze, IMU bias steps, partial thrust loss, restricted gimbal movement, and a guidance timeout.

## Monte Carlo

```powershell
python tools/run_monte_carlo.py --sim build/bin/prometheus_sim.exe --fsw build/bin/prometheus_fsw.exe --scenario scenarios/powered_descent.scn --runs 50000 --workers 24 --seed 43004 --fault-probability 0.02 --replay-count 2 --bootstrap 2000 --checkpoint out/monte-carlo-runs/campaign.jsonl --output out/monte-carlo.json --trajectories out/monte-carlo.npz
```

Every trajectory uses the process-separated simulator and flight computer. The report records the run configuration, dispersions, estimator error, touchdown statistics, terminal state, fuel reserve, confidence intervals, replay hashes, and per-condition counts. Checkpoints allow interrupted runs to continue with the same inputs.

## Telemetry viewer

Generate and verify a self-contained viewer from any telemetry file with:

```powershell
python tools/view_telemetry.py out/fault-campaign/navigation_degradation.h5 --output out/navigation-faults.html --max-frames 240
python tools/verify_viewer.py out/navigation-faults.html --telemetry out/fault-campaign/navigation_degradation.h5
```

## Real-time measurements

The real-time runner starts several independent simulator and flight-computer pairs and records flight-loop compute time, external process latency, scheduled-release latency, and host release lateness.

```powershell
python tools/run_realtime.py --sim build/bin/prometheus_sim.exe --fsw build/bin/prometheus_fsw.exe --scenario scenarios/powered_descent.scn --output out/realtime.json --artifact-dir out/realtime-artifacts --instances 4 --soak-seconds 20 --deadline-ns 5000000
```

The report includes sample counts, percentiles, maxima, and misses for each 5 ms timing series. See [benchmarks/README.md](benchmarks/README.md) for a recorded run.

## Packaging

Create and verify the portable archive with:

```powershell
cmake --build build --target package_smoke
```

The archive contains the executables, runtime libraries, scenarios, configuration files, tools, and documentation. Verification extracts it to a temporary directory and runs a process-separated landing.

The checked-in guidance model is regenerated with:

```powershell
python -m pip install -r tools/requirements-codegen.txt
python tools/generate_guidance_model.py
```

Navigation modes are `nominal` with GNSS aiding, `altitude_aided` when GNSS is unavailable but an altitude sensor remains healthy, and `inertial_only` when only the IMU remains healthy. IMU loss is reported as `invalid`; the flight computer continues issuing commands and publishing its last finite state so recovery is observable. Healthy measurements can restore normal operation after a fault clears.
