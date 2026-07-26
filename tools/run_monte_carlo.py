import argparse
import hashlib
import json
import math
import os
import platform
import subprocess
import sys
import tempfile
from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, wait
from pathlib import Path
from statistics import NormalDist

import numpy as np

from evidence import file_hash
from run_lab import flight_command


CHECKPOINT_SCHEMA_VERSION = 1
TERMINAL_VIOLATIONS = (
    "no_touchdown",
    "horizontal_position",
    "horizontal_speed",
    "vertical_speed",
    "tilt",
    "body_rate",
)
DISPERSION_DEFINITIONS = {
    "random_generator": "numpy_pcg64",
    "initial_position_sigma_m": [2.0, 2.0, 5.0],
    "initial_velocity_sigma_mps": [0.4, 0.4, 0.5],
    "dry_mass_scale": [0.98, 1.02],
    "propellant_scale": [0.98, 1.02],
    "horizontal_wind_delta_mps": [-3.0, 3.0],
    "gust_scale": [0.5, 1.5],
    "sensor_error_scale": [0.8, 1.2],
    "engine_thrust_uncertainty": [0.0, 0.05],
    "fault_time_s": [8.0, 18.0],
    "fault_thrust_scale": [0.75, 0.95],
}


def arguments():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim", type=Path, required=True)
    parser.add_argument("--fsw", type=Path, required=True)
    parser.add_argument("--scenario", type=Path, required=True)
    parser.add_argument("--runs", type=int, required=True)
    parser.add_argument("--workers", type=int, default=min(32, os.cpu_count() or 1))
    parser.add_argument("--max-in-flight", type=int)
    parser.add_argument("--seed", type=int, default=43_004)
    parser.add_argument("--fault-probability", type=float, default=0.02)
    parser.add_argument("--replay-count", type=int, default=2)
    parser.add_argument("--bootstrap", type=int, default=2_000)
    parser.add_argument("--confidence", type=float, default=0.95)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--trajectories", type=Path)
    parser.add_argument("--work-dir", type=Path)
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--keep-artifacts", action="store_true")
    return parser.parse_args()


def encoded(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":")).encode()


def digest(value):
    return hashlib.sha256(encoded(value)).hexdigest()


def scenario_values(path):
    values = {}
    order = []
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line:
            key, value = line.split("=", 1)
            values[key] = value
            order.append(key)
    return values, order


def vector(value):
    return np.array([float(part) for part in value.split(",")])


def formatted(value):
    if np.isscalar(value):
        return format(float(value), ".17g")
    return ",".join(format(float(part), ".17g") for part in value)


def scaled(value, scale):
    return formatted(vector(value) * scale)


def dispersions(base, count, seed, fault_probability):
    # One seeded generator produces the full ordered campaign.
    random = np.random.Generator(np.random.PCG64(seed))
    initial_position = vector(base["initial_position"]) + random.normal(
        [0.0, 0.0, 0.0], DISPERSION_DEFINITIONS["initial_position_sigma_m"], (count, 3)
    )
    initial_velocity = vector(base["initial_velocity"]) + random.normal(
        [0.0, 0.0, 0.0], DISPERSION_DEFINITIONS["initial_velocity_sigma_mps"], (count, 3)
    )
    dry_mass_scale = random.uniform(*DISPERSION_DEFINITIONS["dry_mass_scale"], count)
    propellant_scale = random.uniform(*DISPERSION_DEFINITIONS["propellant_scale"], count)
    wind = vector(base["steady_wind"]) + np.column_stack(
        (random.uniform(*DISPERSION_DEFINITIONS["horizontal_wind_delta_mps"], (count, 2)), np.zeros(count))
    )
    gust_scale = random.uniform(*DISPERSION_DEFINITIONS["gust_scale"], count)
    sensor_scale = random.uniform(*DISPERSION_DEFINITIONS["sensor_error_scale"], count)
    engine_uncertainty = random.uniform(*DISPERSION_DEFINITIONS["engine_thrust_uncertainty"], count)
    fault_draw = random.random(count)
    faulted = fault_draw < fault_probability
    # Fault times align to simulator ticks for deterministic injection.
    minimum_tick = math.ceil(DISPERSION_DEFINITIONS["fault_time_s"][0] * 1.0e9 / int(base["step_ns"]))
    maximum_tick = math.floor(DISPERSION_DEFINITIONS["fault_time_s"][1] * 1.0e9 / int(base["step_ns"]))
    fault_tick = random.integers(minimum_tick, maximum_tick + 1, count)
    fault_scale = random.uniform(*DISPERSION_DEFINITIONS["fault_thrust_scale"], count)
    trial_seed = random.integers(0, 2**64, count, dtype=np.uint64)
    result = []
    sensor_fields = (
        "imu_noise_std",
        "imu_bias",
        "imu_bias_walk_std",
        "gnss_noise_std",
        "gnss_bias",
        "gnss_bias_walk_std",
        "barometer_noise_std",
        "barometer_bias",
        "barometer_bias_walk_std",
        "radar_altimeter_noise_std",
        "radar_altimeter_bias",
        "radar_altimeter_bias_walk_std",
    )
    for index in range(count):
        changes = {
            "name": f"monte_carlo_{index:05d}",
            "seed": str(int(trial_seed[index])),
            "initial_position": formatted(initial_position[index]),
            "initial_velocity": formatted(initial_velocity[index]),
            "dry_mass": formatted(float(base["dry_mass"]) * dry_mass_scale[index]),
            "propellant_mass": formatted(float(base["propellant_mass"]) * propellant_scale[index]),
            "steady_wind": formatted(wind[index]),
            "gust_amplitude": scaled(base["gust_amplitude"], gust_scale[index]),
            "engine_thrust_uncertainty": formatted(engine_uncertainty[index]),
            "engine_failure_index": "0" if faulted[index] else "-1",
            "engine_failure_time_ns": (
                str(int(fault_tick[index]) * int(base["step_ns"])) if faulted[index] else "0"
            ),
            "engine_failure_scale": formatted(fault_scale[index]) if faulted[index] else "1",
        }
        for field in sensor_fields:
            changes[field] = scaled(base[field], sensor_scale[index])
        result.append({
            "index": index,
            "trial_seed": int(trial_seed[index]),
            "changes": changes,
            "initial_position": initial_position[index].tolist(),
            "initial_velocity": initial_velocity[index].tolist(),
            "dry_mass_scale": float(dry_mass_scale[index]),
            "propellant_scale": float(propellant_scale[index]),
            "wind": wind[index].tolist(),
            "gust_scale": float(gust_scale[index]),
            "sensor_scale": float(sensor_scale[index]),
            "engine_uncertainty": float(engine_uncertainty[index]),
            "faulted": bool(faulted[index]),
            "fault_time_ns": int(changes["engine_failure_time_ns"]),
            "fault_scale": float(changes["engine_failure_scale"]),
        })
    return result


def scenario_text(base, order, changes):
    values = base | changes
    return "".join(f"{key}={values[key]}\n" for key in order)


def repeated_path(path, index):
    if index == 0:
        return path
    return path.with_name(f"{path.stem}.repeat{index + 1}{path.suffix}")


def direct_once(sim, fsw, scenario, summary, telemetry=None):
    values, _ = scenario_values(Path(scenario))
    # Cross-connected binary pipes keep process transport overhead low.
    command = [
        str(sim), "--scenario", str(scenario), "--summary", str(summary),
        "--interactive", "--quiet-completion", "--binary",
    ]
    if telemetry is None:
        command.append("--no-telemetry")
    else:
        command += ["--output", str(telemetry)]
    flight = None
    simulation = None
    with tempfile.TemporaryFile(mode="w+t") as flight_error, tempfile.TemporaryFile(mode="w+t") as simulation_error:
        try:
            flight = subprocess.Popen(
                [*flight_command(str(fsw), values), "--binary"],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=flight_error,
                text=True,
            )
            simulation = subprocess.Popen(
                command,
                stdin=flight.stdout,
                stdout=flight.stdin,
                stderr=simulation_error,
                text=True,
            )
            flight.stdin.close()
            flight.stdout.close()
            simulation_code = simulation.wait()
            flight_code = flight.wait()
        finally:
            if flight:
                if flight.stdin and not flight.stdin.closed:
                    flight.stdin.close()
                if flight.stdout and not flight.stdout.closed:
                    flight.stdout.close()
            for process in (simulation, flight):
                if process and process.poll() is None:
                    process.terminate()
            for process in (simulation, flight):
                if process:
                    process.wait()
        if simulation_code != 0 or flight_code != 0:
            simulation_error.seek(0)
            flight_error.seek(0)
            raise RuntimeError(simulation_error.read() + flight_error.read())


def specification_hash(specification):
    return digest(specification)


def checkpoint_record(input_hash, specification, result):
    payload = {
        "input_hash": input_hash,
        "specification_hash": specification_hash(specification),
        "result": result,
    }
    return {"type": "trial", **payload, "record_hash": digest(payload)}


def append_checkpoint(path, value, mode="a"):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open(mode, encoding="utf-8", newline="\n") as target:
        target.write(encoded(value).decode() + "\n")
        target.flush()
        # Durable records make campaigns resumable at trial boundaries.
        os.fsync(target.fileno())


def load_checkpoint(path, manifest, input_hash, specifications):
    if not path.exists():
        header = {
            "type": "campaign",
            "schema_version": CHECKPOINT_SCHEMA_VERSION,
            "input_hash": input_hash,
            "input_manifest": manifest,
        }
        append_checkpoint(path, header, "x")
        return {}
    data = path.read_bytes()
    if data and not data.endswith(b"\n"):
        boundary = data.rfind(b"\n") + 1
        try:
            json.loads(data[boundary:])
        except (json.JSONDecodeError, UnicodeDecodeError):
            data = data[:boundary]
            with path.open("r+b") as target:
                target.truncate(boundary)
                target.flush()
                os.fsync(target.fileno())
        else:
            with path.open("ab") as target:
                target.write(b"\n")
                target.flush()
                os.fsync(target.fileno())
    lines = data.splitlines()
    if not lines:
        raise RuntimeError("empty Monte Carlo checkpoint")
    try:
        header = json.loads(lines[0])
    except (json.JSONDecodeError, UnicodeDecodeError) as error:
        raise RuntimeError("invalid Monte Carlo checkpoint header") from error
    if header.get("type") != "campaign" or header.get("schema_version") != CHECKPOINT_SCHEMA_VERSION:
        raise RuntimeError("invalid Monte Carlo checkpoint header")
    if header.get("input_hash") != digest(header.get("input_manifest")):
        raise RuntimeError("corrupt Monte Carlo checkpoint manifest")
    if header["input_hash"] != input_hash or header["input_manifest"] != manifest:
        raise RuntimeError("Monte Carlo checkpoint input mismatch")
    expected = {value["index"]: value for value in specifications}
    results = {}
    for number, line in enumerate(lines[1:], 2):
        try:
            record = json.loads(line)
        except (json.JSONDecodeError, UnicodeDecodeError) as error:
            raise RuntimeError(f"invalid Monte Carlo checkpoint record {number}") from error
        payload = {
            "input_hash": record.get("input_hash"),
            "specification_hash": record.get("specification_hash"),
            "result": record.get("result"),
        }
        result = payload["result"]
        if record.get("type") != "trial" or record.get("record_hash") != digest(payload):
            raise RuntimeError(f"corrupt Monte Carlo checkpoint record {number}")
        if payload["input_hash"] != input_hash or not isinstance(result, dict):
            raise RuntimeError(f"Monte Carlo checkpoint input mismatch at record {number}")
        index = result.get("index")
        if index not in expected or index in results:
            raise RuntimeError(f"invalid Monte Carlo checkpoint index at record {number}")
        specification = expected[index]
        if payload["specification_hash"] != specification_hash(specification) \
                or result.get("trial_seed") != specification["trial_seed"]:
            raise RuntimeError(f"Monte Carlo checkpoint specification mismatch at record {number}")
        results[index] = result
    return results


def run_trial(payload):
    specification, base, order, options = payload
    index = specification["index"]
    prefix = Path(options["work_dir"]) / f"trial-{index:05d}"
    scenario = prefix.with_suffix(".scn")
    telemetry = prefix.with_suffix(".h5")
    summary = prefix.with_suffix(".json")
    scenario.write_text(scenario_text(base, order, specification["changes"]), encoding="utf-8")
    repeats = 2 if index < options["replay_count"] else 1
    try:
        for repeat in range(repeats):
            direct_once(
                options["sim"],
                options["fsw"],
                scenario,
                repeated_path(summary, repeat),
                repeated_path(telemetry, repeat) if options["keep_artifacts"] else None,
            )
    except RuntimeError as error:
        raise RuntimeError(f"trial {index} failed: {error}") from error
    summaries = [
        json.loads(repeated_path(summary, repeat).read_text(encoding="utf-8"))
        for repeat in range(repeats)
    ]
    hashes = [value["telemetry_hash"] for value in summaries]
    if len(set(hashes)) != 1:
        raise RuntimeError(f"trial {index} replay mismatch")
    value = summaries[0]
    guidance_violations = value.get("guidance_constraint_violation_count")
    result = {
        "index": index,
        "trial_seed": specification["trial_seed"],
        "telemetry_hash": value["telemetry_hash"],
        "replayed": repeats == 2,
        "touchdown": bool(value["touchdown"]),
        "position": value["position_m"],
        "velocity": value["velocity_mps"],
        "tilt": float(value["tilt_rad"]),
        "body_rate": float(value["body_rate_radps"]),
        "fuel": float(value["fuel_reserve"]),
        "position_rmse": float(value["position_rmse_m"]),
        "attitude_rmse": float(value["attitude_rmse_deg"]),
        "navigation_samples": int(value["navigation_sample_count"]),
        "reported_constraints": bool(value["constraints_satisfied"]),
        "reported_violations": value["violations"],
        "flight_fault_mask": int(value["flight_fault_mask"]),
        "guidance_fallbacks": int(value["guidance_fallback_count"]),
        "guidance_constraint_violation_count": (
            None if guidance_violations is None else int(guidance_violations)
        ),
        "minimum_guidance_constraint_margin": value.get(
            "minimum_guidance_constraint_margin"
        ),
    }
    result.update({
        name: specification[name]
        for name in (
            "initial_position",
            "initial_velocity",
            "dry_mass_scale",
            "propellant_scale",
            "wind",
            "gust_scale",
            "sensor_scale",
            "engine_uncertainty",
            "faulted",
            "fault_time_ns",
            "fault_scale",
        )
    })
    if not options["keep_artifacts"]:
        scenario.unlink()
        for repeat in range(repeats):
            repeated_telemetry = repeated_path(telemetry, repeat)
            if repeated_telemetry.exists():
                repeated_telemetry.unlink()
            repeated_path(summary, repeat).unlink()
    return result


def run_trials(specifications, base, order, options, checkpoint, input_hash, existing,
               workers, max_in_flight, runner=run_trial, executor_type=ProcessPoolExecutor):
    results = dict(existing)
    total = len(specifications)
    interval = max(1, total // 100)
    completed = len(results)

    def accept(specification, result):
        nonlocal completed
        if result.get("index") != specification["index"] \
                or result.get("trial_seed") != specification["trial_seed"]:
            raise RuntimeError("Monte Carlo trial result mismatch")
        append_checkpoint(checkpoint, checkpoint_record(input_hash, specification, result))
        results[result["index"]] = result
        completed += 1
        if completed == total or completed % interval == 0:
            print(f"Monte Carlo progress: {completed}/{total}", file=sys.stderr, flush=True)

    pending = (value for value in specifications if value["index"] not in results)
    if completed:
        print(f"Monte Carlo resume: {completed}/{total}", file=sys.stderr, flush=True)
    if completed == total:
        return [results[index] for index in range(total)]
    if workers == 1:
        for specification in pending:
            accept(specification, runner((specification, base, order, options)))
        return [results[index] for index in range(total)]
    limit = max_in_flight or workers * 2
    with executor_type(max_workers=min(workers, total - completed)) as executor:
        futures = {}
        exhausted = False
        while futures or not exhausted:
            while len(futures) < limit and not exhausted:
                try:
                    specification = next(pending)
                except StopIteration:
                    exhausted = True
                    break
                future = executor.submit(runner, (specification, base, order, options))
                futures[future] = specification
            if not futures:
                break
            done, _ = wait(futures, return_when=FIRST_COMPLETED)
            for future in done:
                specification = futures.pop(future)
                accept(specification, future.result())
    return [results[index] for index in range(total)]


def wilson(successes, count, confidence=0.95):
    z = NormalDist().inv_cdf(0.5 + confidence * 0.5)
    probability = successes / count
    denominator = 1.0 + z * z / count
    center = (probability + z * z / (2.0 * count)) / denominator
    radius = (
        z
        * math.sqrt(
            probability * (1.0 - probability) / count
            + z * z / (4.0 * count * count)
        )
        / denominator
    )
    return [center - radius, center + radius]


def bootstrap_medians(values, iterations, seed, confidence):
    values = np.asarray(values)
    if values.ndim == 1:
        values = values[:, np.newaxis]
    random = np.random.Generator(np.random.PCG64(seed))
    medians = np.empty((iterations, values.shape[1]))
    count = values.shape[0]
    batch = max(1, min(64, 2_000_000 // count))
    for start in range(0, iterations, batch):
        size = min(batch, iterations - start)
        indices = random.integers(0, count, (size, count))
        medians[start:start + size] = np.median(values[indices], axis=1)
    tail = (1.0 - confidence) * 0.5
    return np.quantile(medians, [tail, 1.0 - tail], axis=0).T.tolist()


def bootstrap_rmse(position, attitude, samples, iterations, seed, confidence):
    values = np.column_stack((position, attitude)) ** 2
    samples = np.asarray(samples)
    random = np.random.Generator(np.random.PCG64(seed))
    estimates = np.empty((iterations, 2))
    count = len(samples)
    batch = max(1, min(64, 2_000_000 // count))
    for start in range(0, iterations, batch):
        size = min(batch, iterations - start)
        indices = random.integers(0, count, (size, count))
        weights = samples[indices]
        estimates[start:start + size] = np.sqrt(
            np.sum(values[indices] * weights[:, :, np.newaxis], axis=1)
            / np.sum(weights, axis=1)[:, np.newaxis]
        )
    tail = (1.0 - confidence) * 0.5
    return np.quantile(estimates, [tail, 1.0 - tail], axis=0).T.tolist()


def result_hash(results):
    digest = hashlib.sha256()
    for value in sorted(results, key=lambda item: item["index"]):
        fields = {
            key: value[key]
            for key in (
                "index",
                "trial_seed",
                "telemetry_hash",
                "touchdown",
                "position",
                "velocity",
                "tilt",
                "body_rate",
                "fuel",
                "position_rmse",
                "attitude_rmse",
                "reported_violations",
                "guidance_constraint_violation_count",
                "minimum_guidance_constraint_margin",
            )
        }
        digest.update(json.dumps(fields, sort_keys=True, separators=(",", ":")).encode())
    return digest.hexdigest()


def evidence_hash(results):
    return digest(sorted(results, key=lambda item: item["index"]))


def report_hash(report):
    return digest({
        key: value for key, value in report.items()
        if key not in {"evidence_sha256", "wall_time_seconds"}
    })


def input_manifest(args, base):
    manifest = {
        "scenario": {
            "schema_version": int(base["schema_version"]),
            "name": base["name"],
            "seed": int(base["seed"]),
            "sha256": file_hash(args.scenario),
        },
        "executables": {
            "sim_sha256": file_hash(args.sim),
            "fsw_sha256": file_hash(args.fsw),
        },
        "harness_sha256": file_hash(Path(__file__).resolve()),
        "lab_harness_sha256": file_hash(Path(__file__).with_name("run_lab.py")),
        "runtime": {
            "python": platform.python_version(),
            "numpy": np.__version__,
            "transport": "direct_binary_pipes",
        },
        "campaign": {
            "seed": args.seed,
            "trajectory_count": args.runs,
            "fault_probability": args.fault_probability,
            "replay_count": args.replay_count,
            "effective_replay_count": min(args.replay_count, args.runs),
            "bootstrap_samples": args.bootstrap,
            "confidence_level": args.confidence,
        },
        "dispersions": DISPERSION_DEFINITIONS,
    }
    return manifest, digest(manifest)


def aggregate(results, args, base, manifest=None, configuration_hash=None):
    results = sorted(results, key=lambda value: value["index"])
    count = len(results)
    if count == 0 or [value["index"] for value in results] != list(range(count)):
        raise RuntimeError("Monte Carlo results are incomplete")
    confidence = args.confidence
    position = np.array([value["position"] for value in results])
    velocity = np.array([value["velocity"] for value in results])
    tilt = np.array([value["tilt"] for value in results])
    body_rate = np.array([value["body_rate"] for value in results])
    fuel = np.array([value["fuel"] for value in results])
    touchdown = np.array([value["touchdown"] for value in results])
    horizontal_error = np.linalg.norm(position[:, :2], axis=1)
    horizontal_speed = np.linalg.norm(velocity[:, :2], axis=1)
    vertical_speed = np.abs(velocity[:, 2])
    speed = np.linalg.norm(velocity, axis=1)
    guidance_counts = [value.get("guidance_constraint_violation_count") for value in results]
    guidance_evidence_complete = all(value is not None for value in guidance_counts)
    guidance_events = np.array([value or 0 for value in guidance_counts])
    guidance_margins = [value.get("minimum_guidance_constraint_margin") for value in results]
    guidance_margin_complete = all(value is not None for value in guidance_margins)
    minimum_guidance_margin = (
        np.min(np.array(guidance_margins), axis=0).tolist()
        if guidance_margin_complete else None
    )
    reported_constraints = np.array([value["reported_constraints"] for value in results])
    reported_violation_sets = [set(value["reported_violations"]) for value in results]
    if any(bool(constraints) == bool(violations)
           or (not bool(value["touchdown"])) != ("no_touchdown" in violations)
           for value, constraints, violations in zip(results, reported_constraints, reported_violation_sets)):
        raise RuntimeError("Monte Carlo terminal summary mismatch")
    violation_names = set(TERMINAL_VIOLATIONS).union(*reported_violation_sets)
    violations = {
        name: np.array([name in reported for reported in reported_violation_sets])
        for name in sorted(violation_names)
    }
    violations["guidance_constraint"] = guidance_events > 0
    precision = touchdown & (horizontal_error <= 2.0)
    landing_success = touchdown & reported_constraints
    precision_count = int(np.count_nonzero(precision))
    success_count = int(np.count_nonzero(landing_success))
    touchdown_count = int(np.count_nonzero(touchdown))
    median_fuel = float(np.median(fuel))
    navigation_samples = np.array([value["navigation_samples"] for value in results])
    if np.any(navigation_samples <= 0):
        raise RuntimeError("Monte Carlo navigation sample count is invalid")
    position_rmse_values = np.array([value["position_rmse"] for value in results])
    attitude_rmse_values = np.array([value["attitude_rmse"] for value in results])
    sample_count = int(np.sum(navigation_samples))
    position_rmse = math.sqrt(float(np.sum(position_rmse_values**2 * navigation_samples)) / sample_count)
    attitude_rmse = math.sqrt(float(np.sum(attitude_rmse_values**2 * navigation_samples)) / sample_count)
    # Separate seed domains keep both bootstrap products reproducible.
    rmse_intervals = bootstrap_rmse(
        position_rmse_values, attitude_rmse_values, navigation_samples,
        args.bootstrap, args.seed ^ 0x51A7E, confidence
    )
    terminal_values = np.column_stack((
        position, horizontal_error, velocity, speed, np.degrees(tilt), fuel,
        np.degrees(body_rate)
    ))
    terminal_intervals = bootstrap_medians(
        terminal_values, args.bootstrap, args.seed ^ 0xA5A5A5A5, confidence
    )
    replayed = [value for value in results if value["replayed"]]
    replay_complete = len(replayed) == min(args.replay_count, count)
    if manifest is None or configuration_hash is None:
        manifest, configuration_hash = input_manifest(args, base)
    actual_workers = min(args.workers, count)
    control_rate_hz = round(1.0e9 / int(base["step_ns"]))
    guidance_rate_hz = round(1.0e9 / int(base["guidance_period_ns"]))
    interval_name = f"wilson_{confidence:g}"
    violation_reports = {}
    for name, values in violations.items():
        violation_count = int(np.count_nonzero(values))
        interval = wilson(violation_count, count, confidence)
        violation_reports[name] = {
            "count": violation_count,
            "event_count": int(np.sum(guidance_events)) if name == "guidance_constraint" else violation_count,
            "rate": float(np.mean(values)),
            "confidence_interval": interval,
        }
    metrics = {
        "schema_version": 3,
        "experiment": "full_sil_monte_carlo",
        "evidence_class": "process_separated_sil",
        "evidence_hash_scope": "canonical_json_without_evidence_sha256_or_wall_time_seconds",
        "input_hash": configuration_hash,
        "input_manifest": manifest,
        "checkpoint": {
            "schema_version": CHECKPOINT_SCHEMA_VERSION,
            "evidence_hash": evidence_hash(results),
        },
        "scenario": {
            "path": args.scenario.name,
            "schema_version": int(base["schema_version"]),
            "name": base["name"],
            "seed": int(base["seed"]),
        },
        "seed": args.seed,
        "trajectory_count": count,
        "workers": actual_workers,
        "control_rate_hz": control_rate_hz,
        "guidance_rate_hz": guidance_rate_hz,
        "confidence_level": confidence,
        "confidence_interval": interval_name,
        "result_hash": result_hash(results),
        "determinism": {
            "replayed_trajectories": len(replayed),
            "matching_replay_hashes": replay_complete,
        },
        "dispersions": {
            "definitions": DISPERSION_DEFINITIONS,
            "fault_probability": args.fault_probability,
            "faulted_trajectories": sum(value["faulted"] for value in results),
        },
        "estimator": {
            "position_rmse_m": position_rmse,
            "position_rmse_confidence_interval_m": rmse_intervals[0],
            "attitude_rmse_deg": attitude_rmse,
            "attitude_rmse_confidence_interval_deg": rmse_intervals[1],
            "confidence_interval_method": "bootstrap",
        },
        "landing": {
            "touchdown_count": touchdown_count,
            "touchdown_rate": touchdown_count / count,
            "touchdown_confidence_interval": wilson(touchdown_count, count, confidence),
            "precision_landing_definition": "touchdown_and_horizontal_error_at_most_2m",
            "precision_landing_count": precision_count,
            "precision_landing_rate": precision_count / count,
            "precision_landing_confidence_interval": wilson(precision_count, count, confidence),
            "landing_success_definition": "touchdown_and_simulator_terminal_constraints_satisfied",
            "landing_success_count": success_count,
            "landing_success_rate": success_count / count,
            "landing_success_confidence_interval": wilson(success_count, count, confidence),
            "reported_terminal_violation_count": sum(bool(value) for value in reported_violation_sets),
            "guidance_constraint_evidence_complete": guidance_evidence_complete,
            "minimum_guidance_constraint_margin": minimum_guidance_margin,
        },
        "terminal": {
            "position_median_m": np.median(position, axis=0).tolist(),
            "position_median_confidence_interval_m": terminal_intervals[0:3],
            "horizontal_error_median_m": float(np.median(horizontal_error)),
            "horizontal_error_median_confidence_interval_m": terminal_intervals[3],
            "horizontal_error_p95_m": float(np.quantile(horizontal_error, 0.95)),
            "velocity_median_mps": np.median(velocity, axis=0).tolist(),
            "velocity_median_confidence_interval_mps": terminal_intervals[4:7],
            "speed_median_mps": float(np.median(speed)),
            "speed_median_confidence_interval_mps": terminal_intervals[7],
            "tilt_median_deg": float(np.degrees(np.median(tilt))),
            "tilt_median_confidence_interval_deg": terminal_intervals[8],
            "fuel_reserve_median": median_fuel,
            "fuel_reserve_confidence_interval": terminal_intervals[9],
            "fuel_reserve_bootstrap_samples": args.bootstrap,
            "body_rate_median_degps": float(np.degrees(np.median(body_rate))),
            "body_rate_median_confidence_interval_degps": terminal_intervals[10],
            "confidence_interval_method": "bootstrap",
        },
        "violations": violation_reports,
    }
    metrics["evidence_sha256"] = report_hash(metrics)
    return metrics


def save_trajectories(path, results):
    arrays = {
        "index": np.array([value["index"] for value in results]),
        "trial_seed": np.array(
            [value["trial_seed"] for value in results], dtype=np.uint64
        ),
        "telemetry_hash": np.array([
            value["telemetry_hash"] for value in results
        ]),
        "touchdown": np.array([value["touchdown"] for value in results]),
        "initial_position": np.array([value["initial_position"] for value in results]),
        "initial_velocity": np.array([value["initial_velocity"] for value in results]),
        "position": np.array([value["position"] for value in results]),
        "velocity": np.array([value["velocity"] for value in results]),
        "tilt": np.array([value["tilt"] for value in results]),
        "body_rate": np.array([value["body_rate"] for value in results]),
        "fuel": np.array([value["fuel"] for value in results]),
        "position_rmse": np.array([
            value["position_rmse"] for value in results
        ]),
        "attitude_rmse": np.array([
            value["attitude_rmse"] for value in results
        ]),
        "faulted": np.array([value["faulted"] for value in results]),
        "dry_mass_scale": np.array([value["dry_mass_scale"] for value in results]),
        "propellant_scale": np.array([value["propellant_scale"] for value in results]),
        "wind": np.array([value["wind"] for value in results]),
        "gust_scale": np.array([value["gust_scale"] for value in results]),
        "sensor_scale": np.array([value["sensor_scale"] for value in results]),
        "engine_uncertainty": np.array([value["engine_uncertainty"] for value in results]),
        "fault_time_ns": np.array([
            value["fault_time_ns"] for value in results
        ]),
        "fault_scale": np.array([value["fault_scale"] for value in results]),
    }
    if all(value.get("guidance_constraint_violation_count") is not None for value in results):
        arrays["guidance_constraint_violation_count"] = np.array([
            value["guidance_constraint_violation_count"] for value in results
        ])
    if all(value.get("minimum_guidance_constraint_margin") is not None for value in results):
        arrays["minimum_guidance_constraint_margin"] = np.array([
            value["minimum_guidance_constraint_margin"] for value in results
        ])
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, **arrays)


def main():
    args = arguments()
    if (
        args.runs <= 0
        or args.workers <= 0
        or args.bootstrap <= 0
        or args.replay_count < 0
        or args.max_in_flight is not None and args.max_in_flight <= 0
        or not 0.0 < args.confidence < 1.0
    ):
        raise ValueError(
            "runs, workers, and bootstrap must be positive, replay count nonnegative, and confidence between zero and one"
        )
    if not 0.0 <= args.fault_probability <= 1.0:
        raise ValueError("fault probability must be between zero and one")
    args.sim = args.sim.resolve()
    args.fsw = args.fsw.resolve()
    args.scenario = args.scenario.resolve()
    args.output = args.output.resolve()
    base, order = scenario_values(args.scenario)
    manifest, configuration_hash = input_manifest(args, base)
    specifications = dispersions(
        base, args.runs, args.seed, args.fault_probability
    )
    work_dir = (
        args.work_dir
        or args.output.with_name(f"{args.output.stem}-runs")
    ).resolve()
    work_dir.mkdir(parents=True, exist_ok=True)
    checkpoint = (args.checkpoint or work_dir / "campaign.jsonl").resolve()
    existing = load_checkpoint(
        checkpoint, manifest, configuration_hash, specifications
    )
    options = {
        "sim": str(args.sim),
        "fsw": str(args.fsw),
        "work_dir": str(work_dir),
        "replay_count": min(args.replay_count, args.runs),
        "keep_artifacts": args.keep_artifacts,
    }
    results = run_trials(
        specifications, base, order, options, checkpoint, configuration_hash,
        existing, args.workers, args.max_in_flight
    )
    final_manifest, final_hash = input_manifest(args, base)
    if final_manifest != manifest or final_hash != configuration_hash:
        raise RuntimeError("Monte Carlo inputs changed during execution")
    metrics = aggregate(results, args, base, manifest, configuration_hash)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(metrics, indent=2) + "\n", encoding="utf-8"
    )
    if args.trajectories:
        save_trajectories(args.trajectories.resolve(), results)
    print(json.dumps(metrics, separators=(",", ":")))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
