import argparse
import hashlib
import json
import math
import os
import pathlib
import platform
import shutil
import subprocess
import sys
import time

from evidence import file_hash, json_hash
from run_lab import scenario_values, timing_summary


ROOT = pathlib.Path(__file__).resolve().parents[1]
SAMPLE_CAPACITY = 8192
TIMING_SERIES = (
    ("fsw_compute_ns", "flight_loop_compute", "fsw_batch_decode_to_serialization"),
    ("control_path_ns", "external_control_path", "sensor_batch_write_start_to_command_read"),
    ("scheduled_release_ns", "scheduled_release", "scheduled_control_release_to_command_read"),
    ("release_lateness_ns", "release_lateness", "planned_release_to_actual_release"),
)


def options():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim", type=pathlib.Path, required=True)
    parser.add_argument("--fsw", type=pathlib.Path, required=True)
    parser.add_argument("--scenario", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--artifact-dir", type=pathlib.Path)
    parser.add_argument("--instances", type=int, default=4)
    parser.add_argument("--soak-seconds", type=float, required=True)
    parser.add_argument("--deadline-ns", type=int, default=5_000_000)
    parser.add_argument("--retained-missions", type=int, default=1)
    parser.add_argument("--guidance-time-limit", type=float, default=0.0)
    parser.add_argument("--guidance-max-iterations", type=int, default=200)
    parser.add_argument("--unpaced", action="store_true")
    return parser.parse_args()


def affinity_masks(instance):
    # Each instance receives dedicated pacer, simulator, flight, and guidance cores.
    half = (os.cpu_count() or 0) // 2
    base = instance * 4
    efficiency = half + instance * 2
    return 1 << base, 1 << (efficiency + 1), main_affinity_mask(instance) | guidance_affinity_mask(instance)


def main_affinity_mask(instance):
    base = instance * 4
    return 1 << (base + 2)


def guidance_affinity_mask(instance):
    return 1 << ((os.cpu_count() or 0) // 2 + instance * 2)


def scheduling(instance, isolated):
    if not isolated:
        return {
            "priority_class": "normal",
            "fsw_priority_class": "normal",
            "fsw_thread_scheduler": "normal",
            "pacer_affinity_mask": 0,
            "sim_affinity_mask": 0,
            "fsw_affinity_mask": 0,
            "fsw_main_affinity_mask": 0,
            "fsw_guidance_affinity_mask": 0,
        }
    pacer, sim, fsw = affinity_masks(instance)
    return {
        "priority_class": "high",
        "fsw_priority_class": "high",
        "fsw_thread_scheduler": "mmcss_pro_audio_critical",
        "pacer_affinity_mask": pacer,
        "sim_affinity_mask": sim,
        "fsw_affinity_mask": fsw,
        "fsw_main_affinity_mask": main_affinity_mask(instance),
        "fsw_guidance_affinity_mask": guidance_affinity_mask(instance),
    }


def valid_scheduling(value):
    main = value["fsw_main_affinity_mask"]
    guidance = value["fsw_guidance_affinity_mask"]
    process = value["fsw_affinity_mask"]
    return main != 0 and guidance != 0 and not main & guidance \
        and not main & ~process and not guidance & ~process


def measurement(values, deadline_ns, name):
    result = timing_summary(values, deadline_ns)
    result.update(measurement=name, percentile_method="exact", percentile_sample_count=len(values))
    return result


def evidence_hash(value):
    return json_hash({key: item for key, item in value.items()
                      if key not in {"evidence_sha256", "wall_time_seconds"}})


def machine_provenance():
    return {
        "hostname": platform.node(),
        "system": platform.system(),
        "release": platform.release(),
        "version": platform.version(),
        "machine": platform.machine(),
        "processor": platform.processor(),
        "logical_processors": os.cpu_count(),
        "python": platform.python_version(),
    }


def stable_seed(*parts):
    # Stable seeds make reservoir samples independent of process timing.
    value = int.from_bytes(hashlib.sha256("|".join(map(str, parts)).encode()).digest()[:8], "little")
    return value or 1


class TimingAccumulator:
    def __init__(self, deadline_ns, name, seed, capacity=SAMPLE_CAPACITY):
        self.deadline_ns = deadline_ns
        self.name = name
        self.state = seed
        self.capacity = capacity
        self.count = 0
        self.deadline_misses = 0
        self.minimum = None
        self.maximum = 0
        self.total = 0
        self.sample = []

    def random(self):
        value = self.state
        value ^= value << 13 & 0xffffffffffffffff
        value ^= value >> 7
        value ^= value << 17 & 0xffffffffffffffff
        self.state = value & 0xffffffffffffffff
        return self.state

    def extend(self, values):
        for value in values:
            value = int(value)
            self.count += 1
            self.deadline_misses += value > self.deadline_ns
            self.minimum = value if self.minimum is None else min(self.minimum, value)
            self.maximum = max(self.maximum, value)
            self.total += value
            if len(self.sample) < self.capacity:
                self.sample.append(value)
            else:
                # Reservoir sampling bounds memory with equal inclusion probability.
                index = self.random() % self.count
                if index < self.capacity:
                    self.sample[index] = value

    def summary(self):
        ordered = sorted(self.sample)

        def percentile(fraction):
            position = (len(ordered) - 1) * fraction
            lower = int(position)
            upper = min(lower + 1, len(ordered) - 1)
            return round(ordered[lower] + (ordered[upper] - ordered[lower]) * (position - lower))

        return {
            "measurement": self.name,
            "control_tick_count": self.count,
            "deadline_ns": self.deadline_ns,
            "deadline_misses": self.deadline_misses,
            "minimum_latency_ns": self.minimum,
            "maximum_latency_ns": self.maximum,
            "mean_latency_ns": round(self.total / self.count),
            "p50_latency_ns": percentile(0.50),
            "p95_latency_ns": percentile(0.95),
            "p99_latency_ns": percentile(0.99),
            "percentile_method": "exact" if self.count <= self.capacity else "deterministic_reservoir",
            "percentile_sample_count": len(self.sample),
            "percentile_sample_capacity": self.capacity,
        }


def command(args, round_dir, instance):
    stem = round_dir / f"instance-{instance + 1}"
    result = [
        sys.executable, str(pathlib.Path(__file__).with_name("run_lab.py")),
        "--sim", str(args.sim), "--fsw", str(args.fsw), "--scenario", str(args.scenario),
        "--output", str(stem.with_suffix(".h5")),
        "--summary", str(stem.with_suffix(".json")),
        "--timing-output", str(stem.with_suffix(".timing.json")),
        "--deadline-ns", str(args.deadline_ns),
        "--guidance-time-limit", str(args.guidance_time_limit),
        "--guidance-max-iterations", str(args.guidance_max_iterations),
        "--async-guidance",
    ]
    if not args.unpaced:
        result.append("--paced")
    if sys.platform == "win32" and not args.unpaced:
        pacer, sim, fsw = affinity_masks(instance)
        result += ["--high-priority", "--pacer-affinity-mask", hex(pacer),
                   "--sim-affinity-mask", hex(sim), "--fsw-affinity-mask", hex(fsw),
                   "--fsw-main-affinity-mask", hex(main_affinity_mask(instance)),
                   "--fsw-guidance-affinity-mask", hex(guidance_affinity_mask(instance))]
    return result


def artifact(path, root):
    return {"path": path.relative_to(root).as_posix(), "sha256": file_hash(path)}


def retain_telemetry(results, artifact_dir, round_number, retained_missions):
    round_dir = (artifact_dir / f"round-{round_number:04d}").resolve()
    for result in results:
        value = result["artifacts"].pop("telemetry")
        path = verified_artifact(artifact_dir, value)
        if path.parent != round_dir:
            raise RuntimeError("real-time round artifact path mismatch")
        retained = round_number <= retained_missions
        if not retained:
            path.unlink()
        result["telemetry_artifact"] = {**value, "retained": retained}


def run_round(args, artifact_dir, round_number):
    round_dir = artifact_dir / f"round-{round_number:04d}"
    round_dir.mkdir(parents=True)
    processes = [subprocess.Popen(command(args, round_dir, instance), stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE, text=True)
                 for instance in range(args.instances)]
    results = []
    for instance, process in enumerate(processes):
        stdout, stderr = process.communicate()
        stem = round_dir / f"instance-{instance + 1}"
        stdout_path = stem.with_suffix(".stdout.txt")
        stderr_path = stem.with_suffix(".stderr.txt")
        stdout_path.write_text(stdout, encoding="utf-8")
        stderr_path.write_text(stderr, encoding="utf-8")
        if process.returncode != 0:
            raise RuntimeError(f"instance {instance + 1} failed: {stderr.strip()}")
        telemetry_path = stem.with_suffix(".h5")
        timing_path = stem.with_suffix(".timing.json")
        summary_path = stem.with_suffix(".json")
        result = json.loads(timing_path.read_text(encoding="utf-8"))
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        result.update(touchdown=summary["touchdown"], constraints_satisfied=summary["constraints_satisfied"])
        result["artifacts"] = {
            "telemetry": artifact(telemetry_path, artifact_dir),
            "summary": artifact(summary_path, artifact_dir),
            "timing": artifact(timing_path, artifact_dir),
            "stdout": artifact(stdout_path, artifact_dir),
            "stderr": artifact(stderr_path, artifact_dir),
        }
        results.append(result)
    return results


def input_manifest(args, values, machine):
    manifest = {
        "schema_version": 1,
        "scenario": {
            "file": args.scenario.name,
            "schema_version": int(values["schema_version"]),
            "name": values["name"],
            "seed": int(values["seed"]),
            "sha256": file_hash(args.scenario),
        },
        "executables": {"sim_sha256": file_hash(args.sim), "fsw_sha256": file_hash(args.fsw)},
        "harnesses": {
            "realtime_sha256": file_hash(pathlib.Path(__file__)),
            "lab_sha256": file_hash(pathlib.Path(__file__).with_name("run_lab.py")),
        },
        "machine": machine,
        "configuration": {
            "instances": args.instances,
            "step_ns": int(values["step_ns"]),
            "deadline_ns": args.deadline_ns,
            "paced": not args.unpaced,
            "requested_accumulated_seconds": args.soak_seconds,
            "retained_missions": args.retained_missions,
            "guidance_time_limit_s": args.guidance_time_limit,
            "guidance_max_iterations": args.guidance_max_iterations,
            "scheduling": [scheduling(index, sys.platform == "win32" and not args.unpaced)
                           for index in range(args.instances)],
        },
    }
    return manifest, json_hash(manifest)


def sealed(value):
    result = dict(value)
    result["evidence_sha256"] = evidence_hash(result)
    return result


def write_json(path, value):
    if path.exists():
        raise RuntimeError(f"evidence already exists: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def write_report(path, value):
    if not path.exists():
        write_json(path, value)
        return value
    stored = json.loads(path.read_text(encoding="utf-8"))
    if stored.get("evidence_sha256") != evidence_hash(stored) \
            or stored["evidence_sha256"] != value["evidence_sha256"]:
        raise RuntimeError("existing real-time evidence report mismatch")
    return stored


def accumulators(instances, deadline_ns, deadline_measurement, capacity):
    records = []
    for index in range(instances):
        records.append({
            "timings": {
                output: TimingAccumulator(deadline_ns,
                                          deadline_measurement if output == "flight_loop_compute" else name,
                                          stable_seed("instance", index, output), capacity)
                for _, output, name in TIMING_SERIES
            },
            "telemetry_hashes": set(),
            "telemetry_artifact_count": 0,
            "retained_telemetry_artifacts": [],
            "guidance_jobs": 0,
            "guidance_deadline_overruns": 0,
            "guidance_drops": 0,
            "touchdown": True,
            "constraints_satisfied": True,
        })
    aggregate = {
        output: TimingAccumulator(deadline_ns,
                                  deadline_measurement if output == "flight_loop_compute" else name,
                                  stable_seed("aggregate", output), capacity)
        for _, output, name in TIMING_SERIES
    }
    return records, aggregate


def campaign(artifact_dir, input_hash):
    path = artifact_dir / "campaign.json"
    expected = sealed({"schema_version": 1, "input_hash": input_hash})
    if path.exists():
        value = json.loads(path.read_text(encoding="utf-8"))
        if value != expected:
            raise RuntimeError("stale or corrupt real-time campaign header")
    else:
        if any(artifact_dir.iterdir()):
            raise RuntimeError("real-time artifact directory has no campaign header")
        write_json(path, expected)
    return path


def verified_artifact(root, value):
    root = root.resolve()
    path = (root / value["path"]).resolve()
    if root not in path.parents or not path.is_file() or file_hash(path) != value["sha256"]:
        raise RuntimeError("real-time round artifact hash mismatch")
    return path


def load_round(path, artifact_dir, number, instances):
    evidence_path = path / "evidence.json"
    if not evidence_path.is_file():
        raise RuntimeError("real-time round evidence missing")
    stored = json.loads(evidence_path.read_text(encoding="utf-8"))
    if stored.get("schema_version") != 2 or stored.get("round") != number \
            or len(stored.get("instances", [])) != instances \
            or stored.get("evidence_sha256") != evidence_hash(stored):
        raise RuntimeError("real-time round evidence hash mismatch")
    results = []
    expected = {evidence_path.resolve()}
    for index, item in enumerate(stored["instances"]):
        if item.get("instance") != index + 1:
            raise RuntimeError("real-time round instance mismatch")
        if set(item["artifacts"]) != {"summary", "timing", "stdout", "stderr"}:
            raise RuntimeError("real-time round artifact manifest mismatch")
        artifacts = {}
        for name, value in item["artifacts"].items():
            artifact_path = verified_artifact(artifact_dir, value)
            if artifact_path.parent != path.resolve():
                raise RuntimeError("real-time round artifact path mismatch")
            expected.add(artifact_path)
            artifacts[name] = artifact_path
        telemetry = item.get("telemetry_artifact", {})
        if set(telemetry) != {"path", "sha256", "retained"}:
            raise RuntimeError("real-time telemetry artifact manifest mismatch")
        telemetry_path = (artifact_dir.resolve() / telemetry["path"]).resolve()
        if artifact_dir.resolve() not in telemetry_path.parents or telemetry_path.parent != path.resolve():
            raise RuntimeError("real-time round artifact path mismatch")
        if telemetry["retained"]:
            verified_artifact(artifact_dir, telemetry)
            expected.add(telemetry_path)
        elif telemetry_path.exists():
            raise RuntimeError("real-time round has unverified telemetry")
        result = json.loads(artifacts["timing"].read_text(encoding="utf-8"))
        summary = json.loads(artifacts["summary"].read_text(encoding="utf-8"))
        result.update(touchdown=summary["touchdown"], constraints_satisfied=summary["constraints_satisfied"],
                      artifacts=item["artifacts"], telemetry_artifact=telemetry)
        results.append(result)
    existing = {item.resolve() for item in path.rglob("*") if item.is_file()}
    if existing != expected:
        raise RuntimeError("real-time round has unverified artifacts")
    return stored, results


def apply_round(records, aggregate, results, number, step_ns, deadline_ns, deadline_measurement, isolated):
    if len(results) != len(records):
        raise RuntimeError("real-time round instance count mismatch")
    instances = []
    for index, (record, result) in enumerate(zip(records, results)):
        if result["step_ns"] != step_ns:
            raise RuntimeError("timing step mismatch")
        expected_scheduling = scheduling(index, isolated)
        if any(result.get(key) != value for key, value in expected_scheduling.items()):
            raise RuntimeError("timing scheduling mismatch")
        measurements = {}
        for source_key, output, name in TIMING_SERIES:
            label = deadline_measurement if output == "flight_loop_compute" else name
            samples = result[source_key]
            record["timings"][output].extend(samples)
            aggregate[output].extend(samples)
            measurements[output] = measurement(samples, deadline_ns, label)
        record["telemetry_hashes"].add(result["telemetry_hash"])
        record["telemetry_artifact_count"] += 1
        if result["telemetry_artifact"]["retained"]:
            record["retained_telemetry_artifacts"].append(result["telemetry_artifact"])
        record["guidance_jobs"] += result["guidance_jobs"]
        record["guidance_deadline_overruns"] += result["guidance_deadline_overruns"]
        record["guidance_drops"] += result["guidance_drops"]
        record["touchdown"] = record["touchdown"] and result["touchdown"]
        record["constraints_satisfied"] = record["constraints_satisfied"] and result["constraints_satisfied"]
        instances.append({
            "instance": index + 1,
            "simulated_seconds": len(result["control_path_ns"]) * step_ns * 1e-9,
            "telemetry_hash": result["telemetry_hash"],
            "guidance_jobs": result["guidance_jobs"],
            "guidance_deadline_overruns": result["guidance_deadline_overruns"],
            "guidance_drops": result["guidance_drops"],
            "touchdown": result["touchdown"],
            "constraints_satisfied": result["constraints_satisfied"],
            **expected_scheduling,
            "measurements": measurements,
            "artifacts": result["artifacts"],
            "telemetry_artifact": result["telemetry_artifact"],
        })
    return sealed({"schema_version": 2, "round": number, "instances": instances})


def round_reference(value, artifact_dir):
    path = artifact_dir / f"round-{value['round']:04d}" / "evidence.json"
    return {
        "round": value["round"],
        "evidence": path.relative_to(artifact_dir).as_posix(),
        "evidence_sha256": value["evidence_sha256"],
        "minimum_control_tick_count": min(
            item["measurements"]["external_control_path"]["control_tick_count"]
            for item in value["instances"]),
    }


def retained_rounds(artifact_dir):
    paths = sorted(path for path in artifact_dir.iterdir() if path.name != "campaign.json")
    for number, path in enumerate(paths, 1):
        if path.is_symlink() or not path.is_dir() or path.name != f"round-{number:04d}":
            raise RuntimeError("stale real-time artifact directory")
        if not (path / "evidence.json").is_file():
            # Recovery discards a trailing partial round after interruption.
            if number != len(paths) or path.resolve().parent != artifact_dir.resolve():
                raise RuntimeError("incomplete real-time round is not recoverable")
            shutil.rmtree(path)
            return paths[:-1]
    return paths


def evaluate(args, round_runner=run_round, sample_capacity=SAMPLE_CAPACITY):
    if args.instances < 1 or not math.isfinite(args.soak_seconds) or args.soak_seconds <= 0.0 \
            or args.deadline_ns < 1 or args.retained_missions < 1 \
            or not math.isfinite(args.guidance_time_limit) or args.guidance_time_limit < 0.0 \
            or args.guidance_max_iterations < 1:
        raise ValueError("invalid real-time options")
    if sys.platform == "win32" and not args.unpaced and args.instances * 8 > (os.cpu_count() or 0):
        raise ValueError("processor topology cannot isolate instances")
    if sys.platform == "win32" and not args.unpaced \
            and not all(valid_scheduling(scheduling(index, True)) for index in range(args.instances)):
        raise ValueError("invalid processor topology")
    values = scenario_values(args.scenario)
    step_ns = int(values["step_ns"])
    deadline_ns = args.deadline_ns
    deadline_measurement = TIMING_SERIES[0][2]
    machine = machine_provenance()
    manifest, manifest_hash = input_manifest(args, values, machine)
    target_ticks = math.ceil(args.soak_seconds * 1e9 / step_ns)
    isolated = sys.platform == "win32" and not args.unpaced
    artifact_dir = args.artifact_dir or args.output.parent / f"{args.output.stem}-artifacts"
    artifact_dir.mkdir(parents=True, exist_ok=True)
    header_path = campaign(artifact_dir, manifest_hash)
    records, aggregate = accumulators(args.instances, deadline_ns, deadline_measurement, sample_capacity)
    rounds = []
    for number, path in enumerate(retained_rounds(artifact_dir), 1):
        stored, results = load_round(path, artifact_dir, number, args.instances)
        replayed = apply_round(
            records, aggregate, results, number, step_ns, deadline_ns, deadline_measurement, isolated
        )
        if replayed != stored:
            raise RuntimeError("real-time round evidence does not match retained artifacts")
        rounds.append(round_reference(stored, artifact_dir))
    round_number = len(rounds)
    started = time.perf_counter_ns()
    while min(record["timings"]["external_control_path"].count for record in records) < target_ticks:
        round_number += 1
        results = round_runner(args, artifact_dir, round_number)
        retain_telemetry(results, artifact_dir, round_number, args.retained_missions)
        round_evidence = apply_round(
            records, aggregate, results, round_number, step_ns, deadline_ns, deadline_measurement, isolated
        )
        round_path = artifact_dir / f"round-{round_number:04d}" / "evidence.json"
        write_json(round_path, round_evidence)
        rounds.append(round_reference(round_evidence, artifact_dir))
        total = min(record["timings"]["external_control_path"].count for record in records)
        print(f"round {round_number}: {total} ticks per instance")
    wall_time_seconds = (time.perf_counter_ns() - started) * 1e-9
    per_instance = []
    for index, record in enumerate(records):
        summaries = {name: value.summary() for name, value in record["timings"].items()}
        per_instance.append({
            "instance": index + 1,
            "simulated_seconds": summaries["external_control_path"]["control_tick_count"] * step_ns * 1e-9,
            "telemetry_hashes": sorted(record["telemetry_hashes"]),
            "telemetry_artifact_count": record["telemetry_artifact_count"],
            "retained_telemetry_artifacts": record["retained_telemetry_artifacts"],
            "guidance_jobs": record["guidance_jobs"],
            "guidance_deadline_overruns": record["guidance_deadline_overruns"],
            "guidance_drops": record["guidance_drops"],
            "touchdown": record["touchdown"],
            "constraints_satisfied": record["constraints_satisfied"],
            **scheduling(index, isolated),
            **summaries,
        })
    summaries = {name: value.summary() for name, value in aggregate.items()}
    hashes = {value for item in per_instance for value in item["telemetry_hashes"]}
    evidence = {
        "schema_version": 1,
        "input_hash": manifest_hash,
        "input_manifest": manifest,
        "campaign_header": {"path": header_path.name, "sha256": file_hash(header_path)},
        "machine": machine,
        "paced": not args.unpaced,
        "priority_class": "high" if isolated else "normal",
        "fsw_priority_class": "high" if isolated else "normal",
        "fsw_thread_scheduler": "mmcss_pro_audio_critical" if isolated else "normal",
        "logical_processors_per_instance": 4 if isolated else 0,
        "control_rate_hz": round(1e9 / step_ns),
        "deadline_ns": deadline_ns,
        "deadline_measurement": deadline_measurement,
        "guidance_time_limit_s": args.guidance_time_limit,
        "guidance_max_iterations": args.guidance_max_iterations,
        "instance_count": args.instances,
        "requested_accumulated_simulated_seconds_per_instance": args.soak_seconds,
        "minimum_accumulated_simulated_seconds_per_instance": min(item["simulated_seconds"] for item in per_instance),
        "complete_missions_per_instance": round_number,
        "aggregate_simulated_seconds": sum(item["simulated_seconds"] for item in per_instance),
        "guidance_jobs": sum(item["guidance_jobs"] for item in per_instance),
        "guidance_deadline_overruns": sum(item["guidance_deadline_overruns"] for item in per_instance),
        "guidance_drops": sum(item["guidance_drops"] for item in per_instance),
        "touchdown": all(item["touchdown"] for item in per_instance),
        "constraints_satisfied": all(item["constraints_satisfied"] for item in per_instance),
        "identical_telemetry_hashes": len(hashes) == 1,
        "telemetry_artifact_retention": {
            "policy": "first_n_complete_missions_per_instance",
            "retained_missions_per_instance": args.retained_missions,
            "maximum_retained_hdf5_files": args.instances * args.retained_missions,
            "retained_hdf5_file_count": sum(
                len(item["retained_telemetry_artifacts"]) for item in per_instance),
            "mission_hdf5_hash_count": sum(item["telemetry_artifact_count"] for item in per_instance),
        },
        **summaries,
        "wall_time_seconds": wall_time_seconds,
        "rounds": rounds,
        "instances": per_instance,
    }
    evidence["evidence_hash_scope"] = "canonical_json_without_evidence_sha256_or_wall_time_seconds"
    evidence["evidence_sha256"] = evidence_hash(evidence)
    evidence = write_report(args.output, evidence)
    if not evidence["identical_telemetry_hashes"]:
        raise RuntimeError("telemetry hashes differ")
    return evidence


def main():
    args = options()
    evaluate(args)
    print(args.output)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise
