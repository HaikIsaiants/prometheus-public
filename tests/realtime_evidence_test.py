import json
import pathlib
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock


ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import run_realtime


class RealtimeEvidenceTest(unittest.TestCase):
    def tree(self, root):
        (root / "scenarios").mkdir(parents=True)
        (root / "bin").mkdir()
        scenario = "schema_version=1\nname=powered_descent\nseed=7\nstep_ns=5000000\n"
        (root / "scenarios" / "powered_descent.scn").write_text(scenario, encoding="utf-8")
        (root / "bin" / "prometheus_sim.exe").write_bytes(b"sim")
        (root / "bin" / "prometheus_fsw.exe").write_bytes(b"fsw")

    def args(self, root):
        return SimpleNamespace(
            sim=root / "bin" / "prometheus_sim.exe",
            fsw=root / "bin" / "prometheus_fsw.exe",
            scenario=root / "scenarios" / "powered_descent.scn",
            output=root / "out" / "evidence.json",
            artifact_dir=root / "out" / "artifacts",
            instances=2,
            soak_seconds=0.02,
            deadline_ns=5_000_000,
            retained_missions=1,
            guidance_time_limit=0.0,
            guidance_max_iterations=200,
            unpaced=False,
        )

    def runner(self, args, artifact_dir, round_number):
        round_dir = artifact_dir / f"round-{round_number:04d}"
        round_dir.mkdir(parents=True)
        results = []
        for index in range(args.instances):
            reported_failures = getattr(args, "reported_failures", False)
            base = 6_000_000 if args.unpaced or reported_failures else 100_000 + round_number * 100 + index
            result = {
                "step_ns": 5_000_000,
                "fsw_compute_ns": [base, base + 1],
                "control_path_ns": [6_000_000 + base, 7_000_000 + base],
                "scheduled_release_ns": [8_000_000 + base, 9_000_000 + base],
                "release_lateness_ns": [10_000_000 + base, 11_000_000 + base],
                "telemetry_hash": f"instance-{index}" if getattr(args, "different_hashes", False)
                else "deterministic",
                "guidance_jobs": 2,
                "guidance_deadline_overruns": 3 if reported_failures else 0,
                "guidance_drops": 2 if reported_failures else 0,
                "touchdown": not reported_failures,
                "constraints_satisfied": not reported_failures,
                **run_realtime.scheduling(index, sys.platform == "win32" and not args.unpaced),
            }
            artifacts = {}
            for name, suffix in (
                ("telemetry", ".h5"),
                ("summary", ".json"),
                ("timing", ".timing.json"),
                ("stdout", ".stdout.txt"),
                ("stderr", ".stderr.txt"),
            ):
                path = round_dir / f"instance-{index + 1}{suffix}"
                if name == "timing":
                    path.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
                elif name == "summary":
                    summary = {
                        "touchdown": result["touchdown"],
                        "constraints_satisfied": result["constraints_satisfied"],
                    }
                    path.write_text(json.dumps(summary) + "\n", encoding="utf-8")
                else:
                    path.write_text(f"{round_number}:{index + 1}:{name}\n", encoding="utf-8")
                artifacts[name] = run_realtime.artifact(path, artifact_dir)
            result["artifacts"] = artifacts
            results.append(result)
        return results

    def evaluate(self, root, runner=None, capacity=3):
        return run_realtime.evaluate(
            self.args(root),
            round_runner=runner or self.runner,
            sample_capacity=capacity,
        )

    def test_aggregation_artifacts_and_bounded_samples(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.tree(root)
            args = self.args(root)
            evidence = run_realtime.evaluate(
                args, round_runner=self.runner, sample_capacity=3
            )
            self.assertEqual(2, evidence["complete_missions_per_instance"])
            self.assertEqual(2, len(evidence["rounds"]))
            self.assertEqual(8, evidence["flight_loop_compute"]["control_tick_count"])
            self.assertEqual(3, evidence["flight_loop_compute"]["percentile_sample_count"])
            self.assertEqual("deterministic_reservoir", evidence["flight_loop_compute"]["percentile_method"])
            self.assertEqual(0, evidence["flight_loop_compute"]["deadline_misses"])
            self.assertEqual(8, evidence["external_control_path"]["deadline_misses"])
            self.assertEqual(8, evidence["scheduled_release"]["deadline_misses"])
            self.assertEqual(8, evidence["release_lateness"]["deadline_misses"])
            self.assertEqual(0.02, evidence["minimum_accumulated_simulated_seconds_per_instance"])
            self.assertEqual(0.04, evidence["aggregate_simulated_seconds"])
            self.assertEqual(200, evidence["control_rate_hz"])
            self.assertEqual("fsw_batch_decode_to_serialization", evidence["deadline_measurement"])
            self.assertEqual(evidence["machine"], evidence["input_manifest"]["machine"])
            self.assertEqual(evidence["evidence_sha256"], run_realtime.evidence_hash(evidence))
            self.assertNotIn("control_path_ns", json.dumps(evidence))
            for index in range(1, 3):
                self.assertTrue((args.artifact_dir / "round-0001" / f"instance-{index}.h5").is_file())
                self.assertFalse((args.artifact_dir / "round-0002" / f"instance-{index}.h5").exists())
                for round_number in range(1, 3):
                    round_dir = args.artifact_dir / f"round-{round_number:04d}"
                    for suffix in (".json", ".timing.json", ".stdout.txt", ".stderr.txt"):
                        self.assertTrue((round_dir / f"instance-{index}{suffix}").is_file())

    def test_measured_failures_are_reported_without_stopping(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.tree(root)
            args = self.args(root)
            args.reported_failures = True
            evidence = run_realtime.evaluate(
                args, round_runner=self.runner, sample_capacity=3
            )
            self.assertGreater(evidence["flight_loop_compute"]["deadline_misses"], 0)
            self.assertGreater(evidence["guidance_deadline_overruns"], 0)
            self.assertGreater(evidence["guidance_drops"], 0)
            self.assertFalse(evidence["touchdown"])
            self.assertFalse(evidence["constraints_satisfied"])

    def test_retention_count_is_configurable(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.tree(root)
            args = self.args(root)
            args.retained_missions = 2
            evidence = run_realtime.evaluate(
                args, round_runner=self.runner, sample_capacity=3
            )
            retention = evidence["telemetry_artifact_retention"]
            self.assertEqual(2, retention["retained_missions_per_instance"])
            self.assertEqual(4, retention["retained_hdf5_file_count"])
            for round_number in range(1, 3):
                for instance in range(1, 3):
                    path = args.artifact_dir / f"round-{round_number:04d}" / f"instance-{instance}.h5"
                    self.assertTrue(path.is_file())

    def test_hashes_are_stable_across_absolute_roots(self):
        with tempfile.TemporaryDirectory() as directory:
            base = pathlib.Path(directory)
            roots = [base / "left", base / "right"]
            evidence = []
            for root in roots:
                self.tree(root)
                evidence.append(self.evaluate(root))
            self.assertEqual(evidence[0]["input_hash"], evidence[1]["input_hash"])
            self.assertEqual(evidence[0]["evidence_sha256"], evidence[1]["evidence_sha256"])

    def test_resume_matches_uninterrupted_evidence(self):
        with tempfile.TemporaryDirectory() as directory:
            base = pathlib.Path(directory)
            resumed_root = base / "resumed"
            complete_root = base / "complete"
            self.tree(resumed_root)
            self.tree(complete_root)

            def interrupt(args, artifact_dir, round_number):
                if round_number == 2:
                    raise RuntimeError("interrupted")
                return self.runner(args, artifact_dir, round_number)

            with self.assertRaisesRegex(RuntimeError, "interrupted"):
                run_realtime.evaluate(
                    self.args(resumed_root),
                    round_runner=interrupt,
                    sample_capacity=3,
                )
            resumed = self.evaluate(resumed_root)
            complete = self.evaluate(complete_root)
            self.assertEqual(complete["input_hash"], resumed["input_hash"])
            self.assertEqual(complete["evidence_sha256"], resumed["evidence_sha256"])

    def test_resume_rejects_changed_inputs_and_corrupt_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            base = pathlib.Path(directory)
            changed_root = base / "changed"
            corrupt_root = base / "corrupt"
            self.tree(changed_root)
            self.tree(corrupt_root)

            def interrupt(args, artifact_dir, round_number):
                if round_number == 2:
                    raise RuntimeError("interrupted")
                return self.runner(args, artifact_dir, round_number)

            for root in (changed_root, corrupt_root):
                with self.assertRaisesRegex(RuntimeError, "interrupted"):
                    run_realtime.evaluate(
                        self.args(root),
                        round_runner=interrupt,
                        sample_capacity=3,
                    )
            scenario = self.args(changed_root).scenario
            scenario.write_text(
                scenario.read_text(encoding="utf-8").replace("seed=7", "seed=8"),
                encoding="utf-8",
            )
            with self.assertRaisesRegex(RuntimeError, "campaign header"):
                self.evaluate(changed_root)
            timing = corrupt_root / "out" / "artifacts" / "round-0001" / "instance-1.timing.json"
            timing.write_text(timing.read_text(encoding="utf-8") + " ", encoding="utf-8")
            with self.assertRaisesRegex(RuntimeError, "artifact hash mismatch"):
                self.evaluate(corrupt_root)

    def test_resume_rejects_cross_machine_provenance(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.tree(root)

            def interrupt(args, artifact_dir, round_number):
                if round_number == 2:
                    raise RuntimeError("interrupted")
                return self.runner(args, artifact_dir, round_number)

            first = {"hostname": "host-a", "system": "test", "python": "3.13"}
            second = {"hostname": "host-b", "system": "test", "python": "3.13"}
            with mock.patch.object(run_realtime, "machine_provenance", return_value=first):
                with self.assertRaisesRegex(RuntimeError, "interrupted"):
                    run_realtime.evaluate(
                        self.args(root), round_runner=interrupt, sample_capacity=3
                    )
            with mock.patch.object(run_realtime, "machine_provenance", return_value=second):
                with self.assertRaisesRegex(RuntimeError, "campaign header"):
                    self.evaluate(root)

    def test_incomplete_highest_round_is_recovered(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.tree(root)

            def interrupt(args, artifact_dir, round_number):
                if round_number == 2:
                    round_dir = artifact_dir / "round-0002"
                    round_dir.mkdir(parents=True)
                    (round_dir / "partial.h5").write_bytes(b"partial")
                    raise RuntimeError("interrupted")
                return self.runner(args, artifact_dir, round_number)

            with self.assertRaisesRegex(RuntimeError, "interrupted"):
                run_realtime.evaluate(
                    self.args(root), round_runner=interrupt, sample_capacity=3
                )
            evidence = self.evaluate(root)
            self.assertEqual(2, evidence["complete_missions_per_instance"])
            self.assertFalse((self.args(root).artifact_dir / "round-0002" / "partial.h5").exists())

    def test_unpaced_run_reports_normal_scheduling(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.tree(root)
            args = self.args(root)
            args.unpaced = True
            with mock.patch.object(run_realtime.sys, "platform", "win32"):
                evidence = run_realtime.evaluate(
                    args, round_runner=self.runner, sample_capacity=3
                )
                invocation = run_realtime.command(args, args.artifact_dir / "round-0001", 0)
            self.assertEqual("normal", evidence["priority_class"])
            self.assertEqual("normal", evidence["fsw_thread_scheduler"])
            self.assertEqual(0, evidence["logical_processors_per_instance"])
            self.assertGreater(evidence["flight_loop_compute"]["deadline_misses"], 0)
            self.assertNotIn("--high-priority", invocation)
            self.assertNotIn("--pacer-affinity-mask", invocation)

    def test_completed_rerun_is_idempotent(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.tree(root)
            args = self.args(root)
            first = run_realtime.evaluate(
                args, round_runner=self.runner, sample_capacity=3
            )
            contents = args.output.read_bytes()

            def unexpected(*unused):
                raise AssertionError("completed campaign reran")

            second = run_realtime.evaluate(
                args, round_runner=unexpected, sample_capacity=3
            )
            self.assertEqual(first, second)
            self.assertEqual(contents, args.output.read_bytes())

    def test_deterministic_hash_mismatch_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.tree(root)
            args = self.args(root)
            args.different_hashes = True
            with self.assertRaisesRegex(RuntimeError, "telemetry hashes differ"):
                run_realtime.evaluate(
                    args, round_runner=self.runner, sample_capacity=3
                )


if __name__ == "__main__":
    unittest.main()
