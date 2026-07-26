import argparse
import copy
import sys
import tempfile
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import run_monte_carlo as monte_carlo


def trial_result(payload):
    specification = payload[0]
    index = specification["index"]
    time.sleep((4 - index) * 0.002)
    result = {
        "index": index,
        "trial_seed": specification["trial_seed"],
        "telemetry_hash": f"{specification['trial_seed']:016x}",
        "replayed": index < 2,
        "touchdown": True,
        "position": [0.1 * index, -0.05 * index, 0.0],
        "velocity": [0.02 * index, 0.0, -1.0],
        "tilt": 0.01,
        "body_rate": 0.01,
        "fuel": 0.05 + 0.01 * index,
        "position_rmse": 0.1 + 0.01 * index,
        "attitude_rmse": 0.05 + 0.005 * index,
        "navigation_samples": 100 + index,
        "reported_constraints": True,
        "reported_violations": [],
        "flight_fault_mask": 0,
        "guidance_fallbacks": 0,
        "guidance_constraint_violation_count": int(index == 3),
        "minimum_guidance_constraint_margin": [0.2 - 0.01 * index, 0.3],
    }
    result.update({
        key: specification[key]
        for key in (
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
    return result


class MonteCarloTest(unittest.TestCase):
    def setUp(self):
        self.base, self.order = monte_carlo.scenario_values(ROOT / "scenarios" / "powered_descent.scn")
        self.specifications = monte_carlo.dispersions(self.base, 4, 43004, 0.25)
        self.manifest = {"campaign": "test"}
        self.input_hash = monte_carlo.digest(self.manifest)

    def run_campaign(self, checkpoint, workers, runner=trial_result, existing=None):
        if existing is None:
            existing = monte_carlo.load_checkpoint(
                checkpoint, self.manifest, self.input_hash, self.specifications
            )
        return monte_carlo.run_trials(
            self.specifications,
            self.base,
            self.order,
            {},
            checkpoint,
            self.input_hash,
            existing,
            workers,
            2,
            runner,
            ThreadPoolExecutor,
        )

    def test_checkpoint_resume_is_worker_invariant_and_bounded(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            active = 0
            peak = 0
            lock = threading.Lock()

            def tracked(payload):
                nonlocal active, peak
                with lock:
                    active += 1
                    peak = max(peak, active)
                try:
                    return trial_result(payload)
                finally:
                    with lock:
                        active -= 1

            parallel = self.run_campaign(root / "parallel.jsonl", 4, tracked)
            serial = self.run_campaign(root / "serial.jsonl", 1)
            self.assertLessEqual(peak, 2)
            self.assertEqual(monte_carlo.result_hash(parallel), monte_carlo.result_hash(serial))
            self.assertEqual(monte_carlo.evidence_hash(parallel), monte_carlo.evidence_hash(serial))
            resumed = monte_carlo.load_checkpoint(
                root / "parallel.jsonl", self.manifest, self.input_hash, self.specifications
            )

            def unexpected(payload):
                raise AssertionError(payload)

            replay = self.run_campaign(root / "parallel.jsonl", 4, unexpected, resumed)
            self.assertEqual(parallel, replay)

    def test_checkpoint_rejects_changed_inputs_and_corruption(self):
        with tempfile.TemporaryDirectory() as directory:
            checkpoint = Path(directory) / "campaign.jsonl"
            monte_carlo.load_checkpoint(
                checkpoint, self.manifest, self.input_hash, self.specifications
            )
            monte_carlo.append_checkpoint(
                checkpoint,
                monte_carlo.checkpoint_record(
                    self.input_hash, self.specifications[0], trial_result((self.specifications[0], {}, {}, {}))
                ),
            )
            changed = {"campaign": "changed"}
            with self.assertRaisesRegex(RuntimeError, "input mismatch"):
                monte_carlo.load_checkpoint(
                    checkpoint, changed, monte_carlo.digest(changed), self.specifications
                )
            with checkpoint.open("a", encoding="utf-8") as target:
                target.write("{\n")
            with self.assertRaisesRegex(RuntimeError, "record"):
                monte_carlo.load_checkpoint(
                    checkpoint, self.manifest, self.input_hash, self.specifications
                )
            recovered = Path(directory) / "recovered.jsonl"
            monte_carlo.load_checkpoint(
                recovered, self.manifest, self.input_hash, self.specifications
            )
            monte_carlo.append_checkpoint(
                recovered,
                monte_carlo.checkpoint_record(
                    self.input_hash, self.specifications[0], trial_result((self.specifications[0], {}, {}, {}))
                ),
            )
            with recovered.open("ab") as target:
                target.write(b'{"type":')
            loaded = monte_carlo.load_checkpoint(
                recovered, self.manifest, self.input_hash, self.specifications
            )
            self.assertEqual(set(loaded), {0})
            monte_carlo.append_checkpoint(
                recovered,
                monte_carlo.checkpoint_record(
                    self.input_hash, self.specifications[1], trial_result((self.specifications[1], {}, {}, {}))
                ),
            )
            loaded = monte_carlo.load_checkpoint(
                recovered, self.manifest, self.input_hash, self.specifications
            )
            self.assertEqual(set(loaded), {0, 1})
            earlier = Path(directory) / "earlier.jsonl"
            monte_carlo.load_checkpoint(
                earlier, self.manifest, self.input_hash, self.specifications
            )
            with earlier.open("ab") as target:
                target.write(b"{\n")
            monte_carlo.append_checkpoint(
                earlier,
                monte_carlo.checkpoint_record(
                    self.input_hash, self.specifications[0], trial_result((self.specifications[0], {}, {}, {}))
                ),
            )
            with self.assertRaisesRegex(RuntimeError, "record"):
                monte_carlo.load_checkpoint(
                    earlier, self.manifest, self.input_hash, self.specifications
                )

    def test_aggregate_reports_statistics_and_is_order_invariant(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            sim = root / "sim.exe"
            fsw = root / "fsw.exe"
            sim.write_bytes(b"sim")
            fsw.write_bytes(b"fsw")
            args = argparse.Namespace(
                sim=sim,
                fsw=fsw,
                scenario=ROOT / "scenarios" / "powered_descent.scn",
                runs=4,
                workers=2,
                seed=43004,
                fault_probability=0.25,
                replay_count=2,
                bootstrap=100,
                confidence=0.95,
            )
            results = [trial_result((value, {}, {}, {})) for value in reversed(self.specifications)]
            metrics = monte_carlo.aggregate(results, args, self.base)
            self.assertEqual(metrics["experiment"], "full_sil_monte_carlo")
            self.assertEqual(metrics["trajectory_count"], 4)
            self.assertEqual(metrics["landing"]["landing_success_count"], 4)
            self.assertEqual(metrics["landing"]["precision_landing_count"], 4)
            self.assertEqual(metrics["violations"]["guidance_constraint"]["count"], 1)
            self.assertEqual(metrics["violations"]["guidance_constraint"]["event_count"], 1)
            self.assertEqual(len(metrics["estimator"]["position_rmse_confidence_interval_m"]), 2)
            self.assertEqual(len(metrics["terminal"]["position_median_confidence_interval_m"]), 3)
            self.assertEqual(len(metrics["terminal"]["fuel_reserve_confidence_interval"]), 2)
            self.assertEqual(len(metrics["terminal"]["body_rate_median_confidence_interval_degps"]), 2)
            self.assertEqual(len(metrics["violations"]["no_touchdown"]["confidence_interval"]), 2)
            self.assertEqual(metrics["landing"]["minimum_guidance_constraint_margin"], [0.17, 0.3])
            self.assertEqual(metrics["evidence_sha256"], monte_carlo.report_hash(metrics))
            tampered = copy.deepcopy(metrics)
            tampered["landing"]["landing_success_count"] += 1
            self.assertNotEqual(metrics["evidence_sha256"], monte_carlo.report_hash(tampered))
            shuffled = copy.deepcopy(results)
            shuffled.reverse()
            other = monte_carlo.aggregate(shuffled, args, self.base)
            self.assertEqual(metrics["result_hash"], other["result_hash"])
            self.assertEqual(metrics["checkpoint"]["evidence_hash"], other["checkpoint"]["evidence_hash"])

    def test_input_manifest_binds_inputs_but_not_worker_count(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            sim = root / "sim.exe"
            fsw = root / "fsw.exe"
            sim.write_bytes(b"sim")
            fsw.write_bytes(b"fsw")
            args = argparse.Namespace(
                sim=sim,
                fsw=fsw,
                scenario=ROOT / "scenarios" / "powered_descent.scn",
                runs=4,
                workers=2,
                seed=43004,
                fault_probability=0.25,
                replay_count=2,
                bootstrap=100,
                confidence=0.95,
            )
            manifest, configuration_hash = monte_carlo.input_manifest(args, self.base)
            args.workers = 4
            other, other_hash = monte_carlo.input_manifest(args, self.base)
            self.assertEqual(manifest, other)
            self.assertEqual(configuration_hash, other_hash)

    def test_result_and_summary_integrity_are_enforced(self):
        with tempfile.TemporaryDirectory() as directory:
            checkpoint = Path(directory) / "campaign.jsonl"

            def wrong_index(payload):
                result = trial_result(payload)
                result["index"] += 1
                return result

            with self.assertRaisesRegex(RuntimeError, "result mismatch"):
                self.run_campaign(checkpoint, 1, wrong_index)
            results = [trial_result((value, {}, {}, {})) for value in self.specifications]
            results[0]["reported_constraints"] = False
            args = argparse.Namespace(
                sim=Path(directory) / "sim.exe",
                fsw=Path(directory) / "fsw.exe",
                scenario=ROOT / "scenarios" / "powered_descent.scn",
                runs=4,
                workers=1,
                seed=43004,
                fault_probability=0.25,
                replay_count=2,
                bootstrap=10,
                confidence=0.95,
            )
            with self.assertRaisesRegex(RuntimeError, "terminal summary mismatch"):
                monte_carlo.aggregate(results, args, self.base, self.manifest, self.input_hash)


if __name__ == "__main__":
    unittest.main()
