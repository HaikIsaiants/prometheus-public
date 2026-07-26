import argparse
import math
import pathlib

import h5py
import numpy as np


PANELS = (
    "3D Trajectory Playback",
    "Truth vs Estimate Position",
    "Truth vs Estimate Velocity",
    "Covariance Envelopes",
    "Innovations and NIS",
    "Guidance Constraints",
    "Control Commands",
    "Flight Modes",
    "Injected and Detected Faults",
    "Final Landing Statistics",
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("artifact", type=pathlib.Path)
    parser.add_argument("--telemetry", type=pathlib.Path)
    args = parser.parse_args()
    content = args.artifact.read_text(encoding="utf-8")
    required = ("<html", "Plotly.newPlot", "Plotly.addFrames", *PANELS)
    missing = [value for value in required if value not in content]
    if '<script src="https://cdn.plot.ly' in content:
        missing.append("embedded Plotly runtime")
    if args.telemetry:
        with h5py.File(args.telemetry, "r") as file:
            valid = file["navigation_valid"][:].astype(bool)
            position_error = file["navigation_position_n_m"][:][valid] - file["position_n_m"][:][valid]
            position_rmse = math.sqrt(float(np.mean(np.sum(position_error * position_error, axis=1))))
            truth = file["attitude_nb"][:][valid]
            estimate = file["navigation_attitude_nb"][:][valid]
            dots = np.abs(np.sum(truth * estimate, axis=1))
            attitude_error = np.degrees(2.0 * np.arccos(np.clip(dots, 0.0, 1.0)))
            attitude_rmse = math.sqrt(float(np.mean(attitude_error * attitude_error)))
        for value in (f"{position_rmse:.4f} m", f"{attitude_rmse:.4f} deg"):
            if value not in content:
                missing.append(value)
    if missing:
        raise RuntimeError(f"invalid viewer artifact: {', '.join(missing)}")
    print(args.artifact)


if __name__ == "__main__":
    main()
