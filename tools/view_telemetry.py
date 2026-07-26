import argparse
import math
import pathlib

import h5py
import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots


AXES = ("x", "y", "z")
COLORS = ("#2563eb", "#dc2626", "#16a34a")
SENSORS = ("IMU", "GNSS", "Barometer", "Radar altimeter")
CONSTRAINTS = (
    "Thrust",
    "Gimbal",
    "Tilt",
    "Throttle slew",
    "Lateral acceleration",
    "Glide slope",
    "Terminal state",
    "Fuel reserve",
)
FLIGHT_MODES = (
    "Initialization",
    "Navigation convergence",
    "Ignition",
    "Powered descent",
    "Terminal descent",
    "Touchdown",
    "Failure declaration",
)
FLIGHT_FAULTS = (
    "Sensor timeout",
    "Excessive innovation",
    "Thrust residual",
    "Actuator saturation",
    "Guidance infeasible",
)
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


def options():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=pathlib.Path)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--max-frames", type=int, default=600)
    return parser.parse_args()


def text(value):
    return value.decode("utf-8") if isinstance(value, bytes) else str(value)


def labels(file, name, default):
    if name not in file.attrs:
        return tuple(default)
    value = file.attrs[name]
    if isinstance(value, np.ndarray):
        return tuple(text(item) for item in value)
    return tuple(item.strip() for item in text(value).split(",") if item.strip())


def quaternion_error_deg(truth, estimate):
    # Quaternion sign pairs represent the same physical attitude.
    dots = np.abs(np.sum(truth * estimate, axis=1))
    return np.degrees(2.0 * np.arccos(np.clip(dots, 0.0, 1.0)))


def read(path):
    with h5py.File(path, "r") as file:
        # TODO: load large telemetry datasets lazily
        data = {name: file[name][:] for name in file.keys()}
        data["attrs"] = {name: file.attrs[name] for name in file.attrs}
        data["sensor_labels"] = labels(file, "sensor_order", SENSORS)
        data["constraint_labels"] = labels(file, "guidance_constraint_order", CONSTRAINTS)
        data["mode_labels"] = labels(file, "flight_mode_labels", FLIGHT_MODES)
        data["fault_labels"] = labels(file, "flight_fault_labels", FLIGHT_FAULTS)
        data["injected_fault_labels"] = labels(file, "injected_fault_labels", ())
    return data


def add_state_traces(figure, time_s, truth, estimate, row, title):
    for index, axis in enumerate(AXES):
        figure.add_trace(
            go.Scatter(x=time_s, y=truth[:, index], name=f"Truth {title} {axis}", line={"color": COLORS[index]}),
            row=row,
            col=1 if title == "position" else 2,
        )
        figure.add_trace(
            go.Scatter(
                x=time_s,
                y=estimate[:, index],
                name=f"Estimate {title} {axis}",
                line={"color": COLORS[index], "dash": "dot"},
            ),
            row=row,
            col=1 if title == "position" else 2,
        )


def add_covariance(figure, time_s, truth, estimate, covariance):
    for index, axis in enumerate(AXES):
        error = estimate[:, index] - truth[:, index]
        sigma = 3.0 * np.sqrt(np.maximum(covariance[:, index, index], 0.0))
        figure.add_trace(
            go.Scatter(x=time_s, y=error, name=f"{axis} error", line={"color": COLORS[index]}), row=3, col=1
        )
        figure.add_trace(
            go.Scatter(
                x=time_s,
                y=sigma,
                name=f"{axis} +3σ",
                line={"color": COLORS[index], "dash": "dash"},
            ),
            row=3,
            col=1,
        )
        figure.add_trace(
            go.Scatter(
                x=time_s,
                y=-sigma,
                name=f"{axis} -3σ",
                line={"color": COLORS[index], "dash": "dash"},
                showlegend=False,
            ),
            row=3,
            col=1,
        )


def add_innovations(figure, time_s, data):
    innovation = data["navigation_innovation"]
    sizes = data["navigation_innovation_size"]
    active = np.arange(innovation.shape[2])[None, None, :] < sizes[:, :, None]
    norms = np.linalg.norm(np.where(active, innovation, 0.0), axis=2)
    sensor_labels = data["sensor_labels"]
    # TODO: legend is still kind of a mess on long fault runs, group these by sensor
    for index in range(innovation.shape[1]):
        name = sensor_labels[index] if index < len(sensor_labels) else f"Sensor {index}"
        figure.add_trace(
            go.Scatter(x=time_s, y=norms[:, index], name=f"{name} innovation"),
            row=3,
            col=2,
            secondary_y=False,
        )
        figure.add_trace(
            go.Scatter(x=time_s, y=data["navigation_sensor_nis"][:, index], name=f"{name} NIS", line={"dash": "dot"}),
            row=3,
            col=2,
            secondary_y=True,
        )


def add_constraints(figure, time_s, data):
    margins = data["guidance_constraint_margin"]
    names = data["constraint_labels"]
    for index in range(margins.shape[1]):
        name = names[index] if index < len(names) else f"Constraint {index}"
        figure.add_trace(go.Scatter(x=time_s, y=margins[:, index], name=name), row=4, col=1)
    figure.add_trace(
        go.Scatter(x=(time_s[0], time_s[-1]), y=(0.0, 0.0), name="Constraint limit", line={"color": "#111827"}),
        row=4,
        col=1,
    )


def add_commands(figure, time_s, data):
    command = data["engine_command"]
    state = data["engine_state"]
    for engine in range(command.shape[1]):
        prefix = f"Engine {engine + 1}"
        figure.add_trace(
            go.Scatter(x=time_s, y=command[:, engine, 1], name=f"{prefix} throttle command"),
            row=4,
            col=2,
            secondary_y=False,
        )
        figure.add_trace(
            go.Scatter(x=time_s, y=state[:, engine, 1], name=f"{prefix} throttle achieved", line={"dash": "dot"}),
            row=4,
            col=2,
            secondary_y=False,
        )
        for index, axis in ((2, "gimbal x"), (3, "gimbal y")):
            figure.add_trace(
                go.Scatter(x=time_s, y=command[:, engine, index], name=f"{prefix} {axis} command"),
                row=4,
                col=2,
                secondary_y=True,
            )
            figure.add_trace(
                go.Scatter(
                    x=time_s,
                    y=state[:, engine, index],
                    name=f"{prefix} {axis} achieved",
                    line={"dash": "dot"},
                ),
                row=4,
                col=2,
                secondary_y=True,
            )


def add_fault_lanes(figure, time_s, mask, names, prefix, lane):
    for bit, name in enumerate(names):
        active = mask.astype(np.uint64) & (np.uint64(1) << np.uint64(bit))
        values = np.where(active != 0, lane, np.nan)
        figure.add_trace(
            go.Scatter(x=time_s, y=values, name=f"{prefix}: {name}", line_shape="hv", mode="lines"), row=5, col=2
        )
        lane += 1
    return lane


def add_faults(figure, time_s, data):
    injected = data.get("injected_fault_mask", np.zeros(time_s.size, dtype=np.uint64))
    names = data["injected_fault_labels"]
    lane = 1
    if names:
        lane = add_fault_lanes(figure, time_s, injected, names, "Injected", lane)
    else:
        figure.add_trace(
            go.Scatter(x=time_s, y=injected, name="Injected faults", line_shape="hv", mode="lines"), row=5, col=2
        )
        lane += 1
    add_fault_lanes(figure, time_s, data["flight_faults"], data["fault_labels"], "Detected", lane)


def statistics(data):
    attrs = data["attrs"]
    position = data["terminal_position_n_m"]
    velocity = data["terminal_velocity_n_mps"]
    valid = data["navigation_valid"].astype(bool)
    position_error = data["navigation_position_n_m"][valid] - data["position_n_m"][valid]
    position_rmse = math.sqrt(float(np.mean(np.sum(position_error * position_error, axis=1))))
    attitude_error = quaternion_error_deg(data["attitude_nb"][valid], data["navigation_attitude_nb"][valid])
    attitude_rmse = math.sqrt(float(np.mean(attitude_error * attitude_error)))
    values = (
        text(attrs["scenario_name"]),
        text(attrs["telemetry_hash"]),
        "Yes" if attrs["terminal_touchdown"] else "No",
        f"{float(attrs['terminal_time_ns']) * 1e-9:.3f} s",
        f"[{position[0]:.3f}, {position[1]:.3f}, {position[2]:.3f}] m",
        f"[{velocity[0]:.3f}, {velocity[1]:.3f}, {velocity[2]:.3f}] m/s",
        f"{math.degrees(float(attrs['terminal_tilt_rad'])):.3f} deg",
        f"{math.degrees(float(attrs['terminal_body_rate_radps'])):.3f} deg/s",
        f"{100.0 * float(attrs['terminal_fuel_reserve']):.3f}%",
        "Yes" if attrs["terminal_constraints_satisfied"] else "No",
        text(attrs["terminal_violations"]) or "None",
        f"{position_rmse:.4f} m",
        f"{attitude_rmse:.4f} deg",
    )
    names = (
        "Scenario",
        "Telemetry hash",
        "Touchdown",
        "Touchdown time",
        "Terminal position",
        "Terminal velocity",
        "Terminal tilt",
        "Terminal body rate",
        "Fuel reserve",
        "Constraints satisfied",
        "Violations",
        "Position RMSE",
        "Attitude RMSE",
    )
    return names, values


def figure(data, max_frames):
    if max_frames < 1:
        raise ValueError("max-frames must be positive")
    time_s = data["time_ns"].astype(float) * 1e-9
    truth_position = data["position_n_m"]
    estimate_position = data["navigation_position_n_m"]
    figure = make_subplots(
        rows=6,
        cols=2,
        specs=(
            ({"type": "scene", "colspan": 2}, None),
            ({"type": "xy"}, {"type": "xy"}),
            ({"type": "xy"}, {"type": "xy", "secondary_y": True}),
            ({"type": "xy"}, {"type": "xy", "secondary_y": True}),
            ({"type": "xy"}, {"type": "xy"}),
            ({"type": "table", "colspan": 2}, None),
        ),
        subplot_titles=PANELS,
        vertical_spacing=0.045,
        row_heights=(0.28, 0.14, 0.14, 0.14, 0.10, 0.20),
    )
    figure.add_trace(
        go.Scatter3d(
            x=truth_position[:, 0],
            y=truth_position[:, 1],
            z=truth_position[:, 2],
            name="Truth trajectory",
            mode="lines",
        ),
        row=1,
        col=1,
    )
    figure.add_trace(
        go.Scatter3d(
            x=estimate_position[:, 0],
            y=estimate_position[:, 1],
            z=estimate_position[:, 2],
            name="Estimated trajectory",
            mode="lines",
            line={"dash": "dash"},
        ),
        row=1,
        col=1,
    )
    truth_marker = len(figure.data)
    figure.add_trace(
        go.Scatter3d(
            x=(truth_position[0, 0],),
            y=(truth_position[0, 1],),
            z=(truth_position[0, 2],),
            name="Truth vehicle",
            mode="markers",
            marker={"size": 6},
        ),
        row=1,
        col=1,
    )
    estimate_marker = len(figure.data)
    figure.add_trace(
        go.Scatter3d(
            x=(estimate_position[0, 0],),
            y=(estimate_position[0, 1],),
            z=(estimate_position[0, 2],),
            name="Estimated vehicle",
            mode="markers",
            marker={"size": 5, "symbol": "diamond"},
        ),
        row=1,
        col=1,
    )
    add_state_traces(figure, time_s, truth_position, estimate_position, 2, "position")
    add_state_traces(figure, time_s, data["velocity_n_mps"], data["navigation_velocity_n_mps"], 2, "velocity")
    add_covariance(figure, time_s, truth_position, estimate_position, data["navigation_covariance"])
    add_innovations(figure, time_s, data)
    add_constraints(figure, time_s, data)
    add_commands(figure, time_s, data)
    figure.add_trace(go.Scatter(x=time_s, y=data["flight_mode"], name="Flight mode", line_shape="hv"), row=5, col=1)
    add_faults(figure, time_s, data)
    names, values = statistics(data)
    figure.add_trace(
        go.Table(
            header={"values": ("Metric", "Value"), "fill_color": "#1f2937", "font": {"color": "white"}},
            cells={"values": (names, values), "fill_color": ("#f3f4f6", "white")},
        ),
        row=6,
        col=1,
    )
    indices = np.unique(np.linspace(0, time_s.size - 1, min(time_s.size, max_frames), dtype=int))
    frames = []
    steps = []
    for index in indices:
        name = str(int(index))
        frames.append(
            go.Frame(
                name=name,
                traces=(truth_marker, estimate_marker),
                data=(
                    go.Scatter3d(
                        x=(truth_position[index, 0],),
                        y=(truth_position[index, 1],),
                        z=(truth_position[index, 2],),
                    ),
                    go.Scatter3d(
                        x=(estimate_position[index, 0],),
                        y=(estimate_position[index, 1],),
                        z=(estimate_position[index, 2],),
                    ),
                ),
            )
        )
        steps.append(
            {
                "label": f"{time_s[index]:.2f}",
                "method": "animate",
                "args": [[name], {"mode": "immediate", "frame": {"duration": 0, "redraw": True}}],
            }
        )
    figure.frames = frames
    figure.update_layout(
        title="Prometheus Flight Telemetry",
        height=2400,
        template="plotly_white",
        hovermode="x unified",
        scene={"aspectmode": "data", "xaxis_title": "East (m)", "yaxis_title": "North (m)", "zaxis_title": "Up (m)"},
        updatemenus=(
            {
                "type": "buttons",
                "x": 0.02,
                "y": 0.995,
                "buttons": (
                    {
                        "label": "Play",
                        "method": "animate",
                        "args": [None, {"fromcurrent": True, "frame": {"duration": 30, "redraw": True}}],
                    },
                    {
                        "label": "Pause",
                        "method": "animate",
                        "args": [[None], {"mode": "immediate", "frame": {"duration": 0, "redraw": False}}],
                    },
                ),
            },
        ),
        sliders=({"active": 0, "currentvalue": {"prefix": "Time (s): "}, "steps": steps},),
    )
    figure.update_yaxes(title_text="Position error (m)", row=3, col=1)
    figure.update_yaxes(title_text="Innovation norm", row=3, col=2, secondary_y=False)
    figure.update_yaxes(title_text="NIS", row=3, col=2, secondary_y=True)
    figure.update_yaxes(title_text="Margin", row=4, col=1)
    figure.update_yaxes(title_text="Throttle", row=4, col=2, secondary_y=False)
    figure.update_yaxes(title_text="Gimbal (rad)", row=4, col=2, secondary_y=True)
    figure.update_yaxes(
        title_text="Mode",
        tickmode="array",
        tickvals=list(range(len(data["mode_labels"]))),
        ticktext=list(data["mode_labels"]),
        row=5,
        col=1,
    )
    return figure


def main():
    args = options()
    data = read(args.input)
    # print(data["attrs"])
    # print({name: value.shape for name, value in data.items() if hasattr(value, "shape")})
    result = figure(data, args.max_frames)
    # result.show()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    result.write_html(args.output, include_plotlyjs=True, full_html=True, auto_play=False,
                      config={"responsive": True}, div_id=f"prometheus-{text(data['attrs']['telemetry_hash'])}")
    print(args.output)


if __name__ == "__main__":
    main()
