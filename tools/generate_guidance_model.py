import argparse
import os
import pathlib

import casadi as ca


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "output",
        nargs="?",
        default=pathlib.Path(__file__).resolve().parents[1] / "guidance" / "generated",
    )
    args = parser.parse_args()
    output = pathlib.Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)

    state = ca.SX.sym("state", 7)
    thrust = ca.SX.sym("thrust", 3)
    parameters = ca.SX.sym("parameters", 3)
    dt, gravity, specific_impulse = parameters[0], parameters[1], parameters[2]
    acceleration = thrust / state[6] + ca.vertcat(0, 0, -gravity)
    # The epsilon keeps the mass-flow Jacobian finite at zero thrust.
    mass_flow = ca.sqrt(ca.dot(thrust, thrust) + 1e-12) / (specific_impulse * 9.80665)
    next_state = ca.vertcat(
        state[0:3] + dt * state[3:6] + 0.5 * dt * dt * acceleration,
        state[3:6] + dt * acceleration,
        state[6] - dt * mass_flow,
    )
    function = ca.Function(
        "prometheus_guidance_model",
        [state, thrust, parameters],
        [next_state, ca.densify(ca.jacobian(next_state, state)), ca.densify(ca.jacobian(next_state, thrust))],
    )

    previous = pathlib.Path.cwd()
    os.chdir(output)
    try:
        generator = ca.CodeGenerator(
            "guidance_model.c",
            {"with_header": True, "verbose": False, "cpp": False},
        )
        generator.add(function)
        generator.generate()
    finally:
        os.chdir(previous)
    for name in ("guidance_model.c", "guidance_model.h"):
        path = output / name
        source = path.read_text(encoding="utf-8")
        source = "\n".join(line.rstrip() for line in source.splitlines()) + "\n"
        if name == "guidance_model.h":
            source = source.lstrip("\n")
            source = f"#ifndef PROMETHEUS_GUIDANCE_MODEL_H\n#define PROMETHEUS_GUIDANCE_MODEL_H\n\n{source}\n#endif\n"
        path.write_text(source, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
