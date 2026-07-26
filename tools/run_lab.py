import argparse
import ctypes
import gc
import json
import pathlib
import subprocess
import sys
import time


def options():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim", required=True)
    parser.add_argument("--fsw", required=True)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--summary", required=True)
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--timing-output")
    parser.add_argument("--deadline-ns", type=int, default=5_000_000)
    parser.add_argument("--guidance-time-limit", type=float)
    parser.add_argument("--guidance-max-iterations", type=int)
    parser.add_argument("--paced", action="store_true")
    parser.add_argument("--high-priority", action="store_true")
    parser.add_argument("--pacer-affinity-mask", type=lambda value: int(value, 0))
    parser.add_argument("--sim-affinity-mask", type=lambda value: int(value, 0))
    parser.add_argument("--fsw-affinity-mask", type=lambda value: int(value, 0))
    parser.add_argument("--fsw-main-affinity-mask", type=lambda value: int(value, 0))
    parser.add_argument("--fsw-guidance-affinity-mask", type=lambda value: int(value, 0))
    parser.add_argument("--async-guidance", action="store_true")
    parser.add_argument("--no-telemetry", action="store_true")
    return parser.parse_args()


def scenario_values(path):
    values = {}
    for line in pathlib.Path(path).read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line:
            key, value = line.split("=", 1)
            values[key] = value
    return values


def repeated_path(path, index):
    value = pathlib.Path(path)
    if index == 0:
        return value
    return value.with_name(f"{value.stem}.repeat{index + 1}{value.suffix}")


def timing_summary(latencies, deadline_ns):
    ordered = sorted(latencies)

    # Percentiles interpolate linearly between adjacent ordered samples.
    def percentile(fraction):
        position = (len(ordered) - 1) * fraction
        lower = int(position)
        upper = min(lower + 1, len(ordered) - 1)
        return round(ordered[lower] + (ordered[upper] - ordered[lower]) * (position - lower))

    return {
        "control_tick_count": len(ordered),
        "deadline_ns": deadline_ns,
        "deadline_misses": sum(value > deadline_ns for value in ordered),
        "maximum_latency_ns": ordered[-1],
        "p50_latency_ns": percentile(0.50),
        "p95_latency_ns": percentile(0.95),
        "p99_latency_ns": percentile(0.99),
    }


def wait_until(target_ns):
    while True:
        remaining_ns = target_ns - time.perf_counter_ns()
        if remaining_ns <= 0:
            return
        if remaining_ns > 2_000_000:
            # Sleep early, then spin through the final millisecond for tighter releases.
            time.sleep((remaining_ns - 1_000_000) * 1e-9)


def configure_process(process, high_priority, affinity_mask):
    if not high_priority and affinity_mask is None:
        return
    if sys.platform != "win32":
        raise RuntimeError("process scheduling options require Windows")
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel32.GetCurrentProcess.restype = ctypes.c_void_p
    kernel32.GetCurrentThread.restype = ctypes.c_void_p
    kernel32.GetPriorityClass.argtypes = (ctypes.c_void_p,)
    kernel32.GetPriorityClass.restype = ctypes.c_uint32
    kernel32.SetPriorityClass.argtypes = (ctypes.c_void_p, ctypes.c_uint32)
    kernel32.SetProcessAffinityMask.argtypes = (ctypes.c_void_p, ctypes.c_size_t)
    kernel32.SetThreadPriority.argtypes = (ctypes.c_void_p, ctypes.c_int)
    handle = kernel32.GetCurrentProcess() if process is None else process._handle
    if high_priority:
        if not kernel32.SetPriorityClass(handle, subprocess.HIGH_PRIORITY_CLASS):
            raise OSError(ctypes.get_last_error())
        if kernel32.GetPriorityClass(handle) != subprocess.HIGH_PRIORITY_CLASS:
            raise RuntimeError("unable to verify process priority")
    if high_priority and process is None and not kernel32.SetThreadPriority(kernel32.GetCurrentThread(), 2):
        raise OSError(ctypes.get_last_error())
    if affinity_mask is not None and not kernel32.SetProcessAffinityMask(handle, affinity_mask):
        raise OSError(ctypes.get_last_error())


def flight_command(fsw, values):
    gimbal = values["command_gimbal"].split(",")
    command = [
        fsw,
        "--engine-count", values["engine_count"],
        "--throttle", values["command_throttle"],
        "--gimbal-x", gimbal[0],
        "--gimbal-y", gimbal[1],
        "--step-ns", values["step_ns"],
        "--gravity", values["gravity"],
    ]
    if values.get("flight_control_enabled") != "true":
        return command
    target_position = values["guidance_target_position"].split(",")
    target_velocity = values["guidance_target_velocity"].split(",")
    wet_com = values["wet_com"].split(",")
    command += [
        "--closed-loop",
        "--engine-max-thrust", values["engine_max_thrust"],
        "--minimum-throttle", values["engine_min_throttle"],
        "--maximum-throttle", values["engine_max_throttle"],
        "--gimbal-limit", values["engine_gimbal_limit"],
        "--throttle-slew", values["engine_throttle_slew"],
        "--gimbal-slew", values["engine_gimbal_slew"],
        "--specific-impulse", values["engine_specific_impulse"],
        "--dry-mass", values["dry_mass"],
        "--propellant-mass", values["propellant_mass"],
        "--lever-arm", str(abs(float(wet_com[2]))),
        "--guidance-period-ns", values["guidance_period_ns"],
        "--horizon-steps", values["guidance_horizon_steps"],
        "--horizon-step", values["guidance_horizon_step_s"],
        "--target-x", target_position[0],
        "--target-y", target_position[1],
        "--target-z", target_position[2],
        "--target-vx", target_velocity[0],
        "--target-vy", target_velocity[1],
        "--target-vz", target_velocity[2],
        "--maximum-tilt", values["guidance_maximum_tilt"],
        "--lateral-acceleration", values["guidance_lateral_acceleration"],
        "--glide-slope", values["guidance_glide_slope"],
        "--fuel-reserve", values["guidance_fuel_reserve"],
        "--terminal-horizontal-position", values["terminal_horizontal_position_limit"],
        "--terminal-horizontal-speed", values["terminal_horizontal_speed_limit"],
        "--terminal-vertical-speed", values["terminal_vertical_speed_limit"],
        "--terminal-descent-altitude", values["terminal_descent_altitude"],
        "--touchdown-altitude", values["touchdown_altitude"],
    ]
    if "guidance_timeout_start_ns" in values:
        command += [
            "--guidance-timeout-start-ns", values["guidance_timeout_start_ns"],
            "--guidance-timeout-end-ns", values["guidance_timeout_end_ns"],
        ]
    return command


def run_once(args, values, index):
    output = repeated_path(args.output, index)
    summary = repeated_path(args.summary, index)
    output.parent.mkdir(parents=True, exist_ok=True)
    summary.parent.mkdir(parents=True, exist_ok=True)
    closed_loop = values.get("flight_control_enabled") == "true"
    fsw_command = flight_command(args.fsw, values)
    if closed_loop:
        if args.guidance_time_limit is not None:
            fsw_command += ["--guidance-time-limit", str(args.guidance_time_limit)]
        if args.guidance_max_iterations is not None:
            fsw_command += ["--guidance-max-iterations", str(args.guidance_max_iterations)]
        if args.async_guidance:
            fsw_command.append("--async-guidance")
        if args.high_priority and args.async_guidance:
            fsw_command.append("--mmcss-flight-loop")
        if args.fsw_main_affinity_mask is not None:
            fsw_command += ["--main-affinity-mask", hex(args.fsw_main_affinity_mask)]
        if args.fsw_guidance_affinity_mask is not None:
            fsw_command += ["--guidance-affinity-mask", hex(args.fsw_guidance_affinity_mask)]
    fsw = subprocess.Popen(
        fsw_command,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        bufsize=1,
    )
    configure_process(fsw, args.high_priority, args.fsw_affinity_mask)
    if args.timing_output:
        time.sleep(0.1)
    sim_command = [args.sim, "--scenario", args.scenario, "--summary", str(summary), "--interactive"]
    if args.no_telemetry:
        sim_command.append("--no-telemetry")
    else:
        sim_command += ["--output", str(output)]
    sim = subprocess.Popen(
        sim_command,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        bufsize=1,
    )
    configure_process(sim, args.high_priority, args.sim_affinity_mask)
    done = None
    control_path_ns = []
    scheduled_release_ns = []
    release_lateness_ns = []
    next_release_ns = None
    guidance_jobs = 0
    guidance_deadline_overruns = 0
    guidance_drops = 0
    fsw_compute_ns = []
    restore_gc = args.paced and gc.isenabled()
    if args.paced:
        gc.disable()
    try:
        while True:
            acknowledgement = sim.stdout.readline()
            if not acknowledgement:
                break
            if acknowledgement.startswith("DONE "):
                done = acknowledgement.strip()
                break
            if not acknowledgement.startswith("A "):
                raise RuntimeError("invalid simulator protocol output")
            sensors = []
            while True:
                sensor = sim.stdout.readline()
                if not sensor.startswith("S "):
                    raise RuntimeError("invalid simulator sensor output")
                sensors.append(sensor)
                if " CLOCK " in sensor:
                    break
            if args.paced:
                planned_release_ns = time.perf_counter_ns() if next_release_ns is None \
                    else next_release_ns + int(values["step_ns"])
                now_ns = time.perf_counter_ns()
                if now_ns > planned_release_ns:
                    # A late tick becomes the new pacing origin to prevent backlog growth.
                    control_started_ns = now_ns
                    next_release_ns = now_ns
                else:
                    wait_until(planned_release_ns)
                    control_started_ns = time.perf_counter_ns()
                    next_release_ns = planned_release_ns
            else:
                planned_release_ns = time.perf_counter_ns()
                control_started_ns = planned_release_ns
            batch = acknowledgement + "".join(sensors)
            fsw.stdin.write("B " + batch.replace("\n", "\x1e") + "\n")
            fsw.stdin.flush()
            navigation = fsw.stdout.readline()
            flight = fsw.stdout.readline() if closed_loop else None
            command = fsw.stdout.readline()
            completed_ns = time.perf_counter_ns()
            guidance_timing = fsw.stdout.readline() if closed_loop and args.async_guidance else None
            if not navigation.startswith("N ") or (closed_loop and not flight.startswith("F ")) \
                    or not command.startswith("C "):
                raise RuntimeError("invalid flight computer protocol output")
            if guidance_timing:
                parts = guidance_timing.split()
                if len(parts) != 5 or parts[0] != "G":
                    raise RuntimeError("invalid guidance timing output")
                guidance_jobs, guidance_deadline_overruns, guidance_drops = map(int, parts[1:4])
                fsw_compute_ns.append(int(parts[4]))
            control_path_ns.append(completed_ns - control_started_ns)
            scheduled_release_ns.append(completed_ns - planned_release_ns)
            release_lateness_ns.append(control_started_ns - planned_release_ns)
            sim.stdin.write(navigation)
            if flight:
                sim.stdin.write(flight)
            sim.stdin.write(command)
            sim.stdin.flush()
    finally:
        if restore_gc:
            gc.enable()
        if sim.stdin:
            sim.stdin.close()
        if fsw.stdin:
            fsw.stdin.close()
    sim_error = sim.stderr.read()
    fsw_error = fsw.stderr.read()
    sim_code = sim.wait()
    fsw_code = fsw.wait()
    if sim_code != 0 or fsw_code != 0 or done is None:
        raise RuntimeError(f"process failure sim={sim_code} fsw={fsw_code} sim_error={sim_error} fsw_error={fsw_error}")
    parts = done.split()
    telemetry_hash = parts[1]
    summary_data = json.loads(summary.read_text(encoding="utf-8"))
    if summary_data["telemetry_hash"] != telemetry_hash or (not args.no_telemetry and not output.is_file()):
        raise RuntimeError("invalid end-to-end artifacts")
    fsw_compute = timing_summary(fsw_compute_ns, args.deadline_ns) if fsw_compute_ns else None
    if args.timing_output:
        timing_path = repeated_path(args.timing_output, index)
        timing_path.parent.mkdir(parents=True, exist_ok=True)
        timing = timing_summary(control_path_ns, args.deadline_ns)
        scheduled = timing_summary(scheduled_release_ns, args.deadline_ns)
        scheduled["measurement"] = "scheduled_control_release_to_command_read"
        lateness = timing_summary(release_lateness_ns, args.deadline_ns)
        lateness["measurement"] = "planned_release_to_actual_release"
        if fsw_compute:
            fsw_compute["measurement"] = "fsw_batch_decode_to_serialization"
        timing.update({
            "measurement": "sensor_batch_write_start_to_command_read",
            "paced": args.paced,
            "priority_class": "high" if args.high_priority else "normal",
            "fsw_priority_class": "high" if args.high_priority else "normal",
            "fsw_thread_scheduler": "mmcss_pro_audio_critical"
            if args.high_priority and args.async_guidance else "normal",
            "pacer_affinity_mask": args.pacer_affinity_mask or 0,
            "sim_affinity_mask": args.sim_affinity_mask or 0,
            "fsw_affinity_mask": args.fsw_affinity_mask or 0,
            "fsw_main_affinity_mask": args.fsw_main_affinity_mask or 0,
            "fsw_guidance_affinity_mask": args.fsw_guidance_affinity_mask or 0,
            "guidance_time_limit_s": args.guidance_time_limit or 0.0,
            "guidance_max_iterations": args.guidance_max_iterations or 0,
            "asynchronous_guidance": args.async_guidance,
            "guidance_jobs": guidance_jobs,
            "guidance_deadline_overruns": guidance_deadline_overruns,
            "guidance_drops": guidance_drops,
            "step_ns": int(values["step_ns"]),
            "simulated_seconds": len(control_path_ns) * int(values["step_ns"]) * 1e-9,
            "telemetry_hash": telemetry_hash,
            "control_path_ns": control_path_ns,
            "scheduled_release_ns": scheduled_release_ns,
            "scheduled_release": scheduled,
            "release_lateness_ns": release_lateness_ns,
            "release_lateness": lateness,
            "fsw_compute_ns": fsw_compute_ns,
            "fsw_compute": fsw_compute,
        })
        timing_path.write_text(json.dumps(timing, indent=2) + "\n", encoding="utf-8")
    return telemetry_hash


def main():
    args = options()
    masks = (args.pacer_affinity_mask, args.sim_affinity_mask, args.fsw_affinity_mask,
             args.fsw_main_affinity_mask, args.fsw_guidance_affinity_mask)
    if args.repeat < 1 or args.deadline_ns < 1 or any(value is not None and value < 1 for value in masks) \
            or args.guidance_max_iterations is not None and args.guidance_max_iterations < 1:
        raise ValueError("repeat and deadline must be positive")
    if args.fsw_main_affinity_mask is not None and args.fsw_guidance_affinity_mask is not None \
            and (args.fsw_main_affinity_mask & args.fsw_guidance_affinity_mask \
                 or args.fsw_affinity_mask is None \
                 or args.fsw_main_affinity_mask & ~args.fsw_affinity_mask \
                 or args.fsw_guidance_affinity_mask & ~args.fsw_affinity_mask):
        raise ValueError("invalid flight computer affinity topology")
    configure_process(None, args.high_priority, args.pacer_affinity_mask)
    values = scenario_values(args.scenario)
    hashes = [run_once(args, values, index) for index in range(args.repeat)]
    if len(set(hashes)) != 1:
        raise RuntimeError("deterministic replay hash mismatch")
    print(hashes[0])


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise
