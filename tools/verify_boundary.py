import pathlib
import sys


def main():
    root = pathlib.Path(sys.argv[1])
    forbidden = ("prometheus/sim", "hdf5", "VehicleState", "TelemetrySample", "Scenario")
    for directory in ("fsw", "navigation", "flight", "guidance"):
        for path in (root / directory).rglob("*"):
            if path.suffix in {".cpp", ".hpp", ".h", ".rs"}:
                text = path.read_text(encoding="utf-8")
                for token in forbidden:
                    if token in text:
                        raise RuntimeError(f"flight computer truth boundary violation: {path} contains {token}")
    cmake = (root / "CMakeLists.txt").read_text(encoding="utf-8")
    expected = "target_link_libraries(prometheus_fsw PRIVATE prometheus_navigation prometheus_flight prometheus_protocol)"
    if expected not in cmake:
        raise RuntimeError("flight computer target has an invalid dependency graph")
    navigation_link = "target_link_libraries(prometheus_navigation PUBLIC Eigen3::Eigen prometheus_protocol)"
    if navigation_link not in cmake:
        raise RuntimeError("navigation target has an invalid dependency graph")
    flight_link = "target_link_libraries(prometheus_flight PUBLIC Eigen3::Eigen prometheus_protocol prometheus_guidance_model osqpstatic)"
    if flight_link not in cmake or "target_link_libraries(prometheus_flight PUBLIC prometheus_simulation" in cmake:
        raise RuntimeError("flight target has an invalid dependency graph")
    print("flight computer truth boundary verified")


if __name__ == "__main__":
    main()
