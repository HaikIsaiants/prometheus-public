# Benchmark results

The results below are from a local run in July 2026.

## System

- Lenovo 83FD
- Intel Core i9-14900HX
- 24 cores and 32 logical processors
- Windows 11
- Python 3.12.10

## Monte Carlo

The campaign ran 50,000 process-separated simulator and flight-computer trajectories with 24 workers, seed `43004`, a 2% injected-fault probability, two deterministic replays, and 2,000 bootstrap samples.

| Measurement | Result |
| --- | ---: |
| Touchdowns | 49,962 / 50,000 (99.924%) |
| Landings within 2 m | 49,881 / 50,000 (99.762%) |
| All recorded landing constraints | 49,462 / 50,000 (98.924%) |
| Position RMSE | 0.081781 m |
| Position RMSE bootstrap 95% interval | 0.081655 to 0.081918 m |
| Attitude RMSE | 0.114389 deg |
| Attitude RMSE bootstrap 95% interval | 0.114031 to 0.114726 deg |
| Median horizontal error | 0.102864 m |
| 95th-percentile horizontal error | 0.311287 m |
| Median touchdown speed | 1.225594 m/s |
| Median tilt | 0.212564 deg |
| Median fuel reserve | 62.4607% |
| Injected-fault trajectories | 990 |
| Replay hashes | 2 of 2 matched |

The within-2-metre Wilson 95% interval was 99.7153% to 99.8011%. The all-constraint landing Wilson 95% interval was 98.8297% to 99.0107%.

## C++ real-time run

Four simulator and flight-computer pairs ran concurrently at 200 Hz. Each completed one powered-descent mission, with a minimum simulated duration of 21.86 seconds. Each timing series contains 17,488 samples and uses 5 ms as the reference interval. Miss counts, means, and extrema use every sample; percentiles use a deterministic 8,192-sample reservoir.

| Series | Misses | Mean | p50 | p95 | p99 | Maximum |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Flight-loop compute | 0 | 0.417800 ms | 0.388550 ms | 0.602760 ms | 0.773045 ms | 1.966500 ms |
| External control path | 10 | 0.730605 ms | 0.663850 ms | 1.092880 ms | 2.685768 ms | 11.539800 ms |
| Scheduled release | 41 | 0.789122 ms | 0.669250 ms | 1.561135 ms | 3.195608 ms | 24.593700 ms |
| Release lateness | 18 | 0.058518 ms | 0.000500 ms | 0.144860 ms | 1.725924 ms | 23.964500 ms |

The run completed 1,692 guidance jobs with no recorded guidance overruns or dropped jobs. All four instances reached touchdown and produced identical telemetry hashes.

## Rust flight core

A later run used the same powered-descent scenario with the Rust flight core and the C++/Rust comparison executable. The comparison executable evaluates flight mode, guidance fallback, latched faults, and actuator commands from both cores for every update.

Both runs used four concurrent simulator and flight-computer pairs at 200 Hz. Each recorded 17,488 control updates, all four instances reached touchdown, and every instance produced telemetry hash `a9b9bc2133d085b0`. The comparison run completed without a decision mismatch.

| Flight computer | Compute misses | Mean | p50 | p95 | p99 | Maximum |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Rust | 0 | 0.415786 ms | 0.397300 ms | 0.660790 ms | 0.708209 ms | 1.112100 ms |
| C++/Rust comparison | 0 | 0.401036 ms | 0.395100 ms | 0.644445 ms | 0.695454 ms | 1.116100 ms |

The complete timing series and provenance hashes are in [rust-realtime.json](rust-realtime.json).

## Automated checks

The recorded C++ build ran 83 automated tests with zero failures and zero skipped tests. The fault campaign covers three scenarios: navigation degradation, partial thrust loss, and actuator and guidance degradation.

The original Monte Carlo and C++ values are in [results.json](results.json).
