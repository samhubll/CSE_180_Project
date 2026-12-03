# Search perception transport baselines

Two stationary real C++ Search runs closed normally on source `9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82`.
They used simulated time, `mission_mode:=perception`, confidence 0.5 and the
unchanged source-time depth/TF checks. They issued no navigation mission.

| Baseline | Requested wall time | Logged depth-buffer occupancies | Last processed-image count | Observations / confirmed |
|---|---:|---|---:|---:|
| Search + eight header-reference readers | 30s | 41,80,80,81,80,81 | 58 | 0 / 0 |
| Search alone, without header-reference readers | 25s | 44,80,80,80 | 39 | 0 / 0 |

These are periodic **retained buffer counts**, not Search callback counts or
proof that every image arrived. No per-source callback-receipt counters were
recorded. Retention stabilized at 80–81 depth frames in these two perception workloads. They do not reproduce the earlier mission
recovery receive-loss condition or isolate its cause.

The 30s run's actual parameter dump exited 0 and read back simulated time,
perception mode, confidence 0.5, depth 0.3–10m, matching tolerance 0.020s and maximum
source age 5s. The mission-only `source_identity` parameter is absent in perception
mode; compiled-source context is preserved separately. The 25s run has the same
saved launch arguments and matching startup depth/timing values, without a
separate parameter dump. Startup cumulative `depth_header_or_age` rejections
remain 2 and 3 respectively; the first run also retains one
`stale_future_or_clock_not_ready` rejection.

The concurrent header readers observed these independently recomputed common
source windows:

| Topic | Common-window union | BE5 /BE50 | R5 /R50 | Maximum gap BE /reliable |
|---|---:|---:|---:|---:|
| Depth | 293 | 291/293 (99.3174%) | 293/293 | 0.300 / 0.102sim s |
| RGB | 281 | 280/281 (99.6441%) | 281/281 | 0.201 / 0.102sim s |

Both source windows are clipped to the latest first source and earliest last
source across all four readers. The raw probe's full-window union is a different
denominator; complete source arrays are preserved for recomputation. Its actual
wall duration was 30.001125s. Header readers share a lightweight generic process;
their callback receipts are not Search receipts. The observed union is not a
complete publisher ground truth. This small comparison provides no causal
explanation of Search behavior and no mission-workload QoS efficacy claim.

Independent closure first verified 9 and 6 exact owned PID/start tokens retired,
owner/driver/Search exits 0, zero survivors, and no writable descriptors across
21 and 15 selected inodes. Only then were commands, logs and measurements read or
hashed. The two closed trees, their owner receipts, original header-probe
C++/ELF/build receipts and predeclared criterion are preserved under ignored
`setup-logs/transport-baselines-20261203/`; every selected source and copy SHA
matches. No active world, detector, fault or staging evidence was included.

[Exact commands, rates, ages, parameter tuple, closure receipts and copy manifest](data/depth10-search-perception-transport-baselines-20261203.json)
retain the limitations. These baselines establish no person-detection
reliability, mission completion, E7, coverage or whole-project acceptance.
