# Private alpha4 comparison: predeclared criterion failed, 2026-12-02

The course-default alpha4 diagnostic passed **nine of ten predeclared sensor
checks and failed one**. Returned AMCL mean-to-sampled-LF-peak distance was
**0.176777 m**, above the declared **0.10 m** maximum. This result remains
**FAIL**. No production adoption, qualification or full-mission pass follows.

Parent source identity remained `6bafff53…`. In the existing Gazebo world the
private trial changed only AMCL alpha4 **0.001 → 0.2**, used the same fixed
+pi/2 then -pi/2 Spins, and restored **0.001**. Complete before/active/restored
readbacks confirmed all other parameters identical. The 0.2 value came from
the actual course warehouse file, not a fit to Native coordinates. Sequential
runs inherited different particle histories; this is not an isolated A/B trial.

## Declared checks and actual observations

The numerical decision file was written at 21:33:01 UTC, before either option
attempt; SHA-256:
`35223400e22faf338b7154f35599fd11bfaa148cc5b739a230e399d510f19d2a`.
Actual run: `/tmp/cse180-r20-spin-alpha4-default-option-v2-20261202/run-01`.

| Predeclared check | Actual | Result |
|---|---|---|
| Both Spin actions succeed | Accepted/succeeded; 6.980/7.249 wall s, 3.477/3.384 sim s | PASS |
| All freshness/stop gates | All six passed | PASS |
| Both tail median ≤0.20 m | Maximum 0.030 m | PASS |
| Both tail P90 ≤0.50 m | Maximum 0.060 m | PASS |
| Both tail support ≥40 | Minimum 134 | PASS |
| Returned mean-to-LF-peak XY ≤0.10 m | **0.176777 m** | **FAIL** |
| Returned mean-to-LF-peak yaw ≤0.05 rad | 0 rad | PASS |
| ≥1% particles within 0.10 m/0.05 rad of peak | 17.7645% | PASS |
| Other AMCL parameters unchanged | Full readbacks identical | PASS |
| Restore original alpha4 0.001 | Actual readback 0.001 | PASS |

Strict scan metrics used twenty actual scans in each phase's final two
simulated seconds. Baseline median/P90 was 0.180/0.210–0.240 m with support
107; after +Spin it was 0.030/0.060 m with support 134; returned tail was
0/0.030 m with support 228. Action success was followed by actual stopped
odometry and ten-sim-second tails, rather than being treated as stop proof.
All linear commands were zero; both action UUIDs and worker/source intervals
were audited. The retrospective UUID association retains the observed ±6 ms
participant-clock difference and does not relax runtime source/stop gates.

## Sealed objective, support and independent scoring

The unchanged sensor-model grid was centered on each actual AMCL mean:
±0.75 m XY at 0.025 m steps, ±0.15 rad yaw at 0.01 rad steps. The selected
cloud was the last actual cloud in each baseline/Spin-finish-to-tail window.
Its AMCL source selected the exact scan; node-now cloud headers were not
retimed to scan acquisition or tail end. Sensor results, the failed criterion
and the subsequent plateau diagnosis were sealed before Native scoring.

| Phase | Mean-to-LF-peak XY | Cloud within 0.10 m/0.05 rad | AMCL-to-Native XY | LF-peak-to-Native XY |
|---|---:|---:|---:|---:|
| Baseline | 0.176777 m | 0% | 0.135399 m | 0.056884 m |
| After +Spin | 0.176777 m | 4.3912% | 0.151005 m | 0.053542 m |
| Returned | 0.176777 m | 17.7645% | 0.156002 m | 0.065157 m |

Spatial support improved: nearest actual particle to Native changed from
0.109697 m to 0.004413 m and then 0.010380 m. The reported mean's error did
not improve over this run's baseline; its signed error changed from mainly
negative X to negative Y. The independent returned Native limit, 0.25 m,
passed, and **does not override the failed sensor criterion**.

A post-hoc sensor-only check explains part of the ambiguity without changing
that criterion. Returned LF mean/peak scores were **21.768683/22.403321 =
0.971672**. The sampled 99% and 95% peak envelopes span **0.300 m and 1.100 m
in Y**. After +Spin the mean/peak ratio was 0.968244 and the 99% Y envelope
spanned 0.675 m, reaching the declared grid boundary. These are quantized
finite-objective envelopes, not posterior uncertainty or continuous coverage.
LF and multiplicative LFP selected the same sampled peaks. Neither a broad
plateau nor improved particle occupancy retroactively changes the 0.10 m rule.

## Evidence integrity and limitations

Before SQLite access, independent guards verified recorder exit zero, exact
recording/worker PID tokens absent and no writable canonical database file
descriptor. All three captures completed naturally; driver and actions exited
zero. CameraV5 saved **322 empty images, zero boxes and zero drops**; every
PPM, source header and hash was checked. These establish no positive-person
recognition or localization reliability. Native remains independent validation
only, never initialization, parameter fitting, goals or stopping input.

The earlier option attempt failed before parameter setting or Spin because
its observer accepted a future odometry endpoint. Its failed evidence remains
preserved. V2 explicitly deferred future samples without advancing stop credit;
eleven pure temporal checks passed. It did not change production search.

The [data packet](data/amcl-alpha4-diagnostic-20261202.json) retains all ten
criteria, exact sources, sensor/criteria seals, Native postscores, readbacks,
observer audits and hashes. Analysis scripts and raw grids remain under
`/tmp/cse180-r20-spin-alpha4-v2-closed-cloud-objective-20261202`; the closed
source-only metric audit is under
`/tmp/cse180-r20-spin-analysis-20261202/alpha4-option-v2-source-only`.
The sensor/criteria seal is `799179b9…`; final manifest is `0998e697…`.

No thresholds were relaxed and no new successful mission is claimed. Any
subsequent model or configuration experiment requires its own prospective
criteria, actual restoration, closed source evidence and independent scoring.
