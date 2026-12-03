# Closed basic fault tests at source a956

All four controlled cases passed independent closed review at source
`a956b5b745fc4079ee8ecf06d872eee29fac03e8632177790c157c422a8de31a`.
The batch exited0. Each case retained an explicitly incomplete fault mission,
independent action/stop evidence, two actual seven-parameter readbacks and a
separate completed8/8-view/home recovery. These tests support **F5 and F7**;
they do not prove full missions, positive-input fault behavior or complete F6.

| Case | Actual fault result | Selected Navigate terminal | Independent zero-odometry span | Recovery wall time | Home XY / yaw error |
|---|---|---|---:|---:|---:|
| Service cancellation |cancelled,0/8,13.955s|CANCELED|15.840sim s|260.051s|0.074129m /0.055039rad|
| SIGINT |cancelled,0/8,7.904s|CANCELED|17.856sim s|277.003s|0.051532m /0.056117rad|
| Clock interruption |failed `simulation_clock_stalled`,0/8,18.109s|CANCELED|16.992sim s|279.754s|0.072618m /0.065745rad|
| Extreme covariance |failed `invalid_or_uncertain_amcl_extreme_planar_variance`,1/8,103.052s|SUCCEEDED before injection|16.164sim s|95.856s|0.019866m /0.057636rad|

The covariance injector acquired a legitimate AMCL pose before publishing high
covariance; it supplied no initial pose, TF, truth or navigation goal. The first
view completed at1898.076sim seconds, before the first injected source at
1898.589s. No view completed after injection. Its earlier successful Navigate
is not described as an active-goal cancellation. **Positive-track epoch changes,
marker reset and incompatible-history quarantine remain untested by this batch.**

The clock case retained actual pause/unpause acknowledgements and an observed
clock gap. Its wall watchdog failed the mission without crediting a missing
view. Cancellation cases retained actual selected goal UUID transitions and
independent stopped observations; a cancellation acknowledgement alone was not
used as terminal or physical-stop proof. All four recovery runs returned to
their own recorded map homes within0.25m/0.10rad. These home residuals are not
independent Native localization-accuracy measurements.

The closed audit checked2509 selected evidence inodes for writable descriptors,
verified the guarded PID/start tokens were dead, and pinned134 concise files.
It read JSON/YAML records only, without querying any SQLite bag. Both recording
scopes per case passed NativeV2/CameraV5 checks and retained14 raw topics. Raw
source-history interruption/failure flags, zero-only UNVERIFIED labels and
silent other-action-channel limitations remain in the linked JSON. They are
not converted into a B3 or positive-person PASS.

The observed runtime was the fresh resumed world. Older a956 short missions are
source-lineage evidence, not fresh-world missions. New initialized parameters
do not repair the earlier northwest run's failed cleanup. The production route,
confidence0.5, timestamp-matched depth and image-time TF remain unchanged.

The actual batch command was:

```bash
b=/tmp/cse180-validation/20261203-amcl-lfp-fresh-basic-fault-battery-01
bash "$b/BasicBatch/run-basic4.sh" --root-reviewed-basic4 \
  /tmp/cse180-validation/20261203-a956-resumed-world-01/basic4-root-review.json \
  /tmp/cse180-validation/20261203-a956-basic4-batch-01 a956-basic4-01
```

Repeat with new output paths and a newly observed world-context review; preserve
the original failed and successful receipts. The closed extraction command was
`python3 /tmp/cse180-basic4-complete-audit-20261203/audit.py` (exit0).
[The JSON](data/basic-faults-a956-validation-20261203.json) records actual
case outcomes, original flags, closure checks, source identity and SHA256 pins.
The earlier [service-only record](fault-F7-service-a956-validation-20261203.md)
remains historical evidence of that unit's earlier review.
