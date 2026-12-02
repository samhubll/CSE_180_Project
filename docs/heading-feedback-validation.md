# Bounded map-heading feedback: implementation and pending live qualification

The prior5e03 trial completed16 map-gated views, but its final successful MRTP
Spin left0.118154rad home error above0.10. The independent credited-source
position guard also failed0.292021m, with late position error about0.73m.
Fixing heading alone cannot qualify that profile. All adverse evidence remains
in[the actual trial record](rotation-translation-noise-validation.md).

The C++ controller now limits each relative MRTP Spin toπ/4rad. After every
terminal Spin outcome it publishes zero, verifies cancellation/reaping and
stopped motion, and waits for a control-pose source at or after the terminal
stamp. Existing AMCL/scan/TF freshness and readiness checks still apply. It then
recomputes the shortest map-heading error. At most8 segments share one45-wall-
second heading deadline, including startup, stopping, retries and localization
waits. An explicitly shorter configured Spin deadline also shortens that phase.
No odometry scale factor or native pose enters runtime control.

Partial turns grant no view/home credit. Actual XY/yaw, stationary dwell and
fresh source-image requirements remain unchanged. Position departures consume
the existing shared two-attempt budget. A position correction within an active
heading phase is also capped by its remaining45wall seconds; this is stricter
than the previous effective240wall Navigate allowance. Heading completion is
followed by the existing actual arrival check; the budget is cleared only when
entering a qualified view or completing home.

The prospective coupled trial uses AMCL alpha3=0.02 and alpha4=0.001, with
alpha1/2/5=0.2. Alpha3 is an exploratory intermediate between two failed profiles,
not a fitted calibration. For0.05m straight travel its translation-proposal
standard deviation is7.071mm versus1.581mm at0.001 and22.361mm at0.2. These
are formula evaluations, not measured errors. Pure-turn alpha3 contribution is
zero. The trial therefore cannot attribute any result to one isolated change.
All360 source laser rays and the existing8m/.20median/.50P90/40-support health
limits remain. Low scan residual alone does not establish accurate localization.

Actual prescribed build and scoped package checks passed at source
`2c14e39ba1361f3cefec5c702bb3bc25697ff0b9044c87e8907251e995727c67`:

```bash
bash scripts/project.sh build
# With the supplied ROS/ML overlays loaded, from /MRTP/CSE180:
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 python3 -m colcon test \
  --packages-select search detector --return-code-on-test-failure \
  --event-handlers console_direct+
```

Search reported177 checks,0 errors/failures/skips. Detector reported3 checks,
0 errors/failures and1 existing skip. Seven new focused helper tests cover
shortest signed turns, segment count, cumulative deadlines, invalid clocks/yaw,
non-restartable retry budgets and a clearly synthetic underturn example.
Formatting/new-file lint passed. An extra manual whole-controller cpplint run
retained six pre-existing findings; package configuration skips that checker.
Build stderr included CMake's`GLOB mismatch` reconfiguration notice, not a build
failure. Actual exits and compiled/deployed artifacts are retained under
`/tmp/cse180-validation/20261202-heading-feedback-intermediate-01`.

Qualification still requires two consecutive actual16-view/home runs in a
fresh ordinary world at normal physics, all recorders/restorations, independent
credited-source native XY≤0.25m/yaw≤0.10rad and review of late/home errors.
Full missions, person accuracy, coverage and final acceptance remain pending.

## Position-correction deadline fix

The[actual coupled trial](heading-feedback-intermediate-trial.md) showed that
a30.115wall position correction consumed most of the heading deadline. The
current helper pauses active heading time only for a legitimate correction to
the same stored target/home mode. It resumes on every Navigate terminal or
stop/cancel/configuration-failure path. Spin startup, stopping, retries and
localization waits remain charged; no command is available while paused.
The8-segment limit persists. Separate Navigate deadlines and a hard overall
`45 + max_attempts × (goal_timeout + 5)` bound remain,535wall seconds by default.
No failed/partial action or paused timer licenses view/home credit.

Fourteen helper tests now include bounded/idempotent pauses, overall expiry,
nonfinite/rewound clocks and command refusal while paused. Actual prescribed
build and184 search checks passed, with the same detector result, at source
`d7a069b7a8c2c703fc39720d019685d9112e17e747b225e27687180854cbdd2b`.
That source also contains the prospective12m AMCL domain; its live qualification
is separate and remains unverified until recorded. Prior45-whole-phase behavior
and its failure remain in the original trial evidence.
