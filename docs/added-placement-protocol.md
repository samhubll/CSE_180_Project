# Added placements and second home: protocol v2

This protocol is declared **before any added-placement or second-start full
run**. The full default-world success check remains separate. E1–E4 then
share one complete five-person search from a legitimately reached second
starting pose. This combines conditions and reduces repeated route execution;
it is not three independent isolated trials or a reliability estimate.

The original [scenario catalog](validation-protocol-archive/scenarios-isolated-v1.json)
and [matrix](validation-protocol-archive/acceptance-requirements-isolated-v1.json)
are archived byte for byte, with hashes in the
[transition record](validation-protocol-archive/protocol-v2-transition.json).
Their isolated variants are **UNRUN**. No failed required run has been
reclassified, no gate removed, and no production input or validator changed.

The active [catalog](scenarios.json) adds `added-combined-second-start` with
all three unchanged validation fixtures and the two defaults: five truth
models. Known positions remain exclusively validation/scoring data. The
production route, detector, recovery and stopping behavior do not receive
their identities, coordinates or count.

Before executing the combined full mission:

1. Preserve the separate default full result and actual recorded map home.
2. Spawn all three catalog fixtures using the existing independent helper:
   `bash scripts/scenario-fixture.sh --spawn added-combined-second-start`.
   Retain native fixture poses, model identity and nonpenetration/placement
   checks. A service acknowledgment alone is insufficient.
3. Use MRTP/Nav2 to travel to a different legitimate pose. Measure separation
   from the default run's **actual recorded home**; it must be at least 1 m.
   Stop prior action/teleop ownership. Do not teleport or truth-initialize AMCL.
4. Start fresh search tracks/markers and a full compiled-route mission. Record
   the actual second localized home before movement; retain fresh source-time
   perception, view evidence, final list, duration and cleanup.

Score the **entire five-person estimate list** against the five truth models:

```bash
source scripts/ros-env.bash
"$CSE180_WS/install/search/lib/search/score_mission" \
  /absolute/combined/result.json docs/scenarios.json \
  added-combined-second-start /absolute/combined/score.json
```

No estimate filtering, truth-subset scoring, hidden count target or relabeling
of an old single-person score is permitted. All five must match one-to-one
within **0.5 m**, with at least **two distinct source images** per confirmed
track and **zero extra tracks**. Every required route view must complete;
recorded-home return must pass **0.25 m xy /0.10 rad yaw**, with actual stopped
motion and cleanup. A failed combined run stays failed.

Keep individual observed evidence for all added fixtures. The ordinary person
needs an actual planned-view **full-body source image**; the weak placement
also needs an actual source image. Verify both placements independently.
The partial fixture must show **the full head and contiguous upper
torso while the shelf hides part of the lower body**; identify the actual
occluding shelf. A fully hidden, fully unobscured, intersecting or unverified
fixture is a setup failure requiring correction and a new declared run.
Geometry visibility alone cannot satisfy these observations.

The final matrix points E1–E4 to this shared scenario. Each gate record must
say that it shares the same full mission. E1–E3 include the full five-person
score plus their individual placement/visibility evidence. E4 includes the
actual first/second homes, measured separation and complete return evidence.
Passing one placement or finding only the two defaults cannot pass the combined
score. Default-world, obstacle, close-pair, failure, coverage, GUI, report and
archive gates remain independently required.

Afterward remove the owned combined fixtures and verify the restored world.
The isolated v1 variants can still be executed as additional experiments, but
no claim that those separate runs occurred follows from the combined run.
