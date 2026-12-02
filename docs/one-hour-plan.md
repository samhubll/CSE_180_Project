# One-hour closeout checkpoint

User-requested timebox: **2026-12-02 12:28:44–13:28:44 UTC**.
This is a bounded checkpoint toward finishing, not permission to mark failing
or untested final acceptance complete. Original requirements remain.

| UTC window | Work | Observable checkpoint |
| --- | --- | --- |
|12:28–12:38 | Finish heading-budget build; close offline localization review. | Actual build/test exits; at most one justified new localization candidate, or explicit lack of support. |
|12:38–12:58 | Fresh-world short transit/view/home tests. | Actual required views, home/stopped/restoration, native pose guard; retain failures, no second run after a first failure. |
|12:58–13:13 | Ordinary added-person demonstration with real detector/Search/RViz. | Distinct-image confirmation, exact-source depth/TF, marker display and observed outcome; no invented positive. |
|13:13–13:28 | Freeze reviewable setup and commands; run acceptance audit; push completed units. | Honest current tracker, measured results, exact blockers and next commands. Full execution starts only if its prerequisites actually pass. |

Stop open-ended parameter tuning. An unsuccessful candidate is retained and
does not consume the time reserved for the person demonstration and handoff.
Root owns all Gazebo motion/world changes. Independent code/evidence preparation
continues in parallel. All simulation-facing nodes use simulated time.

At timebox start, full missions are0/2; current short integration is unqualified.
The latest trial failed12/16 and its native XY guard. Two long full missions,
remaining faults/coverage, actual final PDF, whole-workspace ZIP/extraction build
and strict acceptance remain required for final completion. Existing passing
builds or a successful short demo cannot replace them.

Observed checkpoints will be appended here as the hour proceeds.
