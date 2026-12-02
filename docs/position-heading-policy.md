# Position navigation and heading alignment

The integrated position-only navigation policy builds and passes **166 search
checks with no errors, failures or skips**. Detector results are three checks,
zero errors/failures and one existing skip. Required repeated 16-view/home
validation and live seven-parameter restoration are **pending** in this build
record; compilation does not establish navigation reliability.

The frozen source identity is
`620408873ca9020b97c85ee42b8d2a6168a1b6288c2d6632717a81c0f7a7358c`.
The [build evidence](data/position-heading-policy-build-20261202.json) records
actual return codes, source hashes, five immutable deployed-artifact snapshots
and the predeclared runtime protocol. Raw build evidence is under
`/tmp/cse180-validation/20261202-position-heading-policy-01/`.

## Why the policy separates position and heading

GoToPose reaches position, then the existing MRTP Spin aligns the view or home
heading. Scoring final heading during the position phase can compete with a
necessary lateral correction. The C++ policy now sets
`FollowPath.GoalAngleCritic.enabled=false` for position navigation. The Nav2 yaw
allowance remains 3.2 rad, while Search still applies its existing actual view
and home heading requirements after alignment.

Controller snapshots these seven parameters before changing them. Snapshot
responses must have exactly seven values with the listed types; application
and restoration require seven successful responses.

| Parameter | Type | Position-navigation value |
|---|---|---|
| `general_goal_checker.xy_goal_tolerance` | Double | `inner=min(0.10, 0.4*outer)` m |
| `general_goal_checker.yaw_goal_tolerance` | Double | 3.2 rad |
| `general_goal_checker.stateful` | Boolean | false |
| `progress_checker.required_movement_radius` | Double | inner XY tolerance |
| `FollowPath.GoalAngleCritic.threshold_to_consider` | Double | inner XY tolerance |
| `FollowPath.PathAngleCritic.threshold_to_consider` | Double | inner XY tolerance |
| `FollowPath.GoalAngleCritic.enabled` | Boolean | false |

Mission cleanup sends the original typed snapshot vector, preserving an
initially **true or false** enabled value. The snapshot, policy and restoration
events report that bool and the seven-parameter count. The policy also applies
to corrective and home position navigation; MRTP Spin handles their final
heading. It is restored during mission cleanup, rather than manually toggled
between each navigation and Spin action.

Inner XY, paired critic radii, critic weights, stopped limits 0.01 m/s and
0.02 rad/s, the StableGoalChecker's one simulated second of continuous
qualification, outer waypoint/view/home gates, action deadlines, retries,
route and source-time perception remain unchanged. This change adds the
seventh bool to the existing parameter policy. The [goal-stability
record](goal-stability.md) describes the separate continuous-stop checker and
its freshness limits.

## What was checked

Before integration, the TMP candidate passed 51 pure C++ mission tests. Its
new policy test covers ordinary, tight and pocket outer tolerances: final
heading scoring disabled, stateful false, unchanged yaw allowance, equal
inner/critic/progress radii and inner XY strictly inside the outer gate. Those
pure tests do not exercise ROS parameter services. The integrated prescribed
build compiled the Controller and passed the package checks:

```bash
CMAKE_BUILD_PARALLEL_LEVEL=2 bash scripts/project.sh build
# In the sourced CSE180 workspace environment:
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 python3 -m colcon test \
  --packages-select search detector --return-code-on-test-failure \
  --event-handlers console_direct+
python3 -m colcon test-result --test-result-base build/search/test_results --verbose
python3 -m colcon test-result --test-result-base build/detector --verbose
```

The recorded build and all three check/result exit codes are zero. Independent
source review confirmed the seven-value/type guards and exact original-value
restoration; it did not simulate malformed service responses. The saved Search
executable has SHA-256
`2248580b02561bf575030127ee28c6d57b6fb35e1191e65749baf9912d87bf12`;
the JSON pins the worker, checker library, plugin XML and discovery resource
using immutable copies rather than a future overwritten install.

## Runtime evidence remains separate

The earlier [external disabled-critic comparison](goal-angle-comparison.md),
on source `b8771260…`, completed 8/8 views plus home in 177.401337 wall seconds.
Its first navigation attempt still timed out; its second succeeded. Home error
was 0.032521295 m /0.027162578 rad, and the externally managed enabled flag
was restored to true. The runs controlled one parameter but reused world and
localization history, so they are not independent causal trials. That older
six-parameter production scope does not validate this integrated seventh-bool
snapshot/restoration path.

The new protocol requires two consecutive two-stop, 16-view/home runs after a
fresh ordinary course launch, preserving each actual localized starting pose.
Each must retain qualified source-image evidence, actual home/stopped checks,
recorder integrity and seven-parameter restoration. Both repetitions and those
restoration checks remain pending here; initially-false live restoration is
also untested. Full-route execution, person accuracy and geometric coverage
acceptance receive no pass from this packet. No active recordings were opened
or growing runtime logs hashed to prepare it.
