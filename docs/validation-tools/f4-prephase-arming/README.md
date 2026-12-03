# F4 prephase arming helper

`arming.bash` is byte-identical to the frozen F4-v3 helper. It defines a Bash
function and sends no request until called. Robot-side collectors and Search
remain C++; Bash only coordinates their existing parameter services.

The F4 runner must require actual bounded `use_sim_time=true` replies from BOTH
`/f4_prephase_probe` and `/search` **before** taking the detector-log offset for
six new positive sources. A successful response establishes that the constructed
executor serves callbacks. It does not prove camera/depth delivery, matched
positive images or TF rejection. Existing requirements for six new positive
sources, two actual matched prephase positives and all later F4 predicates remain.
Missing/false/untyped replies or timeout abort; no blind extra wait is added.

The function saves the actual command, exit, stdout/stderr and hashes. Source it
from the reviewed runner, with a new evidence directory and no competing nodes:

```bash
source docs/validation-tools/f4-prephase-arming/arming.bash
arm_f4_parameter_executor "$run" /f4_prephase_probe prephase-probe
arm_f4_parameter_executor "$run" /search search
# Only after BOTH return successfully: take the new detector-log offset.
```

The full frozen runner derivative is
`/tmp/cse180-depth10-F4-armed-prephase-v3-static-20261203`.
`frozen-v3-runner.diff` preserves its exact minimal patch against v2, including
runtime input hashing of this helper. Its original private paths are retained
for review; applying the diff does not execute or approve a live case. Root must
bind fresh actual fixture, visible-positive, stationary and health evidence and
verify previous owners closed before running it. Original failed attempts remain.

Run the offline checks from the repository:

```bash
ruby docs/validation-tools/f4-prephase-arming/mock-tests.rb
```

The checks replace `timeout` with a shell function that supplies four controlled
replies. They verify both true replies precede the offset, and false, timeout or
untyped replies prevent it. No actual ROS/timeout process or simulation command
runs. `mock-test-results-20261203.json` records the observed mock run; it is not
live parameter, historical-TF, mission or coverage evidence. Real ROS commands
belong in the configured Linux/Docker environment described in `SETUP.md`.
