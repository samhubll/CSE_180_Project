# F3 relay process-token verification regression

The private depth-relay adaptation in frozen positive-fault packetv2 used an
undefined local `pid` inside `/proc/#{pid}/exe`, although the verified process
row was stored as `p`. The generic tracked helper's course-bridge branch did
not have this adaptation bug. Root observed the v2 attempt fail before Search;
that failed attempt is not a successful depth-loss test.

[The one-line diff](helper-pid.diff) replaces the two interpolations with
`p.fetch(:pid)`. PID/start matching, zombie refusal, executable realpath and
executable SHA256 checks remain unchanged. The actual branch is retained in
[verify-process-body.rb](verify-process-body.rb), and [the pure regression](test-verify-process.rb)
evaluates that branch with mocked process rows, paths and hashes. It reads no
real `/proc` data and sends no process, ROS or simulation commands.

```bash
ruby docs/validation-tools/f3-depth-relay/test-verify-process.rb
# Also compare the tested body to the complete private derivative:
ruby docs/validation-tools/f3-depth-relay/test-verify-process.rb \
  /tmp/cse180-depth10-positive-faults-v3-F3-only-static-20261203/F3/helpers.rb
```

Nine pure checks cover the historical NameError, valid owned relay, wrongPID,
reused start token, zombie, wrong argv, replaced actual executable, changed hash
and vanished executable. A pure pass is not live F3 acceptance.

The F3-only derivative is prepared at
`/tmp/cse180-depth10-positive-faults-v3-F3-only-static-20261203`. Its runner keeps
all v2 readiness, source/body/tool pins, criteria, conservative retirement,
existing route17, threshold/depth/time policy, fixture catalog and **existing v2
fixture ownership ledger**. It does not clone an actual ledger/model, create a
fixture, or modify v2. Only environment/draft/helper source-path bindings change
in its copied F3 runner; the complete behavior remains otherwise byte-exact.

Root must first close the failed v2 attempt and any other active case, then
revalidate the actual v2-owned fixture/defaults/current health and fresh two
NN-positive source images. Do not spawn a duplicate fixture or substitute a
new ledger. Root's reviewed future invocation uses a new output outside both
frozen packets:

```bash
bash /tmp/cse180-depth10-positive-faults-v3-F3-only-static-20261203/run-F3.sh \
  --root-reviewed-F3-v3 /ABSOLUTE/NEW/F3-result /ACTUAL/V2-LINEAGE-ROOT-REVIEW.json
```

The source-only derivative starts no motion during preparation. It requires
root review and actual unchanged positive-depth/stop/recovery evidence before
any F3 claim; production Search source remains9df.
