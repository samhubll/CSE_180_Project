# Current contract, motion and marker checks

Current source9df has two independently closed/qualified16-view traces. The
[measured record](depth10-live-validation-20261203.md) retains original full
scorer failures, losses and qualification scope. No full-mission pass follows.

A4 uses the actual C++90-wall-second live contract records. Both report all six
metrics true: map, actual `/amcl_pose`, advancing clock, registered camera,
map/odom/base/optical TF and project simulated time. Both match current source
and node parameters; the continuing world's parent launch context remainsa956.

B2 combines the current C++ core checks for distinct-image confirmation,
duplicate handling, inclusive0.6m association and track clearing with actual
raw marker snapshots. Trial01 recorded186snapshots and173ID0ADDmessages at172
publish stamps, with no invalid markers. Every complete snapshot starts with
DELETEALL; the confirmed-ID snapshot follows it. This clears retained client
state before applying current tracks. The earlier actual RViz extras were
absent in the current observed display.

Two new independent C++ reliable/transient-local subscribers then joined the
same active Search publisher during the first fault-recovery mission. Their
constructors/subscriptions came from the pinned HistoryV2 collector; each used
simulated time and sent no goals or points. The first instance retired before
the second began. They received18and5valid snapshots respectively, each with
DELETEALL and the same finite map ID0. This passes the declared **markers-only
late-subscriber subset**. The broader History outcomes remain exactly0/PASS and
1/non-PASS; the second includes3missing-depth decisions. They are not promoted
to A4/B3 success. An earlier attempt's second subscriber joined after Search
retired and saw0snapshots; that unsuccessful attempt is retained too.

B3 is supported separately by the two closed motion traces, not those marker
observers. The C++90-wall cohorts measured116/115processed images at
1.999965/2.000000Hz in source simulated time. Across715/708saved arrays,
arrival-age median was0.318s in each, P95was0.399/0.396s and maxima0.456/0.465s.
Maximum actual admitted-decision age was0.417/0.498s, within the5s decision limit
and8s/160-frame bounded depth history. All224actual admitted points matched real
NN/sourceRGB, exact-time depth, the C++10m ROI/projection and image-time TF;
139admissions had independently observed motion within50ms. No latest-TF point
or unmatched actual admission was found in these traces. Seven other positive
trial01 boxes were explicitly fence-rejected during return.

The original History fields `all_inputs_available=false`,
`production_no_fake_points_verified=false` and
`b3_acceptance_gate_pass_claimed=false` remain unchanged. Production corroboration
is the separate closed224-admission check, bounded to the actual observed
traces. Rawloss5+4 prevents a complete delivery-continuity claim. Positive
injected historical-TF/depth loss and localization-epoch faults remain separate
pending requirements; this record cannot establish behavior for untested cases.

[Data/paths/original flags](data/depth10-contract-motion-markers-20261203.json)
include the actual marker onset, observer receipts and per-trace source metrics.
Final full-workload measurement and the fresh conjunctive suite are pending.

The actual interim evaluator command

```bash
bash scripts/acceptance.sh --full --evaluate-only \
  --output-dir /tmp/cse180-depth10-current-build-receipt-view-20261203/acceptance-after-motion-markers
```

exited1:11/34PASS,23required gates not passed, OVERALL INCOMPLETE. It checks
existing evidence; it is not a fresh build or the final complete acceptance run.
An independent read-only review confirmed the bounded claims and corrected the
record metadata to the actual `default-world` scenario before this evaluation.
