# Localization depth-limit candidate

Candidate `9df914ef…` changes the Search node's default `max_depth_m` from100to
**10m** and prints the effective min/max at startup. It preserves the central50%
ROI,25-pixel/25% support, median, source timestamps,20ms matching, image-time TF,
confidence0.5,0.6m association and two-distinct-image confirmation. The generic
geometry API retains its sensor-range default for explicit validation callers.

The sensor still clips at100m. The mission coverage model remains the measured
conditional2.7–8m radial band with its separate2.611m optical near-framing bound.
The10m pixel-depth cap leaves margin around that8m plan and excludes the observed
18–19m wall. It does not extend claimed reliable recognition or coverage to10m.
No person location, expected count or map-height rule is used by this fix.

The [failed first attempt](full-attempt01-background-depth-20261203.md) provides
actual images/depth, rather than a speculative false-positive example. A separate
C++ replay used the unchanged production ROI/projection functions with only the
configured maximum changed to10m. Of the four extra-confirming observations,
one lost minimum support; the other three selected foreground depths1.749301,
1.786292and1.658685m, with independently reprojected horizontal standing-person
errors0.277,0.197and0.259m. All112previously valid standing-person box projections
in the recorded corpus retained usable support.

Replaying the bounded, prechange-admitted corpus through the original C++
TrackStore produced one confirmed track from117distinct images and one isolated
unconfirmed estimate. That residual estimate remains a limitation. This is
**offline counterfactual evidence**, not a live result or a full-mission pass.
The original source decisions and artifacts are not rewritten.

The prescribed `bash scripts/project.sh build` passed. Fresh scoped tests passed
**218 Search tests** and3detector tests, with the detector's existing one skip.
The new C++ regression demonstrates an18m background dominating a cropped-person
ROI, removal by the configured cap, unchanged25% foreground support, rejection
below minimum support and the inclusive upper-depth boundary.

Actual build/test evidence is under
`/tmp/cse180-depth-cap-comparison-20261203/`. Counterfactual C++ outputs are
`roi-cap10.json`, `source-map-cap10-counterfactual.json` and
`tracks-counterfactual.json`. Fresh live cropped-view/turning checks, current
source qualifications, fault checks and full missions remain pending. Parent
a956's9/34matrix is historical after this behavior change; it is not a current
candidate acceptance result.
