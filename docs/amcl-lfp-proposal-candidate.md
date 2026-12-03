# Broader rotation proposals with LFP: unqualified candidate

Parent8a passed its first16-view/home qualification and failed the second:
credited-image robot xy error reached0.330539m, above the unchanged0.25m
limit. Both internal missions completed/home, but only1/2 qualified. The
[closed repeated-trial record](amcl-lfp-repeated-short-validation-20261202.md)
retains the failure and the sensor-only event-grid calculation. A stronger
same-model Y pose existed far from the tight reported posterior; that trial
recorded no cloud, so missing actual support is not claimed as observed.

This candidate tests one additional setting: restore **alpha4=0.2**, the
course's default rotation-induced translation proposal spread, while keeping
LFP/range20 and every other alpha, robot, prior, C++ perception/mission rule,
confidence and acceptance gate unchanged. It combines two mechanisms that
were measured separately: broader proposals supplied support, and LFP scoring
could select a better supported stationary mode. The earlier LF/alpha4 private
experiment remains failed; this combination requires fresh live evidence.

Source identity:
`a956b5b745fc4079ee8ecf06d872eee29fac03e8632177790c157c422a8de31a`.
The prescribed automated build/check command exited0:217 Search checks passed;
detector reported3 tests with one existing skip and no failures/errors. All
six command codes were0 and identity stayed unchanged. **Overall acceptance
remains INCOMPLETE:7/34 PASS,27 not passed.**

Next are a fresh default world and two full16-view/home qualification runs.
Their raw recording adds actual particle clouds to the existing nine topics;
all original mandatory channels, source-time/depth/TF, native0.25m/0.10rad,
recording and cleanup checks remain. Broader proposal noise is a prospective
configuration experiment, not a completed localization or full-search fix.
[Build receipt](data/amcl-lfp-proposal-candidate-20261202.json).

Both actual sequential short qualifications subsequently passed on this source:
16/16 and home twice, all6 exits0, stopped cleanup, actual7parameter restoration
and complete independent source audits. Credited-image Native xy maxima were
0.058115m and0.064229m. These are scoped two-stop results in one continuing
world, not independent fresh-PF reliability. All1759 saved arrays were empty;
positive-person, E7, full route and full acceptance remain unverified. See
[the closed measurement record](amcl-lfp-proposal-repeated-short-validation-20261203.md).
