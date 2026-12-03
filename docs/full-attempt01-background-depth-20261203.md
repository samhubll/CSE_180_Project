# First full-route attempt: cropped-person background depth

The first full-route attempt at source `a956b5b7…` was cancelled after
**47/592views**,1169.707active wall seconds and874.107simulated seconds. It is
not a completed warehouse mission. One confirmed track matched the standing
person with approximately0.131m horizontal error. Two confirmed extras were
near(-14.67,4.21,3.97) and(-14.90,6.00,4.05). The unvisited walking person was
unmatched; that is not a completed-route recognition result.

![Actual source RGB from an extra-track observation](assets/full-attempt01-background-depth-20261203.png)

The first saved source image shows a real nearby person whose upper body is
cropped. Its predicted box center is approximately(205.33,76.35), size107.63×152.61.
The clipped central ROI is[178,38)to[233,115), leaving the thin foreground person
largely outside that region. With the old0.3–100m sensor-range filter,4014/4235
pixels were valid and their median was **18.105127m** on the far wall. Image-time
projection correctly turned that wrong surface depth into the wrong map point.
This is background contamination; the class detection itself is not established
as a neural-network hallucination.

The four actual observations that confirmed the two extras had matched depth
at exactly their source timestamps and original C++ medians around17.98–18.88m.
Their confidence scores were0.5647,0.5116,0.5761and0.6288. Exact-source TF,
calibration, RGB and detection joins were independently replayed from the closed
recording. Timestamp correctness and thousands of valid pixels do not establish
that a box median belongs to the person.

Cancellation and independent post-terminal stopped odometry passed. The worker
was reaped, cancellation responses arrived and actual readback verified all
seven restored parameters. Search exited1; the full capture aggregate exited12
because the route and representative1800s cohort were incomplete. These remain
failed/partial, despite clean capture shutdown. There were120saved positive RGB
arrays and122real boxes; those are not122visually labelled false positives.

The original offline guard rejected JSON `null` for a retired owner where it
expected `false`. A separate analyzer copy accepts an explicit null only while
also independently checking exact PID/start retirement, actual final exit,
zero survivors and no writable evidence descriptors. Original receipts and the
original frozen guard are preserved. Copied FILE-zstd decompression and SQLite
analysis started only after those closure checks.

The [data packet](data/full-attempt01-background-depth-20261203.json) retains
actual outcomes, C++ scoring, selected source/ROI records, raw replay values and
SHA256 references. Known people are used only for validation. The stopped world
remains available for a general range-filter regression; production never uses
the validation people or their count to decide motion or stopping.
