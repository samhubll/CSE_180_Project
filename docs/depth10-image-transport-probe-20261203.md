# Closed image-header transport comparison

Source context `9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82`. The stationary probe completed
30.003028 wall seconds with actual probe/owner exits 0, zero survivors,
4 exact PID/start tokens retired and zero writable FDs across 13 selected inodes.
Closure was checked before reading measurement JSON/hashes; no active Search
comparison, camera stream or SQL was inspected by this review.

**All four readers saw the same common-window sources. No reliable-delivery**
**advantage was observed, and this comparison alone does not justify a Search**
**QoS change or establish its failure cause.**

The predeclared R50 criterion was>=99% of the common-window observed union,
>=9 simulated source Hz, maximum header gap<=.21 simulated seconds, and zero
malformed headers/wrong frames/overflow. R50 met that criterion on both topics.
BE5, BE50 and R5 had the same observed common-window delivery; their numerical
results are comparisons, not post-hoc general reliability certification.

| Stream | Profile | Raw distinct | Common sources /union | Sim Hz | Wall Hz | Max gap sim s | Age median/p95/max sim s |
|---|---|---:|---:|---:|---:|---:|---:|
| depth | BE5 | 267 | 267/267 | 10.000 | 8.899 | 0.102 | 0.018/0.030/0.048 |
| depth | BE50 | 267 | 267/267 | 10.000 | 8.899 | 0.102 | 0.018/0.030/0.048 |
| depth | R5 | 268 | 267/267 | 10.000 | 8.933 | 0.102 | 0.018/0.030/0.141 |
| depth | R50 | 268 | 267/267 | 10.000 | 8.933 | 0.102 | 0.018/0.030/0.141 |
| RGB | BE5 | 264 | 264/264 | 10.000 | 8.799 | 0.102 | 0.018/0.030/0.039 |
| RGB | BE50 | 264 | 264/264 | 10.000 | 8.799 | 0.102 | 0.018/0.030/0.039 |
| RGB | R5 | 265 | 264/264 | 10.000 | 8.833 | 0.102 | 0.018/0.030/0.129 |
| RGB | R50 | 265 | 264/264 | 10.000 | 8.833 | 0.102 | 0.018/0.030/0.129 |

Every observed subscription had the requested actual QoS and one matched
publisher. The sole RGB/depth bridge publishers offered RELIABLE/VOLATILE.
All profiles recorded zero malformed/wrong-frame/overflow, duplicate and
reordered sources. Raw count differences of one source occurred outside the
shared window; they are endpoint-window skew, not evidence of better delivery.

The denominator is the union of sources observed by any reader, clipped to
max(first source) through min(last source) across all four readers. It is 267
depth sources and 264 RGB sources. This union is not complete publisher truth:
a source missed by every reader would be absent. Source-span Hz measures the
received source interval; wall Hz includes discovery/startup. Raw rates and
ages are retained unrounded in [the JSON](data/depth10-image-transport-probe-20261203.json).

The C++ validation node uses eight generic serialized subscriptions (two image
topics × BE5/BE50/R5/R50), parses only the CDR Header prefix, and makes no typed
image deserialization or application pixel copies. It issues no navigation,
pose, detection or motion commands. It is a lightweight standalone receiver;
it does **not** reproduce Search’s typed-image deserialization, controller work,
executor scheduling or source-history population. This does not explain the
failed Search recovery or prove that any QoS profile improves Search. No
person/recognition reliability, full mission, E7 or overall acceptance follows.

Reproduction source, CMake, actual standalone build receipt, original
predeclared criterion, pre-ROS checks and the header-only raw snapshot are in
[image-transport-probe](validation-tools/image-transport-probe/README.md).
The build exited 0; 11 pre-ROS-only checks passed. No production source, runtime
state, acceptance ledger or Git change was made by this review.
