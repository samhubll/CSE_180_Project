# Alpha4 candidate: failed, not adopted

The declared one-field `alpha4:0.001` trial on source
`06284cad86348ff62c78e28615c2f5504ac0d9989ca44d680953108ff2ce9571`
failed after **8/16 views**, `achieved_pose_gate_failed`, in 205.75375656 wall
seconds. Search reported stopped and all cleanup fields true. The second
repetition was not run because the first required trial failed.

At the final tight-stop gate XY error was 0.038220903 m, inside 0.05 m,
but yaw error 0.189173532 rad exceeded 10 degrees. This does not prove that
alpha4 caused the failure or improved localization. The retained AMCL
particle history also prevents a fresh-start causal comparison.

The prescribed build passed: 143 search checks and 3 detector checks,
with no failures and the detector's existing one skip. Actual terminal files,
configuration, protocol and hashes are pinned in the
[evidence JSON](data/alpha4-candidate-terminal-20261202.json).
The alpha4 change is not adopted. A separate Spin braking correction must
retain all view/home gates and receive new live validation.
