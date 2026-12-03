# Rebuild the measured validation relay

`depth_relay.cpp` and `CMakeLists.txt` are byte-exact copies of the actual
standalone build inputs in `/tmp/cse180-final-fault-prep-20261202`. This relay
forwards the original serialized depth payload to `/validation/f3/depth_image`;
it does not create detections, map points or robot commands. Current measured
ELF SHA256 is `d069ad1b71ad8d011e10b5cdfd60a241de1a75db00676da46e3c6a90b52c4cde`.
The frozen v3 F3 packet remains unchanged; these additional source files do not
modify its pins or the production source identity.

Future isolated reproduction (not executed by this persistence step):

```bash
source scripts/ros-env.bash
cmake -S docs/validation-tools/f3-depth-relay -B /tmp/NEW_F3_RELAY_BUILD
cmake --build /tmp/NEW_F3_RELAY_BUILD --target depth_relay -j1
/tmp/NEW_F3_RELAY_BUILD/depth_relay --self-test
sha256sum /tmp/NEW_F3_RELAY_BUILD/depth_relay
```

A new build must receive its own actual binary hash; do not assume path/compiler
changes reproduce the historical ELF byte-for-byte. No rebuild, self-test, ROS
initialization or live behavior check was performed here. The measured relay's
existing pure/live evidence remains separately scoped. Existing README and
frozen helper sources were left unchanged.
