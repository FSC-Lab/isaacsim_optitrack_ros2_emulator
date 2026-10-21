# isaacsim_optitrack_ros2_emulator

Stands in for the OptiTrack processor in Isaac Sim runs. For every body in `body_list`, the
node `/isaacsim_mocap_emulator` subscribes to `/<body>/state/pose`, `/<body>/state/twist_inertial`
and `/<body>/state/twist` (published by Pegasus). It publishes `fsc_autopilot_ros2_msgs/Mocap`
on `/<body>/mocap` at `frequency` Hz, with:

- header stamp = the Isaac pose stamp, frame `map`;
- linear velocity in the inertial frame, angular rate in the body frame.

A body is published only after its first pose arrives. `position_noise_std`,
`velocity_noise_std` and `noise_seed` add zero-mean Gaussian noise to every sample.

    ros2 launch isaacsim_optitrack_ros2_emulator emulator_launch.py bodies:="uav_0 obj_0"

## Fault injection

Use these parameters to test how the flight stack handles a failing mocap feed. One fault runs
at a time, on one body, and you start it at runtime by setting `fault_type`.

| parameter | default | meaning |
|---|---|---|
| `fault_body` | `uav_0` | the body the fault acts on; must be in `body_list` |
| `fault_type` | `none` | `stop`, `freeze` or `jump` starts a fault; `none` ends one at once |
| `fault_duration_s` | `1.0` | length [s], >= 0; `0` = exactly one sample (the body's next publish) |
| `fault_offset_m` | `[0.18, 0.0, 0.0]` | jump: added to the position, world frame [m] |
| `fault_yaw_deg` | `110.0` | jump: rotation about world +z [deg], applied as `q <- Rz(yaw) * q` |

- **stop**: nothing is published for the body.
- **freeze**: every sample republishes the last message published for the body before the
  fault began. The pose is bit-identical, the twist is zero, and the header stamp is the
  emulator's `now()`, so stamps stay fresh. This is what the real OptiTrack processor did when
  Motive lost a body. No noise is added.
- **jump**: the normal sample, with the offset and the yaw rotation applied; noise as usual.

Other bodies are not affected.

Every set of `fault_type` to `stop`, `freeze` or `jump` starts a fault, even with an unchanged
value; a fault already running is replaced. The fault begins at the moment of the set (wall
clock) and lasts `fault_duration_s`. The other `fault_*` values are read once the whole
set_parameters call has been applied, so you can set them before, or in the same call in any
order. They are then fixed for that fault.

A fault ends by itself after its duration (`fault_type` keeps its value), or as soon as
`fault_type` is set to `none`. Every start and end is logged at WARN with the body, type,
duration and the number of samples affected.

Invalid values are refused with a reason. Values must have the declared type: write `2.0`,
not `2`, and `"[0.3, 0.0, 0.0]"` with every element a float.

```bash
ros2 param set /isaacsim_mocap_emulator fault_type freeze    # freeze uav_0 for fault_duration_s
ros2 param set /isaacsim_mocap_emulator fault_type none      # end it now

# body, duration and type in one call (value types: 3 = double, 4 = string, 8 = double array)
ros2 service call /isaacsim_mocap_emulator/set_parameters rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: fault_body, value: {type: 4, string_value: uav_0}},
                 {name: fault_duration_s, value: {type: 3, double_value: 2.0}},
                 {name: fault_type, value: {type: 4, string_value: freeze}}]}"
```

`ros2 param set` takes about a second to start up. When a test needs the fault to begin at a
known instant, send the SetParameters request from a node that is already running.
