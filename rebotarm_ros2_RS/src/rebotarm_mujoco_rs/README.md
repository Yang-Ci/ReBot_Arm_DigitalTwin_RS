# rebotarm_mujoco_rs

ROS 2 integration for the B601-RS MuJoCo model. The required model XML and STL
meshes are tracked in [the shared RS model](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/RS/README.md), based on
`LAN-GER/reBot-B601-RS-for-mujoco_sim` revision
`1249cb6efdf393ba636056fc41df30dc6ba389aa` with the RS STEP arm, wrist cameras and
rack-and-pinion gripper. URDF and MJCF share 42 arm visuals. The upstream repository had no LICENSE file at that
revision.

Only model assets are used. This package does not import the upstream
`rebot_b601_rs_sim` algorithms, QP solver, examples, or tests. ROS integration,
scene detection, IK, and task execution are implemented in this package.

The wrapper does not open SocketCAN or send hardware commands. It subscribes to
ROS `JointState`, so the real arm continues to have a single owner: the
`reBotArmController` node.

The RS package now also includes a physics grasp environment with red, blue,
and yellow objects, overhead and switchable UVC32 / D405 / D435i / Gemini 2 wrist ROS cameras, object detections, Cartesian IK,
trajectory actions, and task recording services used by `rebotarm_agent`.

Modes:

- `kinematic`: directly synchronizes ROS joint state into MuJoCo.
- `physics` tracks sampled ROS targets with a moving reference for the six arm
  joints. The axes share a scale factor to keep each motion coordinated while
  limiting reference speed to 2.8 rad/s and acceleration to 40 rad/s².
  Inertia and damping feedforward reduce lag while PD feedback corrects tracking
  error. MuJoCo still integrates the torque-limited motors, gripper and contacts.

The web console uses the measured joints throughout mirrored TCP dragging.
In physics mode, `/<arm_namespace>/mujoco/object_states` also reports
`arm_table_contact`. Its `link` and world-frame `position` in metres identify
the strongest contact since the previous scene message. `normal_force_n` is
the mean total normal force over those physics steps, excluding objects
resting on the table. The field is `null` when the interval contains no
arm/table contact or the simulation is in kinematic mode.

`object_contacts` holds one entry per object/link or object/object pair in the
same interval. Each entry names the `object` and the other body (`link`), with
the strongest contact's `position` and the interval mean `normal_force_n`.
A block that contacts the table after at least 10 ms without support produces
a landing entry with `link: task_table`. This captures impacts between scene
messages and filters out steady resting weight. The web console marks the
landing point for 250 ms or until the next contact. Each object has a
`table_contact` flag and a `grasped` flag. The latter requires positive
outward contact on both finger slide axes in the most recent physics step.
Two taps at different times cannot register as a grasp. On release, the
last contact can appear in the same message as `grasped: false`.

The web console mirrors the measured pose, including rotation and free fall.
It shows a lift when a grasped object clears the table and its centre is
more than 2 mm above its upright resting height. Status markers expire after
500 ms without feedback. The simulation never writes a pose to attach a block.

```bash
ros2 launch rebotarm_mujoco_rs mujoco_rs.launch.py \
  arm_namespace:=rebot_arm_rs_sim simulation_mode:=physics use_viewer:=true
```

## TCP marker visibility

The red `tcp` site is an optional position marker attached to `gripper_end`.
It has no collision or dynamics role. Task IK uses its configured body and
offset independently. The marker is hidden by default, including in ROS camera
images. In the selection window, check **Show TCP marker**, or press **T** in
the MuJoCo viewer to show/hide it. The checkbox follows keyboard changes.
This changes only the marker's opacity and preserves simulation state.

Direct ROS launch supports `show_tcp_marker:=true`. To toggle it while running:

```bash
ros2 param set /rebotarm_rs_mujoco show_tcp_marker true
ros2 param set /rebotarm_rs_mujoco show_tcp_marker false
```

The viewer publishes the current setting on the transient-local
`/<arm_namespace>/mujoco/tcp_marker_visible` topic. This display option applies
to the native viewer; ROS camera images keep the marker hidden.

## Wrist camera selection

With `use_viewer:=true`, a small **MuJoCo · Wrist Camera** selection window opens
alongside the native viewer. Select no camera, UVC 32×32 · ET-S231, RealSense D405, RealSense D435i or Orbbec
Gemini 2 there, or press **C** in the MuJoCo viewer to cycle through them. The
selection window follows keyboard changes. The old 30-degree mount and camera
proxy have been removed; these assemblies reuse the RS console's upstream URDF
mount, body and color optical transforms.

The [twin loader](rebotarm_mujoco_rs/wrist_cameras.py) starts with `none`. No wrist housing or bracket is visible, camera contacts are disabled and the wrist stream is off. The overhead view remains available. To mount a camera at startup, run this command.

```bash
REBOTARM_WRIST_CAMERA_MODEL=uvc32 ./rebotarm start rs_sim
```

Direct ROS launch supports `wrist_camera_model:=d435i`. To change a running
simulation without the selection window:

```bash
ros2 param set /rebotarm_rs_mujoco wrist_camera_model uvc32
```

Switching updates camera visuals, contact hulls and the wrist RGB pose. It
preserves joint positions, targets, grasp objects and simulation time. Both ROS
image renderers receive the selected model through the transient-local
`/rebot_arm_rs_sim/mujoco/wrist_camera_model` topic, including renderers started later.
Wrist image and CameraInfo topic names remain stable across selections.

With a camera selected, the Vision panel displays the overhead and wrist streams together. The
web model follows `wrist_camera_model` from the scene messages unless the
user overrides the assembly in Layers. The wrist node renders at up to 12 Hz
at 320 × 240 when requested. Both transports share a frame and timestamp.

| Topic under `/<arm_namespace>/mujoco/wrist_rgb` | ROS type |
| --- | --- |
| `image_raw` | `sensor_msgs/msg/Image` (RGB8) |
| `image_raw/compressed` | `sensor_msgs/msg/CompressedImage` (JPEG) |
| `camera_info` | `sensor_msgs/msg/CameraInfo` |

Closing the wrist preview removes its image subscription. The overhead
detector runs independently. Use `enable_wrist_camera:=false` in a direct
launch to omit the wrist renderer entirely.

Use `enable_camera_selector:=false` (or `REBOTARM_CAMERA_SELECTOR=false`) to
hide the extra selection window; the ROS parameter and C key still work.
Headless launches do not open the selector by default. The assembly adds no mass or
joints. All variants use a 62.82° vertical field of view pending device calibration.
See [model sources and regeneration](../../../reBot_Arm_description/RS/THIRD_PARTY_MODELS.md).

The fixed overhead camera covers the full 0.50 × 0.90 m tabletop at 640 × 480,
with a 70° vertical field of view and an optical center at (0.34, 0, 0.78) m.
[YOLOE-11s segmentation](models/yolo/README.md) runs locally on the CPU using
ONNX Runtime. Synchronized RGB, depth in metres, camera intrinsics and the
optical transform provide the inputs. Only pixels inside validated masks
contribute to a grasp pose. On invalid or stale input the detector publishes
empty detections. The annotation preview uses the original image dimensions.

The launch arguments `yolo_model_path` and `yolo_confidence` default to the
bundled weights and 0.35. The equivalent environment variables are
`REBOTARM_YOLO_MODEL` and `REBOTARM_YOLO_CONFIDENCE`.

Important topics:

- `/rebot_arm_rs_sim/mujoco/object_states`
- `/rebot_arm_rs_sim/mujoco/overhead_rgb/image_raw`
- `/rebot_arm_rs_sim/mujoco/overhead_rgb/depth`
- `/rebot_arm_rs_sim/mujoco/overhead_rgb/camera_info`
- `/rebot_arm_rs_sim/mujoco/overhead_rgb/optical_transform`
- `/rebot_arm_rs_sim/mujoco/wrist_rgb/image_raw`
- `/rebot_arm_rs_sim/mujoco/wrist_rgb/image_raw/compressed`
- `/rebot_arm_rs_sim/mujoco/wrist_rgb/camera_info`
- `/rebot_arm_rs_sim/vision/color_blocks/detections`
- `/rebot_arm_rs_sim/vision/color_blocks/image/compressed`
- `/rebot_arm_rs_sim/vision/color_blocks/poses`
- `/rebot_arm_rs_sim/vision/color_blocks/target_pose`

Task endpoints:

- `/rebot_arm_rs_sim/move_to_pose_ik`
- `/rebot_arm_rs_sim/move_to_pose`
- `/rebot_arm_rs_sim/follow_joint_trajectory`

The UVC32 bracket comes from the official STEP CAD. The 32×32 mm board and
lens follow the [ET-S231 reference](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/Camera/README.md).
The barrel and components are approximate. The optical frame and vertical
simulation FOV retain their original nominal values. Calibrate real devices separately.
