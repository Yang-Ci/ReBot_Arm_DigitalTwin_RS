# reBot B601-RS

The [model repository](https://github.com/Yang-Ci/reBot_Arm_description/tree/5fab472592feef003388ba0cb098b778276b48e4) provides the development tools, tests, CAD sources and optional grippers. This directory contains the runtime assets for this digital twin. No network access is required to load them.

| Purpose | File |
| --- | --- |
| Kinematics and web | [reBot_Arm_RS.urdf](RS/urdf/reBot_Arm_RS.urdf) |
| Arm only | [rs_arm.xml](RS/mjcf/rs_arm.xml) |
| Grasp simulation | [rs_grasp_scene.xml](RS/mjcf/rs_grasp_scene.xml) |
| Shared wrist calibration | [wrist_cameras.json](Camera/config/wrist_cameras.json) |

The RS twin starts without a wrist camera. Press `C` in the MuJoCo viewer to cycle through D405, D435i, Gemini 2, UVC32 and no camera. The housing, mount, contacts and optical pose switch together. The bare arm XML has no wrist camera. The grasp scene keeps the overhead view.

Keep `RS/` and `Camera/` together. To refresh the model, copy the updated arm and camera runtime files from the same source revision. Keep the relative paths intact. Rebuild `rebotarm_description` for ROS 2 and restart the web server to refresh its mesh cache.

[Arm guide](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/RS/README.md) · [Camera guide](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/Camera/README.md) · [Sources](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/source.json)
