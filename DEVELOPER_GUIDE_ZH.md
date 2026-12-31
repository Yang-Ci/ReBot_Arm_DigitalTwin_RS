# reBot Arm B601-RS 完整开发者手册

## 1. 适用范围与安全边界

本工程同时包含网页、ROS 2、RS 真机驱动、MuJoCo、视觉和抓取 Agent。仿真与真机使用
不同命名空间：仿真默认 `/rebot_arm_rs_sim`，真机默认 `/rebot_arm_rs`。

真机操作前必须满足：急停可触达、机械臂工作空间无人、CAN 连接稳定、机械零位已标定、
负载已确认。第一次验证请降低网页 `vlim`，并一次只移动一个关节。`set_zero` 会修改电机
零点，不是普通“回零”按钮，只有机械结构确实放在标定姿态时才能执行。

## 2. 支持环境

- Ubuntu 24.04 + ROS 2 Jazzy（当前主要验证环境）；
- Ubuntu 22.04 + ROS 2 Humble（脚本支持，需自行完成真机回归）；
- Python 3.12 或 3.10；
- Node.js 18 及以上；
- RS 真机使用 SocketCAN `can0`，比特率 1 Mbps；
- 浏览器建议 Chrome/Chromium 或 Firefox 的当前稳定版。

## 3. 工程结构

```text
reBot_Arm_DigitalTwin_RS/
├── README.md                         # 快速开始和入口索引
├── DEVELOPER_GUIDE_ZH.md             # 本开发手册
├── DM_RS_COMPARISON_ZH.md            # DM/RS 模式、速度与优化对比
├── DATA_FLOW_RS_ZH.md                # RS 端到端数据流
├── setup.sh                          # 安装系统依赖并构建工作区
├── rebotarm                           # 统一启动/检查入口
├── requirements-rs-hardware.txt      # RS SDK Python 依赖
├── requirements-rs-mujoco.txt        # MuJoCo/Agent Python 依赖
├── scripts/
│   ├── setup_rs_workspace.sh         # 检查本地 SDK 与模型、colcon 构建
│   ├── rs_env.sh                     # 统一加载 ROS、venv、workspace
│   ├── start_rs_sim.sh               # Fake Driver + MuJoCo + Agent + rosbridge
│   ├── start_rs_hardware.sh          # 真机独占、安全替换旧实例
│   ├── start_rs_dual.sh              # 真机/仿真双命名空间开发
│   └── start_rs_text_agent.sh        # 自然语言 Agent HTTP 服务
├── reBot_Arm_description/RS/          # 默认整臂、抓取场景、URDF 和网格
├── reBot_Arm_description/Camera/      # 选装腕部相机的共享资源
├── rebotarm_ros2_RS/
│   ├── src/rebotarmcontroller/        # 真机驱动、状态机、动作、Fake Driver
│   ├── src/rebotarm_msgs/             # 自定义 msg/srv/action
│   ├── src/rebotarm_description/      # 安装共享模型并转换 ROS 网格路径
│   ├── src/rebotarm_bringup/          # 配置、launch、RViz
│   ├── src/rebotarm_mujoco_rs/        # RS MuJoCo 同步、场景、相机和任务
│   ├── src/rebotarm_agent/            # MCP 抓取工具与文本 Agent
│   ├── src/rebotarm_moveit_config/    # MoveIt 配置
│   └── third_party/                   # 随主仓库提交的控制 SDK
└── reBotArm_simulator-RS/             # Three.js 网页、rosbridge 客户端与代理服务器
    ├── public/js/tcp-kinematics.js    # 正运动学、解析雅可比和 TCP 逆解
    ├── public/js/tcp-gizmo.js         # 末端坐标系、轴向平移和旋转环
    ├── public/js/rebot-sim.js         # 渲染、拖拽、示教、事件分发
    └── public/js/ros/                 # ROS 消息、控制目标与反馈
```

## 4. 一键安装

```bash
cd /home/robot/reBot_Arm_DigitalTwin_RS
./setup.sh --check        # 只检查，不改系统
./setup.sh --yes          # 安装缺失依赖并构建
./rebotarm doctor         # 安装后的复查
```

控制 SDK、MuJoCo 的 XML 和网格都由主仓库跟踪。安装脚本检查这些本地文件，保留已有的网页 `.env`。

1. 检查 Ubuntu、Python、Node.js、SocketCAN 工具和 ROS 2；
2. 缺少 ROS 软件源时安装官方 `ros2-apt-source`；
3. 安装 ROS desktop、rosbridge、MoveIt、构建工具和 `can-utils`；
4. 创建 `rebotarm_ros2_RS/.venv`；
5. 检查控制 SDK 和 MuJoCo 模型文件；
6. 通过 rosdep 安装包依赖并执行 `colcon build --symlink-install`；
7. 创建网页 `.env`（仅当不存在），检查 Node 环境。

仅重建 ROS 工作区可运行：

```bash
./scripts/setup_rs_workspace.sh
```

`setup_rs_workspace.sh` 是 `setup.sh` 调用的下层构建脚本。它假定 ROS 2 已经安装好，只负责：

- 创建 `rebotarm_ros2_RS/.venv` 并安装 RS 真机、MuJoCo 和 Agent 的 Python 依赖；
- 检查本地控制 SDK 和 MuJoCo 模型；
- 执行 rosdep 和 `colcon build --symlink-install`。

新机器应优先运行根目录的 `./setup.sh --yes`，因为它还会安装 ROS、Node、SocketCAN 等
系统依赖。只有系统依赖已经齐全，需要重新生成/构建 ROS 工作区时，才直接运行
`setup_rs_workspace.sh`。

修改 Python 包以后通常只需：

```bash
source scripts/rs_env.sh
cd rebotarm_ros2_RS
colcon build --symlink-install
```

## 5. 启动仿真

一条命令启动 Fake Driver、MuJoCo 窗口、物体场景、相机、检测、MCP Agent 和 rosbridge：

```bash
./rebotarm start rs_sim
```

另开终端启动网页：

```bash
./rebotarm start web
```

打开 `http://localhost:3002`，选择 `/rebot_arm_rs_sim`。

常用仿真变量：

```bash
# 无图形窗口，适合自动测试
REBOTARM_MUJOCO_VIEWER=false ./rebotarm start rs_sim

# 只验证状态同步，不验证动力学
REBOTARM_MUJOCO_MODE=kinematic ./rebotarm start rs_sim

# 不启动 MCP Agent
REBOTARM_START_AGENT=false ./rebotarm start rs_sim

# 清理陈旧仿真进程再启动
./rebotarm start rs_sim --force
```

`physics` 是默认模式。它验证重力、接触和抓取；`kinematic` 直接跟随关节位置，不能用于
判断控制增益、抓取力或碰撞稳定性。

## 6. 启动真机

### 6.1 配置 SocketCAN

确认 USB-CAN 设备已识别后：

```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details link show can0
candump can0
```

`candump` 用于只读观察总线；确认有帧后按 `Ctrl+C` 退出。若接口进入 `BUS-OFF`，先检查
两端终端电阻、波特率、接地和供电，不要靠重复重启控制器掩盖硬件问题。

### 6.2 启动控制器

```bash
cd /home/robot/reBot_Arm_DigitalTwin_RS
REBOTARM_RS_HARDWARE_CONFIRM=I_UNDERSTAND_RS_WILL_MOVE \
  ./rebotarm start rs
```

另开终端运行网页，然后选择 `/rebot_arm_rs`：

```bash
./rebotarm start web
```

真机控制器必须用 `Ctrl+C` 结束。若误用 `Ctrl+Z`，再次运行同一启动命令会恢复旧进程、
请求安全退出、清理僵尸 Fast DDS 共享内存，再启动新实例。默认允许旧实例 35 秒完成回零；
可通过 `REBOTARM_REPLACE_TIMEOUT` 修改。脚本只清理确认属于旧控制器的资源，不会批量
终止无关 ROS 进程。

## 7. 真机操作顺序

推荐顺序：

1. 启动驱动，检查网页状态为已连接、无电机错误；
2. 先用 0.2–0.4 rad/s 小范围测试各关节方向；
3. 再启用关节滑块或 TCP 拖拽；
4. 重力补偿前托住可能下坠的负载；
5. 退出时点击安全回零，再失能；也可勾选断开连接时回零再失能；
6. 最后用 `Ctrl+C` 终止驱动。

点击失能时，如果机械臂不在零点附近，控制器会先进入 `SAFE_HOMING`。回零验证失败时
电机保持使能，并向网页返回失败，避免机械臂在非零姿态突然掉落。

## 8. 统一命令行

```bash
./rebotarm doctor
./rebotarm start web
./rebotarm start rs_sim [--force]
REBOTARM_RS_HARDWARE_CONFIRM=I_UNDERSTAND_RS_WILL_MOVE ./rebotarm start rs
./rebotarm status
./rebotarm stop
```

`stop` 只停止由 `start web` 登记的后台进程。前台仿真和真机进程使用其终端中的
`Ctrl+C` 安全结束；尤其不要对真机直接 `kill -9`，除非正常安全退出已经失败。

### `start_rs_dual.sh` 的用途

这是开发调试工具，会在同一个 ROS Domain 中同时启动：

- RS 真机驱动，命名空间 `/rebot_arm_rs`；
- RS Fake Driver，命名空间 `/rebot_arm_rs_sim`；
- 一个 rosbridge，默认端口 9090。

它用于对比同一网页/ROS 客户端在真机和 Fake Driver 上的接口、方向和状态差异。它不会
启动网页服务器，也不会启动完整 MuJoCo 动力学、视觉或 Agent，因此不能替代
`./rebotarm start rs_sim`。普通真机操作不需要使用 dual；同时连真机时仍要求硬件确认变量，
并且必须在网页中确认选中的命名空间，避免把测试命令发到真机。

## 9. ROS 接口

以下用真机命名空间 `/rebot_arm_rs` 表示；仿真时替换为 `/rebot_arm_rs_sim`。

### 9.1 状态话题

| 话题 | 类型 | 内容 |
|---|---|---|
| `/rebot_arm_rs/joint_states` | `sensor_msgs/msg/JointState` | 六轴和两个手指的统一状态 |
| `/rebot_arm_rs/joints/<name>/state` | `rebotarm_msgs/msg/JointMotorState` | 单电机位置、速度、力矩、状态码 |
| `/rebot_arm_rs/gripper/state` | `JointMotorState` | 夹爪电机原始角度状态 |
| `/rebot_arm_rs/control_target` | `JointState` | 最终控制目标 |
| `/rebot_arm_rs/control_reference` | `JointState` | 在线平滑参考；`effort` 携带参考加速度 |
| `/rebot_arm_rs/arm_status` | `rebotarm_msgs/msg/ArmStatus` | 模式、使能、状态机和错误码，TRANSIENT_LOCAL |

### 9.2 低层命令

```text
/rebot_arm_rs/joints/<joint1..joint6>/cmd/mit      rebotarm_msgs/msg/JointMitCmd
/rebot_arm_rs/joints/<joint1..joint6>/cmd/pos_vel  rebotarm_msgs/msg/JointPosVelCmd
/rebot_arm_rs/gripper/cmd/mit                       rebotarm_msgs/msg/JointMitCmd
/rebot_arm_rs/gripper/cmd/pos_vel                   rebotarm_msgs/msg/JointPosVelCmd
```

网页真机模式默认使用 MIT。需要自行发布时，先检查 `arm_status.state_machine`；不要在
`GRAVITY_COMP`、`SAFE_HOMING` 或运行中轨迹上强行抢占。

### 9.3 服务

```text
/rebot_arm_rs/enable
/rebot_arm_rs/disable
/rebot_arm_rs/safe_home
/rebot_arm_rs/set_zero
/rebot_arm_rs/gravity_compensation/start
/rebot_arm_rs/gravity_compensation/stop
/rebot_arm_rs/gravity_compensation/status
/rebot_arm_rs/move_to_pose_ik
/rebot_arm_rs/gripper/set
/rebot_arm_rs/gripper/open
/rebot_arm_rs/gripper/close
```

示例：

```bash
source scripts/rs_env.sh
ros2 service call /rebot_arm_rs/gravity_compensation/status std_srvs/srv/Trigger '{}'
ros2 service call /rebot_arm_rs/safe_home std_srvs/srv/Trigger '{}'
```

### 9.4 动作

```text
/rebot_arm_rs/follow_joint_trajectory  control_msgs/action/FollowJointTrajectory
/rebot_arm_rs/gripper/command          control_msgs/action/GripperCommand
/rebot_arm_rs/move_to_pose             rebotarm_msgs/action/MoveToPose
```

真机 `FollowJointTrajectory` 的普通轨迹按 0.60 rad/s 校时，完整示教回放用
`header.frame_id = rebotarm_teaching_replay` 标识，按 1.20 rad/s 校时。
[轨迹模块](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/trajectory_profiles.py)
批量计算共享路点速度和每段的速度峰值，只延长超速段。真机和仿真通过 `timed_references`
分别以 100 Hz 和 60 Hz 取样。真机动作结束时检查位置和速度，超时返回
`GOAL_TOLERANCE_VIOLATED`。测试取消与超时可从 [动作回调测试](rebotarm_ros2_RS/src/rebotarmcontroller/test/test_trajectory_action.py) 入手。

[真机助手](DATA_FLOW_RS_ZH.md#24-本地助手的单次真机动作)单独使用 `/rebot_arm_rs/assistant/follow_joint_trajectory` 和 `/rebot_arm_rs/assistant/heartbeat`。只在真机控制器上注册，不能用普通轨迹接口替代。网页开关约束当前助手会话，不限制其他 ROS 客户端。

## 10. MuJoCo 与 Agent 接口

```text
/rebot_arm_rs_sim/mujoco/joint_states
/rebot_arm_rs_sim/mujoco/object_states
/rebot_arm_rs_sim/mujoco/wrist_camera_model
/rebot_arm_rs_sim/mujoco/wrist_rgb/image_raw
/rebot_arm_rs_sim/mujoco/wrist_rgb/image_raw/compressed
/rebot_arm_rs_sim/mujoco/wrist_rgb/camera_info
/rebot_arm_rs_sim/mujoco/overhead_rgb/image_raw
/rebot_arm_rs_sim/mujoco/overhead_rgb/depth
/rebot_arm_rs_sim/mujoco/overhead_rgb/camera_info
/rebot_arm_rs_sim/mujoco/overhead_rgb/optical_transform
/rebot_arm_rs_sim/vision/color_blocks/detections
/rebot_arm_rs_sim/vision/color_blocks/image/compressed
/rebot_arm_rs_sim/vision/color_blocks/poses
/rebot_arm_rs_sim/vision/color_blocks/target_pose
/rebot_arm_rs_sim/mujoco/reset
/rebot_arm_rs_sim/mujoco/record/start
/rebot_arm_rs_sim/mujoco/record/stop
/rebot_arm_rs_sim/mujoco/record/replay
/rebot_arm_rs_sim/mujoco/record/clear
```

### YOLOE 视觉抓取

[固定相机](reBot_Arm_description/RS/mjcf/rs_grasp_scene.xml) 的位置与视场角和 [reBot_RS_Sim](https://github.com/Yang-Ci/reBot_RS_Sim) 一致。光轴沿基座 −Z，相机右方沿 +X，图像下方沿 −Y。输出为 640 × 480 的 `rgb8` 和 `32FC1` 光轴深度（米）。使用同帧 `CameraInfo.K` 和 `TransformStamped` 将像素从光学坐标系变换到 `base_link`。四路时间戳严格匹配。绘制预览时保留完整相机视野。

[推理模块](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/yolo_rgbd.py) 用 ONNX Runtime CPU 加载[三类视觉提示已固定的模型](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/models/yolo/README.md)。先根据深度统一桌面平面的颜色，减少收纳区边框对分割的干扰。对 RGB 上下各补 80 像素，执行分割和 NMS，再将掩码还原到原图。缺少类别时可在原图上再推理一次，对有倾角的低分候选先局部旋转，按原像素坐标采样掩码，仍须通过相同的置信度门槛。只有顶部高度、可见面积及尺寸通过检查的物体才输出。中心和偏航角来自顶面像素反投影，物体高度和夹持尺寸取自三类已知几何参数。

`detections` 为 `std_msgs/String` 编码的 JSON。检查 `source=yolo-rgbd`、`status=ok`、采集时刻 `stamp_ms` 和发布时帧龄 `age_sec`。每项包含 `color`、`confidence`、`box`（原图像素）、`x/y/z`（基座系米）、`grasp_yaw_rad` 和标称平面尺寸 `width_m/height_m`。等待图像、过期、加载或推理失败时发布空列表。抓取前首次识别和复核的帧龄上限为 1.5 秒，复核帧必须在移至观察位后采集。详见[用户手册](USER_MANUAL_ZH.md#72-视觉抓取流程)。

相机覆盖整张桌面。与参考方案相同，抓取候选中心限制在基座系 `0.14 ≤ x ≤ 0.60 m`、`|y| ≤ 0.42 m`、水平半径不超过 0.54 m 的范围内。运动前还需通过 IK 求解。圆柱的取放俯仰角都为 65°，以便底面平稳落桌。放置后网页在观察位重新检测目标，检查水平误差不超过 20 mm、高度误差不超过 3 mm。

可通过启动参数 `yolo_model_path`、`yolo_confidence` 或环境变量 `REBOTARM_YOLO_MODEL`、`REBOTARM_YOLO_CONFIDENCE` 指定兼容模型与阈值（默认 0.35）。通用 COCO 权重的类别和张量布局不适用。以下命令在本地验证模型、相机和抓取保护逻辑。

```bash
./rebotarm doctor
source scripts/rs_env.sh
MUJOCO_GL=egl python -m pytest -q rebotarm_ros2_RS/src/rebotarm_mujoco_rs/test/test_yolo_rgbd.py rebotarm_ros2_RS/src/rebotarm_agent/test
node --test reBotArm_simulator-RS/scripts/ros-namespaces.test.js
```

### MCP 与自然语言网页

仿真的 MCP 服务默认监听 `http://127.0.0.1:8081/mcp`。保持仿真和网页运行，在第三个终端启动文字助手。

```bash
./rebotarm setup local         # 可选，提前下载并校验本地模型
./rebotarm start agent local   # 由助手管理本地 Qwen，默认使用 CPU
```

打开[控制台](http://localhost:3002)的「工具 → AI 助手」。发送「检测桌面的色块」检验 MCP 快捷指令，再发送「把红色方块悬在桌面上方」验证模型和抓取。展开回复下方的耗时行，检查 `via=llm`、`target.source=yolo-rgbd`、`grasped` 和 `verified_lift_m`。夹持后点击「视觉 → 放置物体」完成复位。

本地 Qwen 用受限输出选择颜色、检测或停止。云端通过 Chat Completions 选择视觉工具。两条路径都校验目标颜色，由 MCP 规划运动并读取物理反馈。若要使用云端，在第三个终端配置 `DEEPSEEK_API_KEY` 后改用 `./rebotarm start agent cloud`，或用 `./rebotarm start agent both` 同时提供两种方式。双模式下点击标题下的模型名切换。密钥仅配置在运行助手的主机上。

`GET http://127.0.0.1:8082/health` 返回 `default_provider` 和 `providers`。聊天响应包含 `provider`、`model` 和 `timing`。分开统计模型延迟与端到端延迟时，先按 `timing.model_calls` 区分快捷指令与模型调用。详见 [Agent 说明](rebotarm_ros2_RS/src/rebotarm_agent/README.md)。

### 单独复测模型和聊天区

已缓存 Qwen 后，可在加载 ROS 环境的终端运行以下测试。这个测试只进行本机推理，不连接 MCP。端口冲突时可额外指定 `REBOTARM_LOCAL_PORT`。

```bash
source scripts/rs_env.sh
REBOTARM_TEST_LOCAL_QWEN=1 python -m pytest -q rebotarm_ros2_RS/src/rebotarm_agent/test/test_local_qwen.py
```

安装了 Python Playwright 和 Chromium 的开发环境也可以运行 `python3 reBotArm_simulator-RS/scripts/check-chat-ui.py`。脚本加载本地网页文件，使用模拟响应检查模型切换、中文输入、重复提交、历史滚动和窄屏布局。它不启动 ROS、模型或机器人。

真机助手可在没有 CAN 和实体设备的环境中复测。网页测试加载仓库中的 URDF，拦截 HTTP 请求，用内存 WebSocket 模拟回传。传输测试只在独立的测试命名空间中使用进程内 rosbridge 和虚拟执行器。

```bash
source scripts/rs_env.sh
node --test reBotArm_simulator-RS/scripts/{arm-commands,tcp-kinematics}.test.js
python3 -m pytest -q rebotarm_ros2_RS/src/rebotarmcontroller/test/test_assistant_{motion,transport}.py
python3 reBotArm_simulator-RS/scripts/check-arm-chat-ui.py
```

## 11. 关键参数与修改位置

### 真机控制

文件：`rebotarm_ros2_RS/src/rebotarm_bringup/config/rebotarm_hardware.yaml`

```yaml
rate: 125
control:
  arm_control_mode: mit
  mit_kp: [80, 150, 150, 50, 50, 50]
  mit_kd: [5, 10, 10, 5, 4, 4]
  stream_acceleration_limit: 4.0
  stream_jerk_limit: 30.0
  stream_natural_frequency: 8.0
gravity_compensation:
  kp: 2.0
  kd: 1.0
```

真机启动脚本另外设置 `joint_state_rate=60 Hz` 和
`hardware_feedback_poll_rate=20 Hz`。后者才是同步读取 RobStride 电机参数并刷新缓存的
频率；125 Hz MIT 实时循环从缓存取测量角计算重力前馈，不允许在实时路径里同步查询 CAN。
可分别用 `REBOTARM_JOINT_STATE_RATE`、`REBOTARM_HARDWARE_FEEDBACK_POLL_RATE` 临时覆盖。

先记录 `/control_target`、`/control_reference` 和 `/joint_states`，再改增益。一次只改一组
参数，并记录负载、关节、速度、电流/温度和结果。网页动画滞后不应该通过提高 MIT 增益解决。

### 网页

- 命令频率、反馈滤波、滑块阻尼：
  `reBotArm_simulator-RS/public/js/ros/rebot-ros-ui.js`
- 运动学计算见 [tcp-kinematics.js](reBotArm_simulator-RS/public/js/tcp-kinematics.js)。
  从 URDF 关节树提取基座到末端的固定变换，`forward` 求世界坐标，`step` 根据目标计算六轴角度。
  两者都可以试算任意姿态，不会移动画面中的机械臂或发送 ROS 命令。
- [tcp-gizmo.js](reBotArm_simulator-RS/public/js/tcp-gizmo.js) 把基座轴或工具轴投影到屏幕，在按下时固定该轴的世界方向。中心圆点只控制位置。箭头锁定目标姿态，圆环锁定目标位置，二者都用角速度雅可比和四元数误差求解。
  圆环模式会拒绝让模型 TCP 偏离旋转中心超过 1 mm 且继续增大偏差的试算结果。这个阈值只约束网页逆解，不能用来推断真机定位精度。
- 交互与渲染见 [rebot-sim.js](reBotArm_simulator-RS/public/js/rebot-sim.js)。
  `advanceDrag` 负责应用本次更新的最终角度，松手时 `commitTcpDragTarget` 单独确认六轴终点。
  拖拽用 `gripper_end` 原点，抓取用其局部坐标 `(-0.04, 0, 0)` m，与仿真任务服务器一致。
- 默认 UI 数值：`reBotArm_simulator-RS/public/index.html`
- 服务器端模型参数：`reBotArm_simulator-RS/server.js`

### 更新 RS 模型

关节与惯量数据来自 [Yang-Ci/reBot_Arm_description 的 RS 目录](https://github.com/Yang-Ci/reBot_Arm_description/tree/f0243460beaf7a76298ef412d61f00a3df15d520/RS)。
[共享配置](reBot_Arm_description/RS/config/rs_model.json) 保存关节、连杆惯量与九种材质。[STEP 清单](reBot_Arm_description/RS/config/rs_step.json) 记录零件归属、网格和夹爪传动比。[URDF 导出器](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tools/sync_rs_urdf.py) 和 [MJCF 导出器](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tools/sync_rs_mjcf.py) 读取同一份数据，各自可以从零生成。网页和 SDK 直接读取生成的 URDF。ROS 2 的 [rebotarm_description](rebotarm_ros2_RS/src/rebotarm_description/CMakeLists.txt) 在安装时转换网格路径。

从仓库根目录执行。只调整颜色、质量或限位时，修改共享配置并重导出即可。导入上游的实测数据时，在第一条 Python 命令后加 `--urdf /path/to/reBot_Arm_RS.urdf`。若连杆原点或姿态改变，请同时传入下一节的 STEP 文件，重新计算网格的局部坐标。

开发工具和模型测试集中在 [reBot_Arm_description](https://github.com/Yang-Ci/reBot_Arm_description)。下面的 `MODELS` 指向与数字孪生仓库并列的完整模型仓库。只运行仿真时，项目已包含所需模型。修改模型后，同步 `RS/` 和 `Camera/` 的运行文件再构建 ROS 工作区。

```bash
git clone https://github.com/Yang-Ci/reBot_Arm_description.git ../reBot_Arm_description  # 首次获取
MODELS=../reBot_Arm_description
```

```bash
python3 "$MODELS/tools/build_rs_finishes.py"
python3 "$MODELS/tools/build_rs_finishes.py" --check
python3 -m pytest -q "$MODELS/tests"
(cd rebotarm_ros2_RS/src/rebotarm_mujoco_rs && python3 -m pytest -q test/test_kinematics.py)
./scripts/setup_rs_workspace.sh
```

仅检查一种导出格式时，运行 `sync_rs_urdf.py --check` 或 `sync_rs_mjcf.py --check`。保留的 `sync_rs_urdf.py 上游文件路径` 命令只更新共享机构数据和 URDF。同步两个导出文件请使用上方统一入口。生成后的 XML 可以直接加载，后续修改应落在对应的配置或生成工具中。

### 零件分色与装饰片

机械臂 URDF 和 MJCF 引用同一个 `meshes/visual/` 目录。日常运行直接读取已生成的文件，只有更新 CAD 时才需要 Open CASCADE。

![按 STEP 装配分色的 B601-RS](docs/images/rs-step.png)

```mermaid
flowchart TD
    S[官方 STEP] --> A[零件与装配位姿]
    U[官方 URDF] --> M[共享机构参数与材质]
    M -->|零位坐标| L[连杆局部三角面]
    A --> L
    L --> V[42 个分色 STL]
    L --> H[492 个凸包]
    A --> G[齿距、啮合相位和传动比]
    M --> D[共享模型数据]
    G --> D
    D --> R[URDF 导出器]
    D --> J[MJCF 导出器]
    V -->|显示与 40 个精细碰撞面| R
    V -->|显示| J
    H -->|独立接触| J
    R --> W[网页、SDK、RViz 与 MoveIt]
    J --> P[MuJoCo 整臂与抓取场景]
```

| 环节 | 实现与核对方法 |
|---|---|
| 输入 | [官方 B601-RS v1.0 STEP](https://github.com/Seeed-Projects/reBot-DevArm/blob/ca8fa17e5e8b2581dcf0c4d31f8ef95064e66f13/hardware/reBot_B601_RS/reBot_B601_RS_v1.0_20260625.step) 的文件名与 SHA-256 记录在 [rs_step.json](reBot_Arm_description/RS/config/rs_step.json)。`instances` 统计零件实例，`solids` 统计各网格包含的实体，同一零件可以包含多个实体。 |
| 读取装配 | [step_reader.py](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tools/step_reader.py) 递归累积 XCAF 实例变换，同一零件定义只剖分一次。电机盲孔若缺失锥底三角面，用 CAD 锥顶和已有孔缘补面。 |
| 归属与上色 | [rs_geometry.py](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tools/rs_geometry.py) 将 STEP 的 X、Y、Z 映射到 ROS 的 −X、Z、Y，再按 URDF 零位转入局部坐标。STEP 只含通用金属色，`FINISH`、装配分组和零件名决定材质归属，`rs_model.json` 中的 `materials` 提供 RGBA 与 MuJoCo 表面参数。对有多个实体的饰板和滑块，按封闭体积区分主体和嵌件。 |
| 复核 | 263 个实例生成 42 个显示网格和 492 个碰撞网格，其中底座与六段连杆占 379 个，夹爪占 113 个。底板 `1-BASE-PLATE` 为黑色，8 片 `2-CD` 使用独立银色并保留车纹。远处的细纹可能出现摩尔纹。两块根级腕板归入 `link4`。 |
| 输出 | [统一入口](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tools/build_rs_finishes.py) 同步 `step_*.stl`、碰撞 XML、STEP 清单和两种模型描述。[相机转换](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tools/build_wrist_cameras.py) 单独写入 [wrist](reBot_Arm_description/Camera/mjcf/) 引用文件、相机碰撞和切换配置。 |

在仓库根目录运行。下面的版本组合在 Python 3.13 下验证过。下载同一提交的整机文件，将 `STEP` 指向本地路径。替换 CAD 后，核对装配树名称、零位轴线、夹爪运动及碰撞分片。更换清单后重启网页服务。

```bash
python3 -m pip install cadquery-ocp-novtk==8.0.1.1.0 numpy scipy
STEP=/path/to/reBot_B601_RS_v1.0_20260625.step
python3 "$MODELS"/tools/build_rs_finishes.py "$STEP"
python3 "$MODELS"/tools/build_rs_finishes.py "$STEP" --check
python3 -m unittest discover -s "$MODELS"/tests -p "test_rs_model_*.py"
```

#### 整臂碰撞与机构复核

| 原模型，每段连杆使用一个凸包 | 当前模型，按 STEP 零件拆分凸包 |
|---|---|
| ![原模型填满腕部和连杆之间的凹处](docs/images/rs-contacts-before.png) | ![分片后保留腕部间隙与底板安装槽](docs/images/rs-contacts-after.png) |

图中只显示 MuJoCo 第 3 组碰撞几何，颜色区分连杆。重点观察青色上臂和橙色腕部限位块之间的间隙。[分片脚本](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tools/contact_geometry.py) 沿底板安装槽、J1 法兰、J2 电机及插座台阶、腕部输出轴切分，保留两侧独立支架和 J1 轴套下方的六根螺栓。折叠零位下，J2 电机与腕部限位块的最小间距约 0.793 mm，与 STEP 三角面测量一致。

独立模型与抓取场景共用 [rs_arm.xml](reBot_Arm_description/RS/mjcf/rs_arm.xml) 的接触配置。除了 MuJoCo 默认的父子过滤，显式排除仅涉及底座与 J1 的装配面、两根联动夹指之间的内部接触。原场景屏蔽的 `link2/link5` 和 `link3/link5` 现可正常检测。连杆惯量、控制参数与关节行程保持不变。

**碰撞细节**

肩部支架的沉头槽、J2 侧板开孔、前臂折弯和腕部定子孔都按实际轮廓分片。插头可进入定子孔，夹爪掌座可接近肩部轴承座。J2 两侧各四颗螺钉和 J5 输出法兰的六颗螺钉单独参与接触。底座外壁的凸台与加强筋、J1 主轴台阶和腕板内侧轴座分别切分。J1 定子板下段轴孔按 36 个扇区切分，电机输出端的中心孔沿网格内缘分片。J1 左侧板的六颗外露螺钉可以与相机支架接触。J2 至 J4 插头的台阶和腕部电机端面的三处凹槽均单独处理，避免凸包跨过间隙。没有增加整对连杆的屏蔽。

![紫色为 D405 机身及支架的碰撞体，青蓝色为夹指，橙色为硅胶垫](docs/images/rs-wrist-contacts.png)

[数字孪生加载器](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/wrist_cameras.py)在内存中预留一个 `wrist_rgb` 视角，默认状态为 `none`，不显示相机，也不启用腕部相机碰撞和图像发布。直接打开本体和抓取 XML 均不加载腕部相机。腕部相机的碰撞体由 [相机生成脚本](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tools/build_wrist_cameras.py) 从对应 URDF 的安装网格和机身网格生成。支架按夹座、斜臂、托架和两侧导轨分片，D405 夹座按弧形底面和侧耳分层。D435i 和 Gemini 2 的共用夹座在台阶处分层。UVC32 的板、镜筒内芯与玻璃独立建模。按 `C` 切换时只有所选型号参与碰撞。相机没有额外质量或惯量。[ET-S231 外观、镜片与支架紧固件](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/Camera/README.md) 中的新增细节只用于显示，未加入碰撞体。

| 腕部装配 | 启用的碰撞体 | 与运动夹指组件的最小距离 |
|---|---:|---:|
| D405 | 25 | 4.33 mm |
| D435i | 38 | 4.40 mm |
| Gemini 2 | 38 | 4.40 mm |
| UVC32 | 19 | 4.39 mm |

距离按两指总开口 0 至 100 mm、每 1 mm 一次，用 `mj_geomDistance` 直接求取，包含夹指安装板。另用场景中的方块逐个接触相机凸包，检查切换后隐藏型号是否仍会产生接触。

**复测方法**

[扫描脚本](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tools/check_rs_contacts.py) 使用 FCL 检查 STEP 与相机显示网格的三角面相交情况，逐对比较 MuJoCo 的非正接触距离。每个姿态中每对只计一次。默认只查 15 对非相邻连杆。`--tools` 额外检查夹爪与机械臂的 20 对组合、四款相机分别与底座至 `link5` 的 24 对组合。为使四款相机使用完全相同的姿态，离线脚本临时启用全部相机碰撞体，按几何体名称单独计数。FCL 仅用于离线复核。

```bash
python3 -m pip install mujoco numpy python-fcl
python3 "$MODELS"/tools/check_rs_contacts.py --seed 523 --samples 7500 --tools
python3 "$MODELS"/tools/check_rs_contacts.py --seed 991 --samples 2500 --tools
python3 "$MODELS"/tools/check_rs_contacts.py --seed 2026 --samples 2500 --tools
python3 "$MODELS"/tools/check_rs_contacts.py --seed 601 --samples 10000 --tools
python3 "$MODELS"/tools/check_rs_contacts.py --seed 1227016 --samples 10000 --tools
```

| 原两批 5,000 组姿态的 75,000 次连杆对检查 | 首次拆分前 | 首次拆分后 | 当前模型 |
|---|---:|---:|---:|
| 三角面相交，MuJoCo 未报接触 | 186 | 0 | 0 |
| MuJoCo 报接触，三角面未相交 | 168 | 5 | 0 |
| `link2/link5` 检出的 184 次表面相交 | 0 | 184 | 184 |

| 四批共 22,500 组姿态 | 对比次数 | 两边均检出 | 多报 | 漏检 |
|---|---:|---:|---:|---:|
| 底座及六段连杆 | 337,500 | 6,432 | 0 | 0 |
| 掌座和双指对机械臂 | 450,000 | 3,455 | 0 | 0 |
| 四款相机对机械臂 | 540,000 | 4,451 | 0 | 0 |

前四批共比较 1,327,500 次。第五批使用种子 `1227016`，另取 10,000 组姿态复核 [J3 卡箍](docs/RS_GRIPPER_MAPPING_ZH.md#底板与-j3-卡箍的临界接触)。按 STEP 圆角细分耳片后，原来影响整臂判断的一处提前接触已消除。第五批 590,000 次对比中，两种方法均检出 6,832 次，仅凸包检出 11 次，仅三角面相交 0 次。剩余差异涉及的 10 个姿态都还有其他部件相交。

五批样本都用于模型调整或回归，结果只反映这些静态样本。三角面检查不覆盖完全包容、连续运动、环境碰撞或制造误差。扫描姿态可能穿过机械臂或桌面，不能用作真机目标。

**六轴校正与碰撞复核**　J1 已移到底板孔组中心，J2 原点、`link1` 质心和网格局部坐标随之换算。J2 至 J6 的轴线按 STEP 复核，URDF 与 MJCF 共用[同一套关节参数](reBot_Arm_description/RS/config/rs_model.json)。上表记录校正并细分碰撞体后的结果。[轴线测试](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tests/test_rs_joint_frames.py)还会检查转子是否绕电机中心旋转。旧版偏心对 TCP 和接触判断的影响见[模型与真机问题核对单](docs/RS_GRIPPER_MAPPING_ZH.md#j1-旋转轴心偏差)。

#### DM 与 RS 的夹爪坐标

[DM URDF](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/reBot_Arm_description/DM/urdf/reBot_Arm_DM.urdf#L366-L472) 的两指沿同一个 Y 轴，右指通过 `mimic=-1` 反向。[RS URDF](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/reBot_Arm_description/RS/urdf/reBot_Arm_RS.urdf#L611-L781) 的两指都沿各自局部 +Z 轴走 0–50 mm。变换到手掌坐标，左指沿 −Y，右指沿 +Y。两者从闭合到张开的总行程都是 100 mm，不能照搬关节符号。

在 RS 的 STEP 中，齿条跨过掌心，齿条中点与所属滑块位于相反侧。左右指各带一套夹指、硅胶垫、滑块、固定件和齿条。
#### RS 夹爪传动与碰撞

![MuJoCo 中分离显示的齿轮与齿条，黑点标记小齿轮转角](docs/images/rs-pinion.gif)

[生成脚本](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tools/gripper_geometry.py) 从 `5-GEAR-1M16C` 的齿顶识别出 16 齿，从两根 `2-RACK-1M` 的中段分别量得约 3.324841 mm 齿距。每移动一个齿距，齿轮转 22.5°。沿掌坐标 −X 轴，转角为 `2π × 单指位移 / (16 × 齿距)`，位移和齿距使用同一单位。小齿轮和 `2-M7-ROTOR` 共用一个从动关节，机壳固定。图中配色和黑点仅用于观察运动。

共享 URDF 以 `gripper_joint1` 为主动关节，`pinion_joint` 用 `mimic` 驱动小齿轮和转子。它们的惯量已计入掌部。MeshCat 开启 Pinocchio 的 `mimic` 解析。控制 SDK 在构建动力学模型时锁定这个无独立惯量的显示关节，保留 8 维关节向量，兼容 Pinocchio 4.1 的正动力学与重力导数计算。

当前控制接口继续按 **100 mm 总开口对应 J7 电机 5 rad** 换算。下表将电机命令与 STEP 从动齿轮的仿真转角分列，差异见[夹爪开口与电机角度核对单](docs/RS_GRIPPER_MAPPING_ZH.md#j7-夹爪开口与电机角度)。

| 两指总开口 | 单指位移 | J7 电机命令 | STEP 小齿轮相对闭合位转角 |
|---:|---:|---:|---:|
| 0 mm | 0 mm | 0 rad | 0 rad |
| 50 mm | 25 mm | 2.5 rad | 2.9528 rad |
| 100 mm | 50 mm | 5 rad | 5.9055 rad |

原 STEP 在闭合位存在齿顶重叠。生成时把齿轮和转子绕轴一起偏转约 −9.36°，让齿槽中心对准齿条齿顶。这个初始偏角已写入网格，运行时从零开始转。齿距取自这版 STEP 的几何，按零件名中的模数 1 推算会得到不同结果。硬件接口仍按现有的 0–5 rad 映射，实机转角和齿隙需要用编码器与开口实测值复核。

MuJoCo 保留 7 路驱动。物理模式通过 `rack_pinion` 关联 `joint_left` 和 `pinion_joint`。运动学回放直接写关节位置，调用 [Pinion.sync](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/gripper.py) 后再执行 `mj_forward`。网页从同一份清单读取轴心、方向和传动比。仿真把原有的 1 g 联动代理质量分给滑块与齿轮，按等效质量分配原有 11 N·s/m 总阻尼。代理惯量用于数值积分，尚无独立转子惯量实测值。

![掌座为灰色，左右指为青色与蓝色，硅胶接触面为橙色](docs/images/rs-gripper-contacts.png)

掌座包含 27 个凸包，后盖的窄边单独切分。左右夹指各有 43 个凸包。橙色硅胶垫单独接触物体。闭合时，STEP 硅胶每侧越过中面约 0.077 mm，显示网格保留原形，刚性碰撞面止于中面。每根齿条把背板与 27 个齿分开，再沿相邻齿顶的中点切分，保留齿间间隙。内部传动采用理想联动。沿齿宽中间截面每 0.1 mm 检查一次，校正后每侧齿面的最大重叠面积约 0.009 mm²。该模型适合验证开合、抓取与释放，无法预测齿面载荷或磨损。

[回归测试](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/test/test_step_gripper.py) 检查零位、轴向、齿距、行程、动态跟踪和 45 mm 方块抓放。安装 MuJoCo、NumPy、SciPy 和 pytest 后，在仓库根目录运行以下命令。

```bash
cd rebotarm_ros2_RS/src/rebotarm_mujoco_rs
python3 -m pytest -q test/test_step_gripper.py
```

### MuJoCo

- 同步频率与 PD：`rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/mujoco_sync.py`
- launch 默认参数：`rebotarm_ros2_RS/src/rebotarm_mujoco_rs/launch/mujoco_rs.launch.py`
- [任务与回放](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/task_server.py) 处理 ROS 请求、轨迹下发和录制。
- [运动学求解](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/kinematics.py) 计算包含 TCP 偏移的正解、逆解和解析雅可比。
  修改 TCP 或关节顺序后，运行 [运动学测试](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/test/test_kinematics.py) 对照完整正向计算与数值差分。
- RS 模型资源位于 `reBot_Arm_description/RS/`
- 控制 SDK 源码：`rebotarm_ros2_RS/third_party/reBotArm_control_py/`

这些内容由主仓库直接跟踪，不保留嵌套 `.git`。RS 模型包含生成工具、上游来源记录与验证脚本，无需上游算法包。修改 SDK、模型或网格后直接随主仓库提交。
