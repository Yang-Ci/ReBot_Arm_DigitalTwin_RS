# B601-RS 数据流与处理链

本文描述“一个网页操作最终如何变成真机/仿真运动，以及反馈如何回到网页”。若出现卡顿、
不跟手、模型超前或抖动，应沿链路逐层测量，不要只靠修改单个插值参数猜测。

## 1. 真机关节滑块与 TCP 拖拽

```mermaid
flowchart LR
    A[拖动关节滑块] --> B[滑块阻尼和输入死区]
    B --> C[连续目标最高 60 Hz]
    T[拖动 TCP 手柄] --> U[解析雅可比和自适应 DLS]
    U --> C
    C --> D[rosbridge WebSocket]
    D --> E[JointMitCmd ROS 话题]
    E --> F[MotorPassthrough 状态仲裁]
    F --> G[HardwareManager 更新目标和 vlim]
    G --> H[125 Hz 限速度/加速度/jerk 参考]
    H --> I[MIT q/dq/kp/kd/tau]
    I --> J[reBotArm_control_py]
    J --> K[MotorBridge + SocketCAN can0]
    K --> L[RobStride 电机]
```

### 浏览器侧

- 关节 1–6 滑块先经过默认 30 ms 的一阶阻尼，再以最高 60 Hz 发布。
- J7 夹爪走独立宽度通道：滑块不再量化为 1 mm 台阶，浏览器每个绘制帧只发布收到的
  最新目标，松手时立即提交最终值；不进入 J1–J6 的弧度阻尼链，也没有输入死区。发布时才把
  0–100 mm 换算为 0–5 rad，合法行程夹紧仍然保留。
- 关节输入死区为 1°；松手会强制提交最终值，不会永远停在阻尼中间值。
- TCP 拖拽使用 [运动学模块](reBotArm_simulator-RS/public/js/tcp-kinematics.js)。
  每列雅可比由世界坐标系下的关节轴与关节到末端的向量叉乘得到。阻尼随奇异程度在
  0.018–0.075 之间调整，采用 Cholesky 分解求解三维线性方程。一次拖拽更新可分多个
  子步，每个轴只发布最后一个目标，松手后再确认 J1–J6 终点。
- 真机网页速度 `vlim` 默认 1.2 rad/s，允许范围 0.05–1.5 rad/s；仿真模式隐藏此面板。

### ROS 与控制器侧

- 关节话题：`/rebot_arm_rs/joints/<joint>/cmd/mit`。
- 默认仲裁策略是 `reject`：轨迹、重力补偿和安全回零期间拒绝冲突命令。
- 新目标只更新在线轨迹终点；电机发送不依赖下一帧网页消息。
- 125 Hz 控制循环根据当前参考位置、速度、加速度继续前进，约束为 4 rad/s²、
  30 rad/s³ 和消息给出的 `vlim`。
- 命令 QoS 深度为 1，新的滑块目标覆盖尚未处理的旧目标，不会松手后继续补播积压位置。
- 同步真机反馈默认 20 Hz 刷新缓存，ROS 从缓存以 60 Hz 发布；实时 MIT 循环不做同步
  CAN 参数查询。正常运动的重力前馈也基于这份缓存计算。
- 当前 MIT 增益为 `kp=[80,150,150,50,50,50]`、
  `kd=[5,10,10,5,4,4]`。

## 2. 真机反馈到网页

```mermaid
flowchart RL
    A[RobStride 编码器/状态] --> B[SocketCAN can0]
    B --> C[MotorBridge / SDK 状态缓存]
    C --> D[20 Hz 真机刷新 / 60 Hz ROS JointState]
    D --> E[rosbridge 订阅节流 80 ms]
    E --> F[自适应低通]
    F --> G[反馈死区]
    G --> H[32–120 ms 显示插值]
    H --> I[Three.js 实线真机模型]
    J[用户目标] --> K[半透明目标影子]
```

实线模型表示反馈，半透明模型表示尚未到达的目标。关节误差小于 0.025 rad、夹爪误差
小于 3 mm 后，目标影子会消失。真机夹爪模式不先播放命令动画，而是等待反馈，避免一次
快速打开的“鬼影”后再慢慢跟随。

反馈滤波参数：

- 位置最低截止频率：3 Hz；
- 速度估计截止频率：1 Hz；
- 速度自适应系数：4；
- 关节死区：0.0025 rad；
- 夹爪死区：0.00025 m。

控制诊断还提供三组信号：

| 话题 | 含义 |
|---|---|
| `/rebot_arm_rs/joint_states` | 电机实际反馈 |
| `/rebot_arm_rs/control_reference` | 以 ROS 状态发布率（默认 60 Hz）采样的 125 Hz 在线轨迹参考；`effort` 携带参考加速度 |
| `/rebot_arm_rs/control_target` | 网页或动作层最终目标 |

同时记录这三组数据可以判断问题在哪一层：目标阶跃说明输入层不连续；参考不连续说明轨迹
生成问题；参考连续但反馈过冲说明真机增益、负载、摩擦或电流环需要调试；只有网页画面抖动
则检查反馈滤波和 rosbridge 到达间隔。

## 3. `FollowJointTrajectory` 回放

```mermaid
flowchart LR
    A[网页录制数据] --> B[轨迹时间戳和关节位置]
    B --> C[FollowJointTrajectory Action]
    C --> D[按轨迹类型校正超速段时长]
    D --> E[100 Hz 单调三次 Hermite 位置/速度参考]
    E --> F[125 Hz MIT 在线控制]
    F --> G[真机反馈]
    G --> H[网页反馈动画]
```

[真机动作服务器](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/ros_actions.py)
把普通轨迹和仅终点回放的速度上限设为 0.60 rad/s，带 `rebotarm_teaching_replay` 标记的完整示教回放为 1.20 rad/s。

[轨迹模块](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/trajectory_profiles.py)
按相邻段时长求加权调和平均速度，换向或暂停时该轴速度归零。每段速度是关于时间的二次函数，
只需比较两端和段内极值。六轴一起计算，只延长超速段，再检查相邻段的共享速度。
轨迹准备完成后，`timed_references` 从同一计时起点计算每次采样的截止时间。
回调晚到时直接查找当前轨迹段，跳过过期参考，终点只发送一次。

真机和仿真共用 [轨迹反馈模块](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/trajectory_feedback.py)。
`actual.time_from_start` 是执行经过的时间，`desired.time_from_start` 是当前参考点对应的原始录制时间。
例如，前 0.5 秒动作经校时需要 1.5 秒，后面还有 0.5 秒停顿。执行到 1.5 秒时，网页才触发录制时
0.5 秒对应的夹爪动作，停顿仍为 0.5 秒。这个进度代表轨迹参考，实际到位情况要看关节反馈。

网页按目标 ID 接收反馈，收到延迟消息时只发送最近一个到期的夹爪指令。旧控制器如果持续返回零时间戳，
网页从第一帧反馈开始计时。仿真走逐点下发路径时，夹爪和机械臂使用同一条本地时间线。

真机动作在下发终点后检查关节位置和速度。若 2 秒内仍未到位，控制器会尝试保持当前位置，
返回 `GOAL_TOLERANCE_VIOLATED`。轨迹执行时点击网页上的「停止」，网页按本页的目标 ID
请求取消 `FollowJointTrajectory`，同时停止本地回放和待执行的夹爪指令。

## 4. 重力补偿

```mermaid
flowchart LR
    A[启动服务] --> B[读取当前关节角]
    B --> C[逐关节切入 MIT 并立即保持测量角]
    C --> D[Pinocchio 计算重力力矩]
    D --> E[125 Hz: 缓存测量角目标 + kp/kd + tau_g]
    E --> F[手动拖动后目标随反馈更新]
    F --> D
```

- 可从非零位置启动，不会把零位作为目标。
- 重复点击启动是幂等操作，只报告已经开启，不重置出一段突动。
- `status` 服务查询真实状态，而不是网页本地猜测。
- 可配置逐关节力矩限幅；控制循环异常时记录 fault 并尝试恢复当前位置保持。
- 启动时 J7 默认进入低阻随动助力；停止时自动保持手动调整后的 J7 位置。
- 重力补偿期间拒绝网页关节、TCP、轨迹和普通夹爪位置命令；夹爪低阻/保持无需手动切换。

服务：

```text
/rebot_arm_rs/gravity_compensation/start
/rebot_arm_rs/gravity_compensation/stop
/rebot_arm_rs/gravity_compensation/status
/rebot_arm_rs/gripper/assist/status
```

## 5. 安全回零与失能

```mermaid
flowchart TD
    A[网页请求失能] --> B{已在零点附近?}
    B -- 是 --> G[失能]
    B -- 否 --> C[进入 SAFE_HOMING 并拒绝外部命令]
    C --> D[清除旧流目标]
    D --> E[夹爪保持当前测量开口]
    E --> F[机械臂执行 safe_home 并校验角度/速度]
    F -- 成功 --> G
    F -- 失败 --> H[保持电机使能并报告失败]
```

零点校验阈值为各关节绝对角度不超过 2°、速度不超过 0.15 rad/s。控制器执行安全回零时会清除上次
滑块/TCP 目标，并保持当前夹爪开口。ROS 真机面板勾选“安全回零前先闭合夹爪”后，网页先以 `3 rad/s` 为速度上限闭合 J7，确认到位后再请求六轴回零。真机示教结束后的夹爪动作由示教设置决定。关闭网页连接时是否回零再失能由
网页复选项决定；控制器端的安全规则不会因为关闭浏览器而绕过。

## 6. MuJoCo 仿真数据流

```mermaid
flowchart LR
    A[网页或 Agent] -->|轨迹和位姿| B[仿真任务服务器]
    A -->|关节命令| C[Fake Driver 100 Hz]
    B -->|Hermite 采样 60 Hz| C
    C -->|joint_states| D[MuJoCo Sync 250 Hz]
    D --> G["mujoco/joint_states"]
    D --> H[object_states 30 Hz]
    G --> K[网页]
    H --> K
    G --> I[俯视和腕部相机]
    H --> I
    I -->|图像| K
    I -->|同帧俯视 RGB、深度、内外参| J[YOLOE 分割和三维定位]
    J -->|检测结果和标注图| K
    J -->|检测结果| L[MCP 抓取 Agent]
    H -.->|夹紧后验证抬升| L
```

[接触采样](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/contacts.py)在每个物理步读取 MuJoCo 接触约束。`object_states` 同步物体位姿、桌面支撑、双指夹持状态、`arm_table_contact` 和 `object_contacts`。两次发布之间的短碰撞会保留到下一帧，夹持状态只看最后一个物理步。网页收到松爪反馈后继续按物体实际位姿绘制。

[相机节点](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/scene_camera.py)
利用仿真关节和物体状态重建可见场景。俯视相机一次渲染读取 RGB 和深度，连同内参及光学坐标系位姿共享一个采集时间戳。腕部相机按需发布原始 RGB 和 JPEG。网页单独订阅 `mujoco/wrist_rgb/image_raw/compressed`，关闭这路预览不影响俯视检测。

[场景检测节点](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/scene_detector.py)
只订阅这四路俯视数据，按时间戳精确配对，最多每秒处理 5 帧。它对最近的完整帧执行
[YOLOE 分割和 RGB-D 定位](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/yolo_rgbd.py)。
抓取前，网页和 MCP 均要求新图像复核。夹爪遮挡被抓物后，网页使用物理状态验证抬升、落桌接触和入仓偏差，MCP 使用物理状态验证抬升。

默认 `physics` 模式下，MuJoCo 机械臂采用 PD + bias/gravity 的动力学控制：

```text
kp = [80, 100, 100, 35, 25, 18]
kd = [8, 10, 10, 4, 3, 2.5]
力矩上限 = [36, 36, 36, 14, 14, 14]
```

`kinematic` 模式直接设置 `qpos`，适合核对姿态和接口。要观察物体接触和掉落，请用 `physics` 模式。

[任务服务器](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/task_server.py) 把位姿目标交给
[运动学模块](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/kinematics.py)。它在夹爪的实际 TCP 处用 `mj_jac` 求雅可比，
按目标选择位置或位置加姿态求解。每个回调线程独立使用一份 `MjData`。

仿真和真机共用第 3 节的轨迹校时与采样算法。仿真默认以 60 Hz 发往 Fake Driver，最大关节速度
1.0 rad/s。单次 `MoveToPose` 最短为 0.2 秒。多点轨迹按 `time_from_start` 排列，
只在超过速度上限时延长相应区段。仿真动作成功表示完成参考点下发。任务服务器从
`joint_states` 读取驱动反馈，保留驱动尚未追上终点时的实际偏差。物理场景的关节位置见 `mujoco/joint_states`。

## 7. 命名空间

| 环境 | 默认命名空间 | 用途 |
|---|---|---|
| 真机 | `/rebot_arm_rs` | `./rebotarm start rs` |
| Fake Driver + MuJoCo | `/rebot_arm_rs_sim` | `./rebotarm start rs_sim` |

网页连接后必须选对命名空间。若仿真能动、真机不动，第一步先检查网页当前选择的是不是
`/rebot_arm_rs`，再检查 `arm_status`、命令话题订阅数和 `can0`。
