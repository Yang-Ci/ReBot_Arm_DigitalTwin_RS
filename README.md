# ReBot Arm Digital Twin & Control Stack — B601-RS

B601-RS（RobStride + SocketCAN）完整控制与仿真工程，包含 ROS 2 真机驱动、Three.js 网页、
RS 专用 MuJoCo 动力学场景、视觉检测、轨迹/IK 和 MCP 抓取 Agent。

独立的浏览器 MuJoCo 演示在 [reBot_RS_Sim](https://github.com/Yang-Ci/reBot_RS_Sim) 维护。

本工程不把 DM 模型简单换皮为 RS。RS 使用独立机械模型、MIT 控制、125 Hz 在线平滑、
真机反馈动画和安全状态机。具体差异见：

- [完整中文使用手册](USER_MANUAL_ZH.md)
- [DM/RS 控制模式、频率、速度与优化对比](DM_RS_COMPARISON_ZH.md)
- [RS 数据流与处理链](DATA_FLOW_RS_ZH.md)
- [完整开发者手册](DEVELOPER_GUIDE_ZH.md)

## ROS 命名空间

| 控制目标 | 默认命名空间 | 网页反馈来源 |
|---|---|---|
| RS 真机 | `/rebot_arm_rs` | 真机 `/rebot_arm_rs/joint_states` |
| RS 仿真 | `/rebot_arm_rs_sim` | 优先使用 `/rebot_arm_rs_sim/mujoco/joint_states` 的实际状态 |

升级后先停止旧版真机、仿真和 Agent 进程，重新构建 ROS 工作区，再重启各服务并刷新网页。
旧版真机的 `/rebotarm` 和仿真的 `/rebotarm_rs` 均已改名；外部脚本、ROS bag 录制配置和
自定义订阅也要同步更新前缀。启动命令仍为 `./rebotarm start rs` 和 `./rebotarm start rs_sim`。
只迁移 topic、service 和 action 的前缀，ROS 包名、节点名和示教文件格式保持原样。

## 功能

- RS 真机：SocketCAN `can0`、MIT 125 Hz、关节/TCP/夹爪网页控制；
- 在线运动平滑：60 Hz 网页目标 + 125 Hz 限速度/加速度/jerk 参考；
- 真机反馈显示：自适应低通、死区、插值，实线反馈与目标影子分离；
- 安全控制：非零位失能前回零、回零验证、旧目标清理、命令状态仲裁；
- 重力补偿：故障恢复、力矩限幅、夹爪默认低阻助力/退出自动保持；
- 真机示教：同步记录 J1–J6 与夹爪，30 Hz 重采样和平滑回放；
- 轨迹与 TCP：`FollowJointTrajectory`、动作速度保护、自适应 DLS IK；
- MuJoCo：RS 专用模型、动力学、薄桌面、彩色物体、相机和检测；
- Agent：颜色检测、抓取、IK/关节工具和可选自然语言入口。

## 支持环境

- 推荐 Ubuntu 24.04 + ROS 2 Jazzy；
- 支持 Ubuntu 22.04 + ROS 2 Humble（真机需自行回归）；
- Python 3.12/3.10，Node.js 18+；
- 真机 CAN：`can0`，1 Mbps。

## 安装

```bash
cd /home/robot/ReBot_Arm_DigitalTwin_RS
./setup.sh --check       # 只检查，不修改系统
./setup.sh --yes         # 一键安装依赖、资源并构建
./rebotarm doctor        # 安装完成后复查
```

控制 SDK 已作为普通源码保存在 `rebotarm_ros2_RS/third_party/`；运行所需的 MuJoCo 模型
XML 与 STL 网格已合入 `rebotarm_ros2_RS/src/rebotarm_mujoco_rs/models/`。它们都不是
submodule 或嵌套 Git 仓库，一次普通 clone 即可取得完整构建输入。来源基线为：

- `Yang-Ci/reBotArm_control_py`：`5ba28acef46237eb6a7560658bbc43b06cf8a259`
- `LAN-GER/reBot-B601-RS-for-mujoco_sim`：`1249cb6efdf393ba636056fc41df30dc6ba389aa`

这里只使用 MuJoCo 上游工程的模型资源，不依赖其 `rebot_b601_rs_sim` 算法、示例或测试。
安装脚本只检查本地 SDK 和模型是否存在，然后创建独立 Python venv、执行 rosdep 和
`colcon build --symlink-install`。它不会联网拉取或重置 SDK/模型；已有 `.env`
也不会被覆盖。

## 快速启动仿真

终端 1：

```bash
./rebotarm start rs_sim
```

默认会打开 MuJoCo 窗口并启用 `physics` 动力学，同时启动 Fake Driver、场景相机、颜色
检测、MCP Agent 和 rosbridge。

终端 2：

```bash
./rebotarm start web
```

打开 `http://localhost:3002`，ROS 目标选择 `/rebot_arm_rs_sim`。

无窗口/运动学运行：

```bash
REBOTARM_MUJOCO_VIEWER=false ./rebotarm start rs_sim
REBOTARM_MUJOCO_MODE=kinematic ./rebotarm start rs_sim
```

仿真场景主要话题：

```text
/rebot_arm_rs_sim/mujoco/joint_states
/rebot_arm_rs_sim/mujoco/object_states
/rebot_arm_rs_sim/mujoco/overhead_rgb/image_raw
/rebot_arm_rs_sim/vision/color_blocks/detections
```

MCP 地址：`http://127.0.0.1:8081/mcp`。

## 快速启动真机

先配置 CAN：

```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details link show can0
```

确认工作区无人、急停可用后启动：

```bash
REBOTARM_RS_HARDWARE_CONFIRM=I_UNDERSTAND_RS_WILL_MOVE \
  ./rebotarm start rs
```

另开终端执行 `./rebotarm start web`，打开网页并选择 `/rebot_arm_rs`。首次测试建议把关节速度
降到 0.2–0.4 rad/s，一次只动一个关节。

ROS 真机面板的「安全回零前先闭合夹爪」默认关闭，此时 J1–J6 回零期间保持夹爪开口。
勾选后，J7 先以 `3 rad/s` 为速度上限闭合，确认到位后六轴再回零。若 3 秒内未确认
J7 到位，网页会停止本次回零流程。「断开时自动安全回零并失能」由旁边的独立勾选项控制。

真机驱动使用 `Ctrl+C` 停止，不要用 `Ctrl+Z`。如果上次控制器被暂停或异常残留，再次
运行启动命令会先请求旧控制器安全退出，再清理僵尸 Fast DDS 资源并启动新实例。

### 真机摄像头预览

将 USB 摄像头插在运行 ROS 的 Ubuntu 主机上。`./rebotarm start rs` 会一并启动相机节点。
网页选择「RS 真机」并连接 ROS，滚动到「真机摄像头」即可查看画面。只看画面时可以
分别运行 `./rebotarm start camera` 和 `./rebotarm start web`，无需连接 CAN 或使能机械臂。
点击「放大预览」，在两幅画面下方的「来源」里按设备名称选择摄像头。设备列表会随插拔更新。
默认使用最多两台外接彩色相机，内置摄像头需手动选择或显式配置。
同一局域网的 Mac 打开 `http://<Ubuntu-IP>:3002/?view=cameras` 即可自动连接同一主机的
rosbridge（端口 9090），显示两路相机。其他客户端可直接订阅 ROS 2 原始图或 JPEG 话题。
双摄像头配置、关闭相机和跨电脑访问见[用户手册](USER_MANUAL_ZH.md#真机摄像头预览)。

## 三层频率

| 层 | 默认频率 | 职责 |
|---|---:|---|
| 网页目标 | 最高 60 Hz | 关节滑块和 TCP IK 连续更新目标 |
| Leader 臂 UART 采样 | 目标 60 Hz | 同步读取 7 个舵机，每个新样本立即更新跟随目标；实际频率取决于串口读取耗时 |
| 真机同步反馈查询 | 20 Hz | 刷新电机测量缓存，不阻塞实时发送环 |
| ROS 真机状态 | 60 Hz | 从缓存发布反馈、控制目标和参考 |
| RS 电机 MIT 控制 | 125 Hz | 网页流生成限 jerk 参考，Leader 按最新目标限速；用缓存计算重力前馈并发送到电机 |

Leader 遥操作在 MIT 发送环按最新采样目标限速跟随，不叠加网页目标的二阶平滑，避免主臂
停下后参考仍缓慢收敛。关节参考仍受页面设置的速度上限约束，但不经过网页流的加速度和
jerk 滤波；主臂动作超过速度上限时，从臂仍会落后。关节限位、反馈超时和会话看门狗继续生效。
Leader 的六关节 MIT 发送采用官方 RS follower 的 `v_des=0`，避免把 60 Hz 采样的阶梯
位置差分成 125 Hz 速度脉冲。重力前馈仍从缓存计算；跟随期间采用官方开启重力前馈时的
增益：Kp `[50, 50, 50, 30, 50, 50]`，Kd `[3, 5, 5, 3, 4, 4]`，由配置中的
`control.leader_mit_kp` / `control.leader_mit_kd` 管理。暂停或停止后恢复普通保持增益。

RS Leader 夹爪参考速度为 `min(6 × 页面速度, control.leader_gripper_velocity_limit)`，
当前配置上限为 3 rad/s，减少快速开合时的限速追赶；适配器仍硬限制在普通夹爪最大值
5 rad/s 内。旧配置未指定该项时保留 1.5 rad/s。普通夹爪控制及其增益不受此项影响。

网页显示通常按屏幕 60 Hz 绘制，但真机状态经 rosbridge 默认最多 12.5 Hz 到达，浏览器在
测量值间插值。画面刷新率不是控制器频率。

## 关键默认值

```text
真机网页 vlim         1.2 rad/s（范围 0.05–1.5）
普通真机轨迹速度保护  0.60 rad/s（仅局部超速段延时）
TCP 示教回放保护      1.20 rad/s（匹配实时拖拽）
在线加速度限制        4 rad/s²
在线 jerk 限制        30 rad/s³
J1–J6 滑块阻尼        30 ms
J7 夹爪拖动           独立宽度通道，每绘制帧只发送最新目标
MuJoCo 同步           250 Hz
Fake Driver 状态      100 Hz
```

项目启动脚本默认把 ROS 2 发现范围设为 `LOCALHOST`，避免 Wi-Fi 漫游或 IP 地址变化后，
先后启动的 rosbridge 与控制器落入不同 DDS 网络。网页端口仍监听局域网地址，不影响其他
设备打开网页。只有确实需要另一台计算机直接加入 ROS 图时，才在两个终端都设置
`REBOTARM_ROS_DISCOVERY_RANGE=SUBNET` 后启动。

完整状态表和算法说明见 [DM_RS_COMPARISON_ZH.md](DM_RS_COMPARISON_ZH.md)。

## 抓取 Agent

仿真中默认有红色方块、蓝色长方块和黄色圆柱。`pick_color` 执行俯视抓取，并在物体实际
升高后才报告成功。不配置大模型时，MCP 工具仍可直接使用。

启用自然语言 Agent：

```bash
export DEEPSEEK_API_KEY='你的 Key'
./scripts/start_rs_text_agent.sh
```

Dashboard 默认地址为 `http://localhost:8082`。

## 常用命令

```bash
./rebotarm doctor
./rebotarm start rs_sim [--force]
./rebotarm start web
REBOTARM_RS_HARDWARE_CONFIRM=I_UNDERSTAND_RS_WILL_MOVE ./rebotarm start rs
./rebotarm status
./rebotarm stop
```

日常使用统一通过 `rebotarm` 入口。`scripts/setup_rs_workspace.sh` 是一键安装脚本内部使用的
ROS 工作区构建器；`scripts/start_rs_dual.sh` 仅用于同时启动真机 `/rebot_arm_rs` 和 Fake Driver
`/rebot_arm_rs_sim` 做接口对照，不包含完整 MuJoCo 场景。

## 开发验证

```bash
source scripts/rs_env.sh
python3 -m pytest rebotarm_ros2_RS/src/rebotarmcontroller/test -q

cd rebotarm_ros2_RS
colcon build --symlink-install
colcon test --packages-select rebotarmcontroller
colcon test-result --verbose
```

Shell 与网页语法检查：

```bash
bash -n setup.sh rebotarm scripts/*.sh
node --check reBotArm_simulator-RS/server.js
node --check reBotArm_simulator-RS/public/js/ros/rebot-ros-ui.js
node --check reBotArm_simulator-RS/public/js/rebot-sim.js
node reBotArm_simulator-RS/scripts/ros-namespaces.test.js
```

## 本地源码维护

`rebotarm_ros2_RS/third_party/` 中的 SDK 和 MuJoCo 源码由本仓库直接跟踪。不要在其中运行
`git init`，也不要再 clone 形成嵌套仓库。更新上游时直接审查普通文件差异并提交到本
仓库，确保其他用户只需 clone 一次即可得到完整工程。来源基线见
[`rebotarm_ros2_RS/third_party/README.md`](rebotarm_ros2_RS/third_party/README.md)。

## 安全与提交约定

- 不提交 `.env`、密钥、ROS bag、`build/`、`install/`、`log/`；
- 真机参数更改必须先仿真、再低速单关节、最后完整回归；
- 普通问题优先查 [数据流文档](DATA_FLOW_RS_ZH.md)

## RS 重力补偿模型

网页启动重力补偿时的实际链路为：

`/gravity_compensation/start` → ROS `HardwareManager` → SDK `RebotArm` →
`compute_generalized_gravity()` → RS URDF → `motorbridge` → `can0`

ROS 不直接调用 SDK 的
[`GravityCompensation.start()`](rebotarm_ros2_RS/third_party/reBotArm_control_py/reBotArm_control_py/controllers/gravity_compensation.py)，
因为该控制器会自行管理连接、使能状态，并在 125 Hz 循环中主动请求 CAN 反馈，可能与
ROS 已建立的连接和异步反馈循环冲突。ROS 适配层还提供：

- 启动增益平滑过渡；
- 20 Hz 异步硬件反馈缓存；
- `tau_scale` 和关节方向配置；
- 可选逐关节力矩限幅和控制循环异常后的自动保持恢复；
- J7 夹爪默认低阻随动助力及退出时自动保持；
- 状态机、重复启动保护；
- 停止后位置保持。

当前 SDK URDF 使用实测质量和质心。ROS 描述、网页后备 URDF 与 MuJoCo 模型同步了动力学参数。
下表比较本次更新前后各连杆的质量，两个夹爪手指各 `55.9 g`，包含 `43.9 g` 金属件和 `12.0 g` 的 3D 打印件。

| 连杆 | 更新前（kg） | 当前（kg） |
|---|---:|---:|
| `base_link` | 1.1774 | 1.2013 |
| `link1` | 0.4655 | 0.4658 |
| `link2` | 1.5520 | 1.9641 |
| `link3` | 1.2520 | 1.0273 |
| `link4` | 0.4600 | 0.6781 |
| `link5` | 0.2012 | 0.5341 |
| `link6` | 0.1000 | 0.1000 |
| `gripper_end` | 0.6500 | 0.4678 |
| `gripper_left` | 0.0752 | 0.0559 |
| `gripper_right` | 0.0752 | 0.0559 |
| **URDF 总质量** | **6.0085** | **6.5503** |

ROS 真机配置的六轴 `tau_scale` 均为 `1.0`。Pinocchio 模型包含六个旋转关节和两个夹爪滑动关节，
`nq = nv = 8`。两指行程均为 `0–50 mm`。下表是机械臂和两指都在零位时，Pinocchio 计算的重力补偿力矩。

| 关节 | 更新前（N·m） | 当前（N·m） |
|---|---:|---:|
| J2 | +1.545 | +1.023 |
| J3 | +6.764 | +6.981 |
| J4 | +2.001 | +1.877 |
