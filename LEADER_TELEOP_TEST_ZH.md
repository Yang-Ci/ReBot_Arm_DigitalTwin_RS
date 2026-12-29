# Arm102 Leader 与 RS 从臂联调

在运行 ROS 的 Ubuntu 主机上，从仓库根目录执行。已有完整安装时，从第 3 节开始。

## 1. 安装与重建

停止旧 RS controller / 仿真 / rosbridge 后执行：

```bash
bash scripts/setup_rs_leader.sh
```

脚本复用 ROS .venv，安装 UART SDK/pyserial，重建 rebotarm_msgs、rebotarmcontroller。
如果 Ubuntu 从未搭建工作区，先运行 `bash scripts/setup_rs_workspace.sh`，再运行上面命令。
主臂 USB 必须连接 ROS 主机；ROS 在虚拟机时要透传 USB。网页电脑的 COM 口不能代替 ROS 主机串口。

新终端检查：

```bash
source scripts/rs_env.sh
python -c 'from motorbridge_smart_servo import FashionStarServo; from serial.tools import list_ports; print([(p.device,p.description) for p in list_ports.comports()])'
ros2 interface show rebotarm_msgs/srv/LeaderControl
```

支持 /dev/ttyUSB0、/dev/ttyACM0、/dev/serial/by-id/...。权限不足时加入 dialout，再重新登录：

```bash
sudo usermod -aG dialout "$USER"
```

## 2. 无硬件流程（可选）

终端一：

```bash
REBOTARM_MUJOCO_VIEWER=false ./rebotarm start rs_sim
```

终端二：

```bash
./rebotarm start web
```

网页选 ROS / RS 仿真，连接 rosbridge，扫描后选 mock。连接、解锁、确认零位并校准，点击「跟随模式」，观察主臂角度与从臂反馈，再测暂停、继续、停止。mock 仅在 FakeRsDriver 开放，真机拒绝 mock。

## 3. 真机启动

先停止仿真。若已有真机会话，先在网页停止并释放控制。控制器正常退出时可能回零，确认回零路径和夹爪周围无人、无障碍，实体急停可用，再按现场规程退出旧控制器。启动脚本会尝试替换旧进程，请勿在跟随中重复运行。若曾断电或信号线脱落，先按 [Seeed 遥操作说明](https://wiki.seeedstudio.com/cn/rebot_arm_b601_rs_lerobot/) 恢复零位和连接。

先检查 `ip -details -statistics link show can0`，确认接口已启用、速率为 1000000。没有搭载相机时，在终端一执行下方命令。使用相机时去掉第一行的环境变量。

```bash
REBOTARM_CAMERA_DEVICE=off \
  REBOTARM_RS_HARDWARE_CONFIRM=I_UNDERSTAND_RS_WILL_MOVE ./rebotarm start rs
```

网页和 rosbridge 已在运行时直接强制刷新控制台。尚未启动时，在终端二执行

```bash
./rebotarm start web
```

网页选 ROS / RS 真机（/rebot_arm_rs），连接、打开 ROS 控制锁，确保从臂已使能、IDLE。夹爪若卸力/辅助，先恢复位置保持。关闭手势跟随；若先前有滑块/轨迹动作，先停止，再用现有“使能”恢复空闲保持。
主臂/从臂留出运动空间，不要同时运行直接控制同一 can0 的 LeRobot 遥操作。

## 4. 首轮测试

1. Leader 遥操作卡片留空串口，点“扫描主臂”；完整设备应响应 ID 0–6。选中后连接，也可手动填 /dev/serial/by-id/...。
2. 「已连接 · 预览」时，从臂保持。核对 Arm102 / 102-LD 模型、七项角度和采样率。模型可旋转和缩放，「重置视角」只调显示。主臂静止在零位附近时也应持续采样，目标约 100 Hz。
3. 扶稳主臂，点「解锁主臂」。显示「已解锁 · 待校准」后，按 [Wiki](https://wiki.seeedstudio.com/cn/rebot_arm_b601_rs_lerobot/) 的 Arm102 校准姿态摆好零位、闭合夹爪。勾选确认，点「确认并设置主臂零位」。这一步只校准主臂。显示「已就绪」后，逐轴小幅移动主臂，核对模型零位、J1–J6 方向与 J7 指环开合。
4. 首次试动先取消「跟随夹爪」，保持「绝对跟随」未勾选。确认运动空间清空、急停可用。**直跟没有六轴软件限速，主从偏差超过 25° 也不会自动停跟。停手后从臂仍可能继续追到目标。**
5. 点「跟随模式」。相对模式第一帧应保持从臂原姿态。先缓慢小幅转动 J6，停手并等待从臂停稳，再逐一小幅核对 J1–J5。各轴按对应方向一比一映射，保留 URDF 行程限制。
6. 观察从臂起步、换向和停手后的追赶。网页「Leader」一行的 Hz 和 ms 只描述主臂采样。若需量化从臂响应，见下方的[跟随测试](#跟随测试)。
7. 点「暂停保持」后小幅移动主臂，从臂应保持。点「继续跟随」后，相对模式以此时两臂姿态重新对齐，不补走暂停期间的位移。
8. 六轴确认后停止并释放控制，再开启夹爪跟随。小幅验证 J7 方向和端点。J7 单独按六倍角度映射，真机默认上限 3 rad/s。停止后核对原滑块功能。
9. 在第 2 节的 mock 环境测试断线或采样中断，确认控制器保持、报告故障且不能自动继续。无须在运动中拔真机接线。故障排除后重新校准并明确启动。

### 跟随测试

RS 真机进入「跟随模式」后自动使用有限的速度补偿。**停手后仍有追赶和过冲的可能。** 首次试动请空载、远离关节行程末端，并按第 3 节确认工作区和急停。

1. 保持相对跟随，关闭夹爪跟随。从舒适的中间姿态出发，缓慢小幅转动一个关节，停稳后原路返回。若出现意外加速、振荡、异响或持续偏差，立即结束测试。遇险使用实体急停。
2. 需要测量响应时，在 ROS 主机上只读采集同一命名空间下的 `control_target`、`control_reference` 和 `joint_states`，按 ROS 时间戳及关节名配对。参考与实际反馈的轨迹时移包含机械响应和反馈采集时间。核对动作的幅度、速度和负载，避免用不同动作的峰值偏差判断延迟。
3. 「暂停保持」后点「继续跟随」，确认相对模式重新对齐。完成测试后点「停止并释放控制」。刷新网页不会自动接管控制。

### TCP 回放复测

结束 Leader 会话。在「图层」中保持「目标残影」开启。用「网页TCP示教」录制一段小幅轨迹，停止录制后点「回放」。观察轨迹起点、中段和终点，回放期间不应出现残影。导出并重新导入这段网页轨迹后复测。预设残影可在仿真中另行核对，避免为测试显示而触发真机预设运动。

暂停/停止是位置保持。现有卸力包含安全回零，遥操作占用期间会被拒绝；先停止并释放控制，再使用卸力。

## 5. 排障

| 现象 | 检查 |
|---|---|
| 等待 ROS 主臂服务 | 接口是否编译；controller/rosbridge 是否重启；命名空间；强制刷新网页 |
| 没有串口 | USB 主机/透传、供电、dialout；手动填端口；清空旧端口再扫全部 |
| 模型加载失败 | 强制刷新，检查 public/models/leader-arm102/urdf/leader.urdf 与 meshes 中九个 STL 是否部署完整；模型使用本地资源 |
| 模型方向/零位与实物不同 | 对照官方校准姿态重新校准，逐轴记录差异；不要修改从臂映射来修正模型显示 |
| 缺 ID | 应有 0–6 七个舵机；供电、总线接线、1 Mbps |
| probe timed out | 权限、其他程序占用、SDK 缺失、设备不响应 |
| uncalibrated / samples stale | 重新预览、解锁、校准；观察 Hz/延迟，不自动放宽超时 |
| 不支持直跟 | 网页与控制器版本不匹配。按第 3 节安全退出旧控制器，再启动新版并刷新网页。 |
| 停手仍追赶 | 点「暂停保持」。比较同名关节的 `control_target`、`control_reference` 和 `joint_states`。若目标和参考已一致，反馈仍在变化，说明从臂仍在到位过程中。偏差异常时停止测试，检查机构、负载和反馈。 |
| 主臂相邻样本跳变超过 25° | 停止测试，检查主臂信号和零位。查看当前标签页「上次故障」和控制器日志中 `Leader fault` 附带的采样记录。 |
| 旧版控制器显示 8.59° 指令跳变 | 确认提示发生的时间。若来自当前会话，按第 3 节流程重启 RS 控制器。只刷新网页无法更新已运行的控制器。新版按相邻主臂样本检查输入，直跟不再比较前后两次发送的角度差。 |
| 从臂电机报错或反馈无效 | 保持人员远离运动范围，检查电机状态码和 CAN 连接。排除故障后才重新校准。 |
| follower is busy | 停轨迹/手势/重力补偿，恢复 IDLE；夹爪恢复位置保持 |
| absolute poses differ | 用默认相对模式；绝对模式先对齐 |
| 约 3 Hz / 采样中断 / servo missing | 先确认主臂采样进程已更新。新版允许零位附近的单轴短暂保持上次确认值，其他轴继续更新。实际缺包或无效角度会报告错误。检查 USB、供电及 ID 0–6，禁止带电拔插。 |
| browser heartbeat timed out | 页面关闭、连接断开、后台节流；显式校准开始 |
| another page owns session | 原页面停止；关闭该页后等心跳超时释放 |

查看真实状态：

```bash
source scripts/rs_env.sh
ros2 topic echo /rebot_arm_rs/leader/status
```

记录七项角度、采样频率与年龄、方向、夹爪端点、暂停时延及终端报错。断线、丢包和非法采样在 mock 环境复测。不同负载下的跟随偏差与停稳时间需要分别验证。
