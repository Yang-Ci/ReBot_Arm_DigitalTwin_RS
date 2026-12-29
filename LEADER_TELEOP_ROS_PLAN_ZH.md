# RS 控制台 Leader 遥操作与 ROS 集成

2026-12-29 更新。网页统一使用「跟随模式」。已完成 RS 真机跟随和停止测试。安装与复测见[联调手册](LEADER_TELEOP_TEST_ZH.md#跟随测试)。

## 1. 集成路线

[Wiki](https://wiki.seeedstudio.com/cn/rebot_arm_b601_rs_lerobot/) 的 RS 遥操作使用 `seeed_b601_rs_follower` 与 `rebot_arm_102_leader`，实际实现来自 [Arm102 leader 插件](https://github.com/Seeed-Projects/lerobot-teleoperator-rebot-arm-102) 和 [B601 RS follower 插件](https://github.com/Seeed-Projects/lerobot-robot-seeed-b601)。
[Seeed-Projects/lerobot](https://github.com/Seeed-Projects/lerobot) 当前内置 `rebot_102_leader` 使用不同方向/夹爪表示，内置 `rebot_b601_follower` 是 DM 路径，不能与本次 Wiki RS 配对混用。

主臂复用 Wiki 的 FashionStar UART SDK、零位处理和映射。主臂 UART 在独立子进程运行，避免探测和读取阻塞 CAN 输出。从臂由现有 ROS 控制器唯一持有 CAN，保持 125 Hz MIT 循环和重力前馈。默认使用零目标速度。
无需安装整套 LeRobot/PyTorch，只增加可选 `motorbridge-smart-servo==0.0.4`、`pyserial==3.5`。不能同时运行直接控制同一 can0 的 `lerobot-teleoperate`。

相较初期独立 ROS 包/目标话题方案，已实现版本将会话与整帧目标放在现有 controller 内，UART worker 负责隔离；不增加 ROS 节点启动命令。

## 2. 操作与映射

**连接 ROS → 扫描 → 连接预览 → 扶稳并解锁主臂 → 摆好零位并闭合夹爪 → 确认零位 → 点击「跟随模式」。**

- 扫描 ROS 主机串口并探测 ID 0–6，报告完整/部分响应，支持手动端口。扫描与连接预览只读。
- 解锁只对主臂卸力，不设置零点、不移动从臂，便于摆放校准姿态。
- 校准须勾选确认，逐舵机调用 unlock、set_origin_point、reset_multi_turn；不会修改 RS 从臂零点。
- 默认相对跟随，开始/继续时锁存两臂当前位置；首帧保持从臂姿态。
- 绝对跟随要求两臂初始对齐。六轴允许的初始偏差为直跟 0.025 rad、限速跟随 0.15 rad，参与跟随的夹爪允许偏差 0.3 rad。启动和继续均检查。
- 暂停保持位置并保留会话/心跳；停止保持位置并释放控制；断开再关闭 UART。
- 校准仅限当前连接。故障/超时后不能自动继续；网页刷新/重连不接管旧会话。

`sync_monitor([0,1,2,3,4,5,6])` 返回七项角度，单位为度。采样进程用 `set_loss_threshold(1)` 让 SDK 在任一 ID [缺少回包](https://github.com/motorbridge/motorbridge-smart-servo/blob/v0.0.4/smart_servo_vendors/fashionstar/src/controller.rs#L106-L169)时报错。

即使通信正常，SDK 0.0.4 的[零位滤波](https://github.com/motorbridge/motorbridge-smart-servo/blob/v0.0.4/smart_servo_core/src/reliability.rs#L13-L57)也会使零位附近的轴间歇返回 `reliable=False`。只有本轮收到七个回包、角度均有限、该轴已有确认值且返回角度与它相同时，才允许该轴沿用确认值，最多连续 29 次回包。其他轴照常更新。这样各轴在不同时间经过零点时，不会把整臂采样率拖到约 3 Hz。首次未确认、未确认时角度改变、连续 30 次未确认都会报错。

当 J1–J6 中某轴连续两次确认值朝零点靠近，且上次确认值还在 ±0.2° 区间外时，第一次收到该轴的滤波保持值会触发一次补读。多轴同时满足条件时合并查询。补读沿用整帧原始时间戳和丢包检查，只有 SDK 确认的新角度才能替换旧值。补读仍未确认时继续保持该轴。

| 舵机 ID | RS 目标 | 方向/比例 |
|---|---|---|
| 0、1 | joint1、joint2 | +1、+1 |
| 2、3、4 | joint3、joint4、joint5 | −1、−1、−1 |
| 5 | joint6 | +1 |
| 6 | gripper 电机角度 | +6 |

相对六轴目标：`q_start + radians(leader - leader_start) * direction`。
相对夹爪：`gripper_start + radians((leader_gripper - leader_gripper_start) * 6)`。
绝对模式省去初始偏移。限位取现有 Pinocchio RS URDF，夹爪端点取硬件配置（通常闭合 0、张开 5 rad）。夹爪电机角度不能与网页宽度/两指 joint_states 混用。
ROS 参数 `leader_joint_directions` 为六项 ±1，用于装配方向修正。目标夹紧到限位。相邻两次有效主臂样本中任一轴跳变超过 25° 会触发故障。该检查只比较主臂输入。

## 3. 控制权与超时

启动需从臂已使能、MIT、IDLE，没有其他运动，夹爪处于位置保持。整帧目标在同一驱动锁内更新。模式只在获取控制权时确定，暂停和继续不改变模式。

- 用户点击「跟随模式」时，网页在 RS 真机上调用 `start_direct_enhanced`，使用 MIT 速度前馈。仿真调用 `start_direct`，按位置直跟。这两个请求都使用 `speed=0`。MIT 发送周期直接取最新一帧 J1–J6 目标，不对手部运动作外推。125 Hz 参考位置的差分速度和加速度仅用于诊断。
- ROS 兼容接口 `start` 仍要求 0.05–1.0 rad/s 的正数。旧客户端发送 0、负数或非有限数值会被拒绝。新版网页连接旧控制器时不会自动降级启动。
- J7 独立限速，真机默认 3 rad/s。限速跟随时取会话关节速度的六倍与夹爪配置上限中的较小值。

网页待发命令与回放在启动前取消，手势跟随须先关闭。活动会话后端拒绝其他单关节、夹爪、轨迹/IK、回零、卸力等写入；网页普通运动入口同步阻止，停止后恢复。错误页面 session 不能暂停/停止原页面。

| 检查 | 当前值/行为 |
|---|---|
| UART 目标采样频率 | 100 Hz，界面显示实测频率和采样年龄 |
| 直跟有效样本 | 丢弃采集开始至接收间隔达到 30 ms 的旧帧，连续 100 ms 没有有效样本则保持并结束会话 |
| 限速跟随样本超时 | 1 s |
| 网页心跳 | 每 250 ms 发送，超过 3 s 保持并结束会话 |
| 从臂缓存刷新检查 | 直跟 200 ms，限速模式启动和更新时 500 ms |
| 主臂输入跳变 | 比较相邻的有效 UART 样本，任一轴变化超过 25° 时保持并结束会话 |
| 真机直跟电机反馈 | 读取异常、缺少电机状态、ID 不符、非有限值或非零故障码会触发保持并结束会话 |
| ROS 状态发布 | `leader/status` 20 Hz，`joint_states`、`control_target`、`control_reference` 默认 60 Hz |

主臂采样与电机发送使用各自的时钟。一次实际记录中，J3 目标依次为 43.8°、38.0°、33.5°，相邻采样变化分别为 5.8° 和 4.5°。发送周期之间可能收到两帧，导致两次发送的差值为 10.3°。直跟采用最新有效整帧，不排队补发，也不再按两次发送间的角度差终止会话。

暂停或故障时清除六轴和夹爪的流目标、速度和加速度，保持缓存当前位置。读错误立即结束活动跟随，采样进程卡住由样本超时处理。控制锁关闭、切离 ROS 面板、页面退出请求停止，断线由后端心跳兜底。保持后，控制器将首条故障及最近至多六帧的序号、采样年龄和主臂角度写入 ROS 日志。网页在当前标签页按 ROS 主机和命名空间保留最近一次故障的时间和原因。

**真机直跟不会因目标和实物位置偏差超过 25° 自动停跟。** 手停后从臂可能继续追赶。暂停时控制器请求保持最近一次完整反馈的位置，实际停稳仍有延迟。停止并释放控制后才可使用其他运动入口。

直跟时，125 Hz MIT 循环读取 RobStride SDK 已收到的电机反馈，供重力补偿、ROS 两次常规轮询之间的状态发布和保持使用。读取原生缓存不新增 CAN 查询，也不更新独立的常规轮询时间。200 ms 检查只覆盖常规缓存刷新。当前 SDK 未提供每个电机的收包时间戳，无法据此确认每个电机的回包年龄。

### 跟随模式如何工作

[RS06 手册第 31 页](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS06/RS06User%20Manual251112.pdf#page=31)给出的控制关系为 `τ = Kp × (目标位置 − 实测位置) + Kd × (目标速度 − 实测速度) + 前馈力矩`。真机保留原有位置映射、Kp、Kd 和重力补偿，通过有限的同向目标速度减小部分阻尼。

- 控制器用映射并限位后的关节目标及主臂的采样时间估算速度。连续两个同向增量都超过 0.15 rad/s 的噪声阈值后才补偿。只对速度估计做平滑，位置不滤波。主臂停止、反向、跳帧，或采样间隔不在 5 至 20 ms（不含 20 ms）时，立即撤掉相应补偿。最近样本年龄达到 20 ms 也会停止补偿，直跟会话仍按原超时处理。
- 从臂必须同向运动且落后。补偿最多为实测速度的 30%，并随剩余位置误差缩小。从臂速度达到主臂估算速度的 1.2 倍时恢复完整阻尼。某轴反馈位置连续 20 ms 不变时，即使缓存还显示非零速度，也撤掉该轴补偿。目标离运动方向的行程末端不足 0.15 rad 时逐步退出，到 0.03 rad 时归零。
- 两臂速度相近时，若按位置偏差计算的补偿仍低于该轴上限，控制器可利用剩余空间保留更多补偿。大偏差时沿用原来的接近速度约束。速度估计的平滑时间常数为 30 ms。持续同向运动时，噪声扣除量从 0.15 rad/s 逐步降到 0.075 rad/s。停止和反向仍由当次原始增量判定。
- J1–J6 的额外 `Kd × v_des` 分量上限依次为 1.2、0.6、3.0、0.9、0.8、0.8 N·m。该上限只约束速度补偿带来的变化。原有电机力矩限制、行程限制、故障检查和 J7 设置不变。
- 跟随面板只订阅 `leader/status`。需要分析延迟时，可独立记录目标、参考和反馈，按[跟随测试](LEADER_TELEOP_TEST_ZH.md#跟随测试)对齐轨迹。

## 4. ROS 接口与代码

真机命名空间 `/rebot_arm_rs`，仿真 `/rebot_arm_rs_sim`。

- `/<ns>/leader/control` 的 LeaderControl 支持 scan、connect、unlock、calibrate、start、start_direct、start_direct_enhanced、pause、resume、stop、disconnect 和 heartbeat。请求含 port、session_id、speed、follow_gripper、absolute、confirm_zero。响应含 success、message、session_id、devices。
- `/<ns>/leader/status`：LeaderStatus，含状态、原因、端口、会话、校准/跟随/暂停标记、样本年龄/频率、七项主臂角度和六轴目标。
- LeaderDevice：端口、描述、序列号、响应 ID、完整性、探测错误。

| 文件 | 用途 |
|---|---|
| leader_policy.py | 映射、样本校验、会话、watchdog |
| leader_response.py | 速度估计、补偿和退出条件 |
| leader_worker.py、leader_teleop.py | 隔离 UART 与 ROS 生命周期 |
| hardware_manager.py | 整帧目标、占用、保持、实时超时检查 |
| motor_passthrough.py、ros_actions.py、ros_services.py | 旧入口仲裁与异常清理 |
| fake_leader_hardware.py、fake_rs_driver.py | 同一会话协议，mock 仅在仿真开放 |
| public/js/ros/rebot-leader-ui.js、css/leader-teleop.css | 卡片、状态、心跳、中英文 |
| index.html、rebot-ros-ui.js、service-worker.js | 入口、冲突阻止、缓存更新 |
| requirements-rs-leader.txt、scripts/setup_rs_leader.sh | 可选依赖、接口/controller 重建 |

controller 文件在 rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/；网页在 reBotArm_simulator-RS/public/。

## 5. 验证范围

在仓库根目录运行以下离线测试。测试替换电机发送函数，主臂进程使用 `mock`，无需连接串口或 CAN。

```bash
source scripts/rs_env.sh
python3 -m pytest -q rebotarm_ros2_RS/src/rebotarmcontroller/test/{test_leader_*.py,test_teleop_acquire.py,test_feedback_cache.py}
node --test reBotArm_simulator-RS/scripts/{leader-model,leader-teleop,ros-namespaces}.test.js
```

测试覆盖一比一映射、三种启动请求、快速反向、暂停后重新对齐、单轴零位滤波、缺包与无效反馈处理、相邻样本跳变、两帧合并发送和控制权释放。模拟主臂以 2 rad/s 在 200 ms 内转动 0.4 rad。采样与发送时钟在 200 ms 同时触发且采样在先时，直跟参考已达 0.4 rad，1 rad/s 限速参考为 0.192 rad。这些数值只描述软件参考。实物响应需比较同一时间戳的参考和关节反馈。

安装 MuJoCo 且仓库中有 RS 模型时，`test_leader_response.py` 还会用相同姿态和力矩范围模拟 J3 以 0.5 和 1 rad/s 匀速往返，比较补偿前后的滞后、运动误差、过冲和停稳偏差。该测试关闭接触，不包含实际串口、CAN 时延和外部负载。

安装、测试顺序和排障见 [LEADER_TELEOP_TEST_ZH.md](LEADER_TELEOP_TEST_ZH.md)。

## 6. Leader 模型预览

连接后在 Leader 卡片内显示 FashionStar 官方浏览器控制台的 **Star Arm 102-LD** 模型（九个 STL，含手柄和指环）。来源为 [官方控制台](https://fashionstar.com.hk/wiki/zh/software/robot-arm/data/102-web-controller/Browser_SDK/) 的 LD 模型目录；原始 URDF、逐文件 URL/哈希和来源说明保存在 `public/models/leader-arm102/`。模型资源约 5 MB，使用本地路径并加入 PWA 缓存。

`public/js/ros/leader-model.js` 复用 THREE / URDFLoader，消费已有 LeaderStatus 的七轴角度。显示使用官方 LD 方向映射（J4 反向），手柄倍率 1、左右指环相反运动，与从臂的夹爪 ×6 映射独立。适配 URDF 仅修正本地网格路径、按官方配置启用 J5、添加右指环 mimic。显示不截断 URDF 限位，不发送 ROS 指令。

连接并进入 ROS 面板时按需加载。读取到有效样本时更新姿态，显示样本达到 300 ms 或网页断线时冻结最后姿态并提示，主动断开后隐藏。支持拖动旋转、滚轮或双指缩放、方向键及重置视角。

新增 `node --test scripts/leader-model.test.js` 四项检查，覆盖角度方向/手柄倍率、整圈归一化、无效输入拒绝、九个网格引用及来源哈希。浏览器检查九个网格全部加载、八个可动关节角度、断线冻结/断开隐藏、桌面与手机布局；本机 mock 全流程通过且无资源加载错误。官方映射也要求实物零位与方向核对，当前没有完成真机姿态验收。
