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
    C -->|常规轮询目标 20 Hz| D[60 Hz ROS JointState]
    C -->|直跟时复用 125 Hz MIT 循环读取的缓存| D
    D --> E[关节反馈不节流 · 夹爪反馈节流 80 ms]
    E --> F[自适应低通]
    F --> G[反馈死区]
    G --> H[32–120 ms 显示插值]
    H --> I[Three.js 实线真机模型]
    J[用户目标] --> K[半透明目标影子]
```

实线模型表示反馈，半透明模型表示尚未到达的目标。网页 TCP 示教回放时仅绘制实线模型，夹爪进度和关节反馈不会重新开启残影。其他动作的关节误差小于 0.025 rad、夹爪误差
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

**Leader 遥操作**　主臂 UART 进程以 100 Hz 为目标采样，按每个舵机的实际回包判定通信是否正常。若某个运动轴接近零点时被 SDK 滤波保持，首次会对该轴补读。控制器收到有效整帧后直接更新六轴目标，网页只负责会话操作、心跳和显示。125 Hz MIT 循环取最新目标作为参考，保留重力前馈。点击「跟随模式」后，真机控制器按 UART 采样时间估算主臂速度，在从臂同向运动且仍落后时提供[有限速度补偿](LEADER_TELEOP_ROS_PLAN_ZH.md#跟随模式如何工作)。仿真按位置直跟。两者都使用 1:1 位置映射，J7 独立限速。

Leader 面板仅订阅 `leader/status`。页面的机械臂镜像继续使用 `joint_states`。控制器保留 `control_target` 和 `control_reference` 话题，供独立采集和排障使用。

两次常规轮询之间，直跟时的关节状态使用 MIT 循环从 SDK 读取的最近完整反馈。该读取不新增 CAN 参数查询，也不延长常规轮询的超时。ROS 消息时间戳表示状态发布时间，无法据此得出每个电机的实际收包时间。排查停手追赶时，先比较目标与参考，再比较参考与反馈。详见 [Leader 控制权与超时](LEADER_TELEOP_ROS_PLAN_ZH.md#3-控制权与超时)。

### 2.1 真机腕部相机的标定与抓取

真机网页通过 [WristVision](rebotarm_ros2_RS/src/rebotarm_msgs/srv/WristVision.srv) 调用
`/rebot_arm_rs/vision/wrist`。相机节点从正在预览的外接 USB 设备复用完整帧。
订阅默认相机时，网页先解析到该设备的独立话题。腕部安装可在没有关节反馈时检查棋盘。固定安装还可手动输入基座坐标、标定和建图。
每个页面、设备实例和安装方式分别保留临时计算结果、预览路径与确认状态。腕部采样独立持久化。每台设备仅一份已验证的标定生效，重新标定后原点位失效。

- **重力补偿采集**　真机腕部标定面板通过 `gravity_compensation/start` 和 `gravity_compensation/stop` 切换模式。每次只请求一次，核对服务结果和同一连接上新收到的 `arm_status`。开启时要求已使能、允许网页控制且无其他操作占用。停止时不依赖相机，不进入示教回零流程。重力补偿生效且反馈有效时，展开面板按空格执行一次与「采集一组」相同的 `sample` 请求。长按或上一组尚未返回时不排队。刷新页面只读取状态和采样记录，不自动发送切换指令。
- **配对**　使用图像和 `joint_states` 的 ROS 时间戳，图像年龄小于 360 ms，最近的关节样本与图像相差不超过 45 ms。至少检查拍照前 300 ms 的六轴稳定性，关节变化超过 0.003 rad 则拒绝。
- **续采**　[腕部采样文件](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/wrist/samples.py)按 ROS 命名空间和相机标识隔离。RealSense 使用 USB 序列号的摘要，其他相机沿用设备键。每次采集或撤销通过临时文件原子替换 `usb_<相机标识>.samples.json`，保存模型版本、棋盘设置、分辨率、每组 `base_T_tcp` 和 54 个角点。网页读取 `sample_revision`，编辑时通过请求的 `revision` 回传，拒绝过期页面的修改。清空、撤销至零或复核保存成功后移除采样文件。未复核的解、图像和操作授权不落盘。
- **标定**　[腕部标定模块](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/wrist/calibration.py) 采用 [OpenCV 的手眼变换约定](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)。以 `A_T_B` 表示从 B 到 A 的变换，固定棋盘满足 `base_T_board = base_T_tcp × tcp_T_camera × camera_T_board`。TCP 为 URDF 的 `gripper_end`，相机坐标向右、向下、向前。联合优化镜头参数、安装位姿和棋盘位姿后，独立复核通过才写入设备专属文件。
- **单目识别**　取棋盘平面并扣除板厚，用实测物块尺寸将上下轮廓投影至图像，拟合位置和朝向。输出采用基座坐标系、米和弧度。单目识别使用单色轮廓，不依赖 MuJoCo 场景或深度图。
- **执行**　相机服务只返回测量结果和预览路径。规划使用本地 Pinocchio 模型，避免调用会设置控制目标的 `move_to_pose_ik`。确认时和夹爪预张开后均重新检测，对比原目标、起始关节和参数版本。网页在控制锁允许时分段提交 `FollowJointTrajectory` 和夹爪命令。仅在夹爪开口符合夹持条件后抬升，仍须人工核实抓取结果。

[打印、采集、复核与实机测试步骤](USER_MANUAL_ZH.md#腕部手眼标定与抓取)

### 2.2 真机一句话收纳

在真机目标下，[网页助手](reBotArm_simulator-RS/public/js/rebot-llm.js)只将完整的收纳指令送入视觉流程，不将收纳请求发送到仿真 MCP 或模型。需要同时打开助手的「允许控制真机」并在视觉面板单独允许本轮。视觉面板的一次授权在两分钟内有效，开始收纳时消耗。切换相机、断线、隐藏网页或修改设置后需要重新授权。

1. **示教**　[腕部服务](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/wrist/service.py)通过 `storage_observe` 记录实测 J1 至 J6，通过 `storage_slot` 用正运动学求收纳中心 XY，保存颜色、形状和尺寸。`storage_remove` 按索引删除。文件与 USB 设备和已复核标定绑定。更新点位产生新版本，旧页面提交的请求会被拒绝。
2. **识别**　[收纳模块](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/wrist/storage.py)检查视野和间距，为每件物块分配独立空位。单目按颜色匹配，RGB-D 还核对形状和实测尺寸。规格匹配且中心偏差不超过 8 mm 才计为已在位。`storage_preview` 仅在观察位运行，检查全部抓放路径，不能直接用预检结果执行。单独返回观察位时，网页通过 `storage_view` 获取空载路径，只提交这段轨迹，结束后重新预检。
3. **执行**　`storage_begin` 计算到观察位的空载路径。`storage_scan` 从新图像生成一件物块的完整抓放路径。`storage_confirm` 和预张开后的 `storage_recheck` 分别核对新画面、起始关节、点位和标定版本。搬运中保持夹爪竖直，按桌面最高处、物块尺寸和夹持高度留出间隙。网页持续检查控制权、画面、关节和夹爪反馈。
4. **放置与复核**　`storage_release` 仅读取静止关节，核对是否到达原计划的放置位。网页检查夹持反馈后才会下发张开命令。原路退出并返回观察位后，`storage_verify` 确认这一件已到位且其余物块没有变化，再进入下一次扫描。每一步都校验相机实例、页面会话和单次有效的版本号。相机节点不控制电机。

离线集成测试在加载工作区环境后运行 `python3 reBotArm_simulator-RS/scripts/check-wrist-storage-ui.py`，依赖 Python Playwright 和 Chromium。测试拦截全部浏览器网络请求，用合成图像和关节反馈调用真实的视觉回调和 RS 运动学，无需启动 ROS 节点或真机。

### 2.3 真机 RGB-D 三维桌面

1. **成对采集**　[CameraHub](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/usb_camera.py) 只在有订阅者时打开一条 [D435/D435i 采集管线](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/realsense.py)，供网页预览和测量共用。
   - 部分相机通过 USB 报告芯片序列号。节点把 USB 序列号与 SDK 的相机序列号、芯片序列号和固件更新标识比对。仅在唯一匹配时用对应的相机序列号开流，随后复核设备身份。
   - 按 [RealSense 对齐示例](https://github.com/realsenseai/librealsense/blob/master/wrappers/python/examples/align-depth2color.py)配置 640 × 480 彩色与 Z16 深度，使用实际深度单位并对齐至彩色像素。缺帧、重复、过期或时间差超过 25 ms 时，丢弃整对数据并在同一条管线上继续等待。首对有效帧的等待上限为 5 秒，后续每次为 1.5 秒。超时后清除快照，释放设备并重试。
   - 彩色、米制深度、镜头参数和时间以同一个快照交给服务。深度失效时不切换单目定位。
2. **坐标变换**　腕部模式使用 `base_T_tcp × tcp_T_camera`。固定模式使用[三点基座配准](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/wrist/fixed.py)，从 A、B 和桌高得到 `base_T_board`，以 C 核对。用镜头参数、棋盘角点投影与局部深度联合拟合 `camera_T_board`，得到 `base_T_camera = base_T_board × inverse(camera_T_board)`。第二次观测复核后保存。两种模式都将彩色像素和同帧光轴深度[反投影为三维点](https://dev.realsenseai.com/docs/projection-in-intel-realsense-sdk-20)，再变换到基座。
3. **测量与定位**　[桌面重建](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/wrist/depth.py)以 RANSAC 和内点最小二乘拟合近水平桌面。可见区域边界与标定桌高偏差不得超过 5 mm。仅在收到稳定反馈时排除高度超过 100 mm、与机器人连杆包围盒一致的回波，被遮住的像素不能计为空位。分割桌面以上的连通区域，拟合水平顶面并与独立彩色轮廓核对，输出中心、朝向、桌高和长宽高。收纳位投影区至少 90% 的像素须实测为平面。规划使用本次测得的平面与最高物块，执行前后复核新帧。
4. **三维显示**　`depth_scene` 只读现场，返回缩略点云、桌面边界、物块和标注图。点云最多 19,200 个点，每点 9 字节，依次为小端 int16 基座 XYZ 毫米和 sRGB 三通道。位图保留网格索引和拟合物块区域。网页映射为 Three.js 的 `(x,z,-y)`，仅连接连续的相邻有效样本，支持切换表面与彩色点云。快照不创建仿真碰撞体，不产生控制命令。选中物块后，`plan`、`confirm` 和 `recheck` 分别重新取帧。收纳时每轮 `storage_scan` 和 `storage_verify` 都会重新建图。

离线验证可执行以下命令。测试通过合成深度、软件设备和内存中的 rosbridge 消息转换检查两种安装方式，不会打开实体相机或发送硬件指令。

```bash
source scripts/rs_env.sh
python3 -m pytest -q rebotarm_ros2_RS/src/rebotarmcontroller/test/test_{realsense,wrist_depth}.py
python3 reBotArm_simulator-RS/scripts/check-wrist-storage-ui.py --camera fixed
python3 reBotArm_simulator-RS/scripts/check-wrist-storage-ui.py --camera wrist
python3 reBotArm_simulator-RS/scripts/check-wrist-storage-ui.py --camera gravity
```

### 2.4 本地助手的单次真机动作

真机页的普通聊天与运动授权相互独立。`/api/llm/hardware-chat` 只向本机 `/hardware-chat` 传入当前文本和当前标签页最近三轮纯文字对话。服务端重建固定的用户和助手角色，不读写仿真历史，不调用工具。回复只作为文字渲染，不参与指令解析。模型不可用时不会转发到云端。

若旧网页服务已识别本地 Qwen，但聊天路由返回 HTTP 404，本机页面可从 `/api/mcp/config` 读取 `textAgentUrl`，在当前对话内直连该助手的 `/hardware-chat`。页面和助手地址都必须是回环地址，禁止重定向。远程页面、超时和推理失败均不会触发直连。新版网页代理将助手端缺少路由的情况标记为 `agent_outdated`，避免重复提交。

1. **授权**　[对话界面](reBotArm_simulator-RS/public/js/rebot-arm-chat.js)将「允许控制真机」绑定当前对话和 WebSocket，不写入浏览器存储。只有 `/rebot_arm_rs`、网页控制已打开、硬件已使能且控制循环正常、无冲突任务并且六轴与夹爪回传均在 350 ms 内时，才能打开开关。查询和本地记录姿态无需运动授权。
2. **识别**　[本地解析器](reBotArm_simulator-RS/public/js/rebot-arm-commands.js)只处理完整的单句。部分口语表达经受限转换后还要由本机 Qwen 复核类别。复核时，网页只向 `/api/llm/hardware-intent` 提交本条原文。代理只访问回环地址的 `/hardware-intent`，不使用普通 `/chat`、云端、历史或 MCP。模型无权补充参数、确认或发送目标。
3. **预览**　[规划器](reBotArm_simulator-RS/public/js/rebot-arm-plan.js)使用实际反馈和已加载的 RS URDF。仅测量起点允许 0.005 rad 的关节边界误差。TCP 路径按不超过 4 mm 和 2° 的间隔采样，用网页逆运动学求解，检查关节范围、相邻解连续性和采样点的 TCP 高度。不会调用可设置真机目标的 `move_to_pose_ik`，也没有现场避障能力。30 秒内点击确认才会提交当前预览。起点偏差超过 0.008 rad 或夹爪开口偏差超过 1.5 mm 时，预览作废。
4. **执行**　[ROS 适配层](reBotArm_simulator-RS/public/js/ros/rebot-ros-ui.js)只提交一次 `/rebot_arm_rs/assistant/follow_joint_trajectory`。六轴按 `joint1` 至 `joint6` 排列，夹爪单动只传 `gripper`，姿态同时改变开口时带第七轴。夹爪总开口 0–100 mm 对应电机位置 0–5 rad。[控制器](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/assistant_motion.py)校验轴名、路点、时间、限位、当前状态和实测起点，以单调三次 Hermite 插值生成参考，六轴限速 0.25 rad/s，J7 限速 1 rad/s。动作不负责使能或切换电机模式。
5. **监控**　控制器约每 80 ms 在动作反馈的 `header.frame_id` 中发送本次随机值，网页经 `/rebot_arm_rs/assistant/heartbeat`（`std_msgs/msg/String`）原样回传。首次回复前不接管运动，2 秒无回复则退出。运行中按控制器单调时钟检查，距上次已应答的随机值发出超过 0.5 秒就中止。主动取消、跟踪超差、轮询中断、故障或失去控制权也会中止。此机制检测页面通信中断，不提供身份认证或硬件急停。原有视觉收纳是独立流程，未使用这个专用动作接口。
6. **复核**　控制器要求参与运动的轴连续稳定至少 150 ms。网页在动作成功后另等一次六轴及夹爪回传，核对参与轴的关节误差不超过 0.012 rad、开口误差不超过 1.5 mm。失败不重发，也不回退到普通轨迹或低层电机话题。

[使用方法和指令示例](USER_MANUAL_ZH.md#本地助手控制真机)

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

「仅最终位置」在网页 TCP 和重力补偿示教中共用同一套回放逻辑。`initial_joints` 保存初始姿态的六个关节角，未设置时为零位，`waypoints` 只保存终点。连接 ROS 后，「用当前姿态」和回放起点使用最近 500 ms 内的完整六轴反馈。每次回放依次执行「当前姿态 → 初始姿态」和「初始姿态 → 终点」，每段请求 3 秒。已在初始姿态时跳过第一段。真机收到第一段成功结果后才会提交第二段。停止、失去控制权或第一段失败都会阻止后续动作。夹爪只响应终点记录。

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

### 3.1 循环播放取放路径

网页按「中位就绪 → 左侧抓取 → 检测 → 前方工作 → 右侧放置」循环，每轮只执行一次中位就绪。启动时选定离线预览或 ROS 控制。离线预览以本地动画完成为准。连接 ROS 时，每段使用单次预设的平滑轨迹，真机等待动作成功，仿真走低层指令时等待最后一帧发出。

由于夹爪单独控制，网页还要等轨迹结束后的新反馈。六个关节各自误差不超过 0.025 rad，夹爪开口误差不超过 3 mm，才进入下一段。反馈须在最近 350 ms 内到达。若 2 秒内未确认到位、轨迹失败、连接中断或控制锁关闭，退出循环。

点击「停止」会清除循环、目标角、夹爪待发指令和残影渲染状态。旧动作迟到的进度和返回值不能启动下一段，也不能清除新一轮的目标。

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
