# reBot Arm B601-RS 完整使用手册

本手册面向第一次使用本工程的用户，覆盖安装、MuJoCo 仿真、网页控制、视觉抓放、AI
助手、RS 真机、停止恢复和常见故障排查。

> 真机启动前必须清空工作区、固定机械臂、确认急停可用，并先在仿真中验证动作。首次
> 真机测试建议把速度限制在 `0.2–0.4 rad/s`，一次只移动一个关节。

## 1. 系统组成

| 服务 | 默认地址/命名空间 | 作用 |
|---|---|---|
| 网页控制台 | `http://localhost:3002` | 3D、关节、夹爪、视觉和 AI 操作 |
| rosbridge | `ws://localhost:9090` | 网页与 ROS 2 通信 |
| RS 仿真 | `/rebot_arm_rs_sim` | Fake Driver 和 MuJoCo |
| RS 真机 | `/rebot_arm_rs` | RobStride/SocketCAN 控制 |
| MCP Agent | `http://127.0.0.1:8081/mcp` | 机械臂工具和抓取任务 |
| text-agent | `http://127.0.0.1:8082` | 网页自然语言助手 |

常规仿真需要两个终端：终端 1 运行仿真，终端 2 运行网页。自然语言控制再使用终端 3
运行 text-agent。

## 2. 支持环境

- 推荐 Ubuntu 24.04、ROS 2 Jazzy、Python 3.12、Node.js 18+；
- Ubuntu 22.04、ROS 2 Humble、Python 3.10 可用，真机需自行回归；
- 真机总线为 SocketCAN `can0`，波特率 `1 Mbps`；
- 推荐最新版 Chrome、Chromium、Edge 或 Firefox。

## 3. 下载与首次安装

控制 SDK、MuJoCo 模型 XML 和 STL 网格都随主仓库提交。执行以下命令即可下载完整工程。

```bash
git clone https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS.git
cd ReBot_Arm_DigitalTwin_RS
```

在当前机器上的默认目录为：

```bash
cd /home/robot/ReBot_Arm_DigitalTwin_RS
```

先只读检查环境：

```bash
./setup.sh --check
```

安装缺失依赖、创建 Python 环境并构建 ROS 工作区：

```bash
./setup.sh --yes
./rebotarm doctor
```

安装脚本不会覆盖已有 `.env`，也不会重新下载或重置 `rebotarm_ros2_RS/third_party`。如果只需
重建 ROS 工作区：

```bash
./scripts/setup_rs_workspace.sh
```

## 4. 启动完整 MuJoCo 仿真

终端 1：

```bash
cd /home/robot/ReBot_Arm_DigitalTwin_RS
./rebotarm start rs_sim
```

该命令会启动 RS Fake Driver、MuJoCo、桌面物体、俯视相机、颜色检测、MCP Agent 和
rosbridge。看到以下信息表示主要服务已启动：

```text
RS simulation: /rebot_arm_rs_sim
MuJoCo mode: physics
MCP grasp agent: http://127.0.0.1:8081/mcp
rosbridge: ws://0.0.0.0:9090
```

保持终端运行，使用 `Ctrl+C` 正常停止，不要使用 `Ctrl+Z`。

常用选项：

```bash
# 不打开 MuJoCo 原生窗口
REBOTARM_MUJOCO_VIEWER=false ./rebotarm start rs_sim

# 仅运动学跟随；没有物体接触，不能验证物理抓取
REBOTARM_MUJOCO_MODE=kinematic ./rebotarm start rs_sim

# 对比使用 Fake Driver 关节限速 1 rad/s（默认 0 为关闭限速）
REBOTARM_SIM_MAX_JOINT_SPEED=1.0 ./rebotarm start rs_sim

# 确认没有有效任务后，清理残留仿真并重启
./rebotarm start rs_sim --force
```

视觉抓取必须使用默认 `physics` 模式。

夹爪上的 TCP 红点只是末端位置辅助标记，不参与碰撞或物理仿真，也不影响抓放 IK。
默认隐藏；可在相机选择窗口勾选“显示 TCP 红点”，或在 MuJoCo 窗口按 `T` 切换显示/隐藏。
ROS 相机画面保持隐藏该标记。也可以通过
`ros2 param set /rebotarm_rs_mujoco show_tcp_marker true` 显示，改为 `false` 隐藏。

## 5. 启动和连接网页

终端 2：

```bash
cd /home/robot/ReBot_Arm_DigitalTwin_RS
./rebotarm start web
```

浏览器打开 `http://localhost:3002`，然后：

1. 控制目标选择“RS 仿真（`/rebot_arm_rs_sim`）”；
2. ROS WebSocket 填写 `ws://localhost:9090`；
3. 点击连接，等待状态显示在线；
4. 仿真 Fake Driver 会自动允许网页控制。

从局域网其他电脑访问时，将两个 `localhost` 都换为运行服务的虚拟机 IP，例如：

```text
http://192.168.1.20:3002
ws://192.168.1.20:9090
```

## 6. 网页控制功能

网页通过 ROSBridge 连接机械臂。在右侧「控制」面板选择「RS 仿真」或「RS 真机」，检查 WebSocket 地址后点击「连接」。悬停在目标上可查看 ROS 命名空间。连接期间如需切换目标，先点击「断开」。切换目标会重新加载页面，不会自动连接或使能机械臂。

「示教」用于录制和回放，「视觉」用于相机预览和抓放，「工具」提供 ROS 日志和 AI 助手。模型下方的控制栏显示 TCP 坐标、六个内置姿态、「自定义」和「TCP 拖拽」。点击右上角的侧栏按钮可以扩大模型视图，底栏仍可使用。手机竖屏时，连接和控制面板排在底栏下方，向上滑动即可查看。

网页初次打开时跟随系统外观。点击右上角的月亮或太阳图标可切换深浅色，浏览器会记住选择。点击「重置视角」可回到从工作台前方看向机械臂的初始视角，关节与夹爪保持不变。

### 6.1 关节和夹爪

悬停或点按模型两侧的关节读数，展开对应的滑块。选中滑块后可以用方向键微调，按 Esc 收起。点击「引导线」可查看全部对应位置。「图层」里可以隐藏关节控件、显示可达包络或更换腕部相机模型。

- J1–J6 控制六个机械臂关节，微调步长为 0.1°。
- J7 显示两指总开口，范围为 `0–100 mm`，微调步长为 0.1 mm。
- 仿真模式默认开启「镜像 MuJoCo 仿真状态」，网页模型和姿态预设跟随 MuJoCo 实际反馈。
- 真机模式中实线模型表示测量反馈，半透明模型表示命令目标；目标到位或等待超时后，半透明鬼影会自动隐藏；
- 真机模式可设置网页关节速度上限，范围为 `0.05–1.50 rad/s`，首次使用建议 `0.2–0.4 rad/s`；仿真模式隐藏此面板。

#### 姿态预设

从基座向前看，左侧为 +Y，右侧为 −Y。「中位就绪」将手臂抬到正前方，「前方工作」再向前伸约 103 mm。「左侧抓取」和「右侧放置」让夹爪向下倾斜约 70°，停在仿真桌面上方约 109 mm，后续可用 TCP 拖拽微调。「检测」让腕部相机朝向桌面中部。「零位」将六个关节收拢至 0°。

**切换预设也会改变夹爪开口。** 连接 ROS 后，网页按最大关节角变化计算切换时间，生成 30 Hz 平滑轨迹，夹爪同步开合。抓放预设只移动到固定姿态，自动识别和抓放请使用「视觉」面板。

![六个姿态预设的仿真效果、基座坐标系下的 TCP 位置和夹爪开口](docs/images/rs-presets.png)

#### 自定义姿态

1. 调好模型姿态，等运动结束后点击底栏「自定义」。首次打开会直接进入「新建姿态」。已有预设时，点击列表下方的「新建姿态」。
2. 输入名称，核对自动读取的 J1–J6 角度和 J7 夹爪开口。也可手动输入角度（°）和开口（mm），再点击「保存」。保存不会触发运动。
3. 点击列表中的姿态名称可改名、修改数值或删除。想用当前模型覆盖旧姿态时，点击「读取当前姿态」，再点击「保存」。
4. 点击「调用」会按内置预设的方式切换姿态和夹爪开口。连接真机且已允许控制时，这一步会发送运动指令。动作进行中可点击「停止」。

<img src="docs/images/rs-custom-pose.png" width="420" alt="新建姿态窗口，可填写姿态名称、六个关节角和夹爪开口">

自定义姿态保存在当前浏览器中。通过不同主机名、协议或端口访问时，列表相互独立。刷新页面会保留列表，不会自动调用姿态。

#### 测量 J7 角度与夹爪实际开口

[标定脚本](scripts/calibrate_rs_gripper.py) 只订阅本机真机控制器的 `/rebot_arm_rs/gripper/state`，使用 `JointMotorState.position` 的电机角度。网页开口和 `joint_states` 中的手指位移都经过换算，不能用作实测值。脚本不使能、不调零、不切换模式、不发运动指令，也不会修改配置。

真机 ROS 2 控制器已运行时，在同一台电脑另开终端，从仓库根目录运行以下命令。

```bash
source scripts/rs_env.sh
python3 scripts/calibrate_rs_gripper.py
```

1. 核对话题来自目标真机，确认角度随实际开合变化。有多个机械臂时用 `--topic /实际命名空间/gripper/state` 选择。驱动可能重复发布缓存值，消息数不代表独立的 CAN 读数。
2. 用原有控制方式调整开口。先移走量具并让手远离夹点，待夹爪静止且不会意外动作再测量。用卡尺内测量爪轻触两侧对应的硅胶面，每次选同一位置，避免压缩软垫。不要为了测机械极限修改限位或顶住挡块。
3. 默认按张开方向记录。在同一稳定位置按回车，保持不动约 0.6 秒，看到角度后输入卡尺量得的**两指总净开口，单位 mm**。脚本使用该窗口内的电机角度中位数，保留峰峰值和状态码。读数有漂移时直接回车跳过。`u` 撤销上一点。
4. 建议在现有可用范围内从小到大取 6–10 点，再输入 `c`，在相近角度从大到小复测。`o` 切回张开记录。这些按键只改变标签。输入 `q` 结束。若能在现有范围内测得接近 5 rad 的点，请保留实际角度，勿将其强制记为 5。
5. 每确认一点就写入 `calibration/rs_gripper/<时间戳>/points.csv` 和 `fit.json`。结果包括实测范围、总开口直线拟合、残差及两个方向在共同区间的拟合差。截距允许非零，5 rad 在实测角度范围内才会显示对应拟合开口。最大采样点不代表机械行程上限。

已有独立的原始角度读数时可用 `python3 scripts/calibrate_rs_gripper.py --manual`，每行输入角度（rad）和总净开口（mm），以空格分隔。用 `python3 scripts/calibrate_rs_gripper.py --fit 路径/points.csv` 可离线重算并打印结果。手动和离线模式只需 Python 标准库。

### 6.2 Pose 和 IK

Pose 输入单位是米：X 向前、Y 向左、Z 向上。输入目标和时长后点击“IK 运动”。目标不可
达时，先提高 Z 或减小水平距离，不要连续快速点击。

### 6.3 使能、回零和失能

- 仿真一般无需手动使能；
- 真机控制器每次重启后需要重新使能；
- ROS 真机面板默认在安全回零期间保持夹爪开口。勾选“安全回零前先闭合夹爪”后，J7 以 `3 rad/s` 为速度上限闭合，确认到位后六轴再回零；
- 「高级控制」中的「从零点执行当前姿态」会记住点击时网页上的 J1–J6，先回到零位，再返回记住的姿态，夹爪开口保持不变。每段默认 `2 s`，已在零位时跳过回零段。
- 选择「RS 仿真」且未连接 ROS 时，可直接在网页预览。若当前和目标均为零位，请先选择「中位就绪」或调节关节。预览中点击「停止」可停在当前画面。真机模式需要连接 ROS 并打开控制锁。
- 非零位失能会先回零并验证，失败时保持使能；
- 网页按钮不是物理急停，真机必须配备可用急停。

### 6.4 重力补偿

真机重力补偿启动时先保持当前测量姿态，再平滑过渡到低刚度增益，避免模式切换突动。
进入重补后可以手动拖动机械臂，夹爪默认进入低阻随动助力：只有检测到手动运动时才施加小力矩，
静止、接近开合限位或超过保护速度时助力为零，无需手动切换夹爪模式。
启动重补前先取下被夹物体，并让手指远离夹点。退出重补后系统自动保持机械臂与夹爪的当前位置；抓取或轨迹动作前应先退出重补。

### 6.5 真机推动示教与平滑回放

真机连接、使能并打开控制锁后，在“TCP 示教”区选择“完整路径”或“仅最终位置”，然后点击“推动 RS 真机示教”。
网页会启动重力补偿，同步记录 J1–J6 和夹爪开口。结束示教后先停止录制和重力补偿，再执行安全回零；
“结束示教回零后的夹爪”可选保持当前开口（默认）或回零后闭合。

完整路径回放会先从当前姿态平滑引导到起点，再将原始反馈时间线重采样到约 30 Hz，使用中心平滑降低编码器噪声。夹爪按控制器返回的轨迹进度回放。如果某一段需要减速，这一段对应的夹爪动作也会顺延。
仅最终位置模式请求 3 秒平滑轨迹。若关节行程较长，控制器会延长执行时间。导出仍保留原始采样；旧版不含夹爪数据的 JSON 也可导入，回放时保持当前夹爪开口。

执行姿态预设、循环路径、示教回放或本页发起的 ROS 关节轨迹时，视图下方会显示「停止」。点击后会停止本地回放，并请求取消本页发起的关节轨迹。
请看关节反馈确认已经停下。这个按钮不能替代硬件急停。
若收到终点超时提示，表示发送完轨迹 2 秒后，关节位置或速度仍未满足到位条件。

### 6.6 网页 TCP 平移与旋转

点击视图下方的「TCP 拖拽」，按钮高亮时，夹爪末端会显示红色 X 轴、绿色 Y 轴和蓝色 Z 轴。再次点击即可退出。

![在工具坐标系中拖动末端的三色箭头和旋转环](docs/images/rs-tcp-gizmo.png)

| 操作 | 效果 |
| --- | --- |
| 拖中心圆点 | 在与屏幕平行的平面内移动末端，姿态可随运动改变。 |
| 拖箭头 | 沿选定轴正向或反向平移，尽量保持起始朝向。 |
| 拖同色圆环 | 以末端为中心绕该轴旋转，尽量保持末端位置。 |
| 选择「基座」或「工具」 | 基座坐标轴固定，工具坐标轴跟随夹爪。切换坐标系本身不会移动机械臂。 |

左下角的 TCP 位置（毫米）和 RPY 姿态（滚转、俯仰、偏航，单位为度）始终相对基座显示。拖动中可查看位置和角度误差。若显示「未到达」，可缩小幅度或调整起始姿态。网页示教也会记录原地旋转，拖拽不会改变夹爪开口。

**真机跟随时，松手后机械臂仍可能继续运动。** 通过 ROSBridge 拖动时，网页连续发送关节目标。松手时若末端尚未到达，网页会继续求解并发送目标，补算窗口约为 1.4 秒。控制器随后仍会追踪最后收到的目标。松手不会发送停止指令，实际停稳时间也可能超过 1.4 秒。

## 7. 视觉识别和抓放

视觉面板显示相机图像、检测数量、目标颜色、抓取宽度和方向。仿真里的检测结果由 MuJoCo 物体状态生成，相机图像供操作者观察。

### 7.1 选择目标

- 红色、黄色、蓝色：锁定指定颜色；
- 自动目标：从当前检测中选择，并尽量避免连续选择同一颜色；
- 无检测结果时，先检查仿真的 `mujoco/object_states` 和颜色检测节点。画面缺失时再检查相机节点。

### 7.2 视觉抓取流程

点击“抓取入仓”后系统串行执行：

1. 锁定本次颜色；
2. 夹爪打开，同时机械臂走安全高位路线；
3. 移到目标上方并垂直对正；
4. 预下探和最终下探；
5. 闭合夹爪并等待接触稳定；
6. 先执行离桌抬升；
7. 根据物体状态反馈确认物体确实升高；
8. 进入安全中转高度并移动到对应颜色的收纳区；
9. 仿真中按物体实际位置对准，确认物体稳定接触桌面后缓慢松爪，再抬起夹爪。

仿真放置时如果缺少实时反馈、无法确认桌面接触或放置位姿不可达，流程会停止并在 ROS
实时日志中说明原因。松爪时物体仍可能因仿真中的接触和重力产生少量位移，日志会显示
松爪期间的位移和最终落点偏差。

仿真中再次抓取已放入收纳区的同一物体时，会采用适合该位置的抓取姿态；如果目标姿态
不可达，流程会停止并在 ROS 实时日志中说明原因。

动作中再次点击不会启动并发 ROS 请求。页面会显示“已排队下一步”，当前动作结束后只
执行最后一次排队请求，避免 rosbridge 服务调用超时。

### 7.3 连续抓取不同物体

夹住黄色后选择蓝色并点击抓取时，流程是：在当前安全高度松开黄色，清除旧夹持状态，
直接走高位路线到蓝色，再执行蓝色抓取。不会返回黄色位置下探。

### 7.4 放置物体

“放置物体”只对已成功抓取并通过抬升验证的物体有效。系统会移动到原位置上方、下探、
打开夹爪，再抬回安全高度。没有已夹持物体时会明确提示，不会进入虚假的“放置中”。

### 7.5 夹爪与物体之间的空隙

网页和 MuJoCo 显示相同的四块 RS 硅胶垫。仿真中每块垫的接触余量为 0.15 mm，
闭合时刚性接触面止于两指中面。若夹住物体后仍有几毫米空隙，请先对照 MuJoCo 中的物体位置和
网页收到的两指位置，检查反馈是否同步。切换腕部相机时，机身和支架的碰撞体也会同步切换。

## 8. AI 助手

网页按钮只能连接 text-agent，不能自动启动虚拟机中的 Python 服务。

终端 3：

```bash
cd /home/robot/ReBot_Arm_DigitalTwin_RS
export DEEPSEEK_API_KEY='替换成你的 Key'
./scripts/start_rs_text_agent.sh
```

默认使用 DeepSeek `deepseek-flash`。如需切换到其他 OpenAI 兼容服务，设置
`REBOTARM_LLM_BASE_URL`、`REBOTARM_LLM_MODEL` 和 `REBOTARM_LLM_API_KEY` 后再启动。

不要把真实 Key 写入仓库。看到下面的日志表示 8082 已启动：

```text
[text-agent-http] listening on http://0.0.0.0:8082/
```

健康检查：

```bash
curl http://127.0.0.1:8082/health
```

应返回：

```json
{"ok": true, "service": "rebotarm-text-agent"}
```

然后在网页点击“连接 AI 助手”。示例指令：

```text
查询机械臂状态
检测桌面的色块
打开夹爪
移动到 X=0.30 Y=0 Z=0.30
抓取红色物块
安全回零
```

出现 `ECONNREFUSED 127.0.0.1:8082` 说明网页服务器所在系统没有 text-agent 监听：

```bash
ss -ltnp | grep 8082
curl http://127.0.0.1:8082/health
ss -ltnp | grep 8081
```

若 text-agent 在另一台机器，在 `reBotArm_simulator-RS/.env` 设置：

```text
REBOTARM_TEXT_AGENT_URL=http://虚拟机IP:8082
```

修改后重启网页服务。

## 9. RS 真机

### 9.1 启动前检查

1. 清空工作区并固定机械臂；
2. 确认急停立即可用；
3. 检查电机 ID、零位、方向、负载和终端电阻；
4. 先在仿真中完成同一动作；
5. 第一次只做低速单关节测试。

### 9.2 配置 CAN

```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details link show can0
```

### 9.3 启动真机和网页

终端 1：

```bash
cd /home/robot/ReBot_Arm_DigitalTwin_RS
REBOTARM_RS_HARDWARE_CONFIRM=I_UNDERSTAND_RS_WILL_MOVE \
  ./rebotarm start rs
```

终端 2：

```bash
./rebotarm start web
```

网页选择「RS 真机」（命名空间 `/rebot_arm_rs`），连接 `ws://localhost:9090`，打开控制锁并使能。将速度
限制设为 `0.2–0.4 rad/s`，先小幅移动一个关节，确认方向和反馈一致后再测试其他动作。

真机控制器只用 `Ctrl+C` 停止，不要使用 `Ctrl+Z`。启动脚本会处理异常残留控制器，避免
两个进程同时访问 CAN。

#### 真机摄像头预览

将支持 UVC/V4L2 的 USB 摄像头接到 Ubuntu 主机。若 ROS 在虚拟机里运行，先把 USB
设备连接到虚拟机。正常使用 `./rebotarm start rs` 时会同时启动相机节点，无需再启动一个。

只测试画面时，在 Ubuntu 的两个终端分别运行以下命令。此方式不启动机械臂控制器。

```bash
./rebotarm start camera
./rebotarm start web
```

在 Mac 上打开 `http://<Ubuntu-IP>:3002`，选择「RS 真机」，填写
`ws://<Ubuntu-IP>:9090` 并连接。滚动到「真机摄像头」即可预览，无需打开控制锁或使能。
仅启动相机时，机械臂没有关节反馈，网页可能只显示桥接在线。切换腕部相机模型不会切换视频源。

**选择摄像头和双路预览**

在「视觉」面板的「真机摄像头」区域点击「放大预览」。Ubuntu 每两秒检查一次 USB 设备，网页的「来源」
会列出检测到的彩色摄像头，同型号设备可用名称后的 `/dev/videoN` 区分。无需预先指定品牌或编号。
默认按设备编号分配最多两台外接相机。已识别为内置的摄像头会列在菜单中，默认不采集。
例如接入 D435i 和电脑自带摄像头时，第一路默认显示 D435i，第二路在「来源」选
「Integrated RGB Camera」。选择只影响当前网页，刷新页面后恢复默认分配。

换相机后等待列表更新即可。手动选中的设备拔出时显示「摄像头已断开」，
可重新选择，或接回原 USB 口等待恢复。切换 USB 口可能需要重选。
宽屏上两路并排显示，窄屏上下排列。取消勾选设备名称可暂停该路预览。
预览不可见时网页取消订阅，没有订阅者时节点释放设备。按 Esc 或「返回控制台」退出大图。

自动识别适用于 Linux 能读取的 USB V4L2 彩色摄像头。若未列出，请检查 USB 连接、
读取权限、设备占用，使用 `v4l2-ctl --list-devices` 和
`v4l2-ctl -d /dev/video8 --list-formats-ext`（替换为实际编号）确认支持的格式。
需要专用驱动的设备也可通过驱动发布标准 ROS 图像话题，在网页点击「刷新话题」后选择。

**可选：指定默认设备**

如果希望每次启动都固定两个默认话题，可在启动相机或真机前指定设备。例如：

```bash
export REBOTARM_CAMERA_DEVICE=/dev/video8
export REBOTARM_CAMERA_DEVICE_2=/dev/video0
```

也可使用 `/dev/v4l/by-path/` 下的 USB 端口路径。用
`unset REBOTARM_CAMERA_DEVICE REBOTARM_CAMERA_DEVICE_2` 恢复自动分配。
`REBOTARM_CAMERA_DEVICE=off` 关闭真机启动时的相机节点。
`REBOTARM_CAMERA_DEVICE_2=off` 关闭第二路默认分配，仍可按设备选择。

**通过通用 ROS 2 接口查看相机**

启动相机节点和 `./rebotarm start web`，确保两者使用相同的 `ROS_DOMAIN_ID`。
Mac 连接同一局域网，打开 `http://<Ubuntu-IP>:3002/?view=cameras`。
控制台会自动选择真机目标，连接 `ws://<Ubuntu-IP>:9090` 并展开相机预览。
这不会使能机械臂。也可以在普通控制台手动连接 ROS 后点击「放大预览」。
图像与控制共用同一个 rosbridge 端口，每路图像使用单独的 WebSocket 连接。
多路客户端可以同时订阅。能访问该 rosbridge 的客户端也可以调用其开放的服务，
请仅在可信网络中使用。

| 图像来源 | 原始图像 `sensor_msgs/msg/Image` | JPEG 图像 `sensor_msgs/msg/CompressedImage` |
|---|---|---|
| 相机 1 | `/rebot_arm_rs/camera/image_raw` | `/rebot_arm_rs/camera/image_raw/compressed` |
| 相机 2 | `/rebot_arm_rs/camera2/image_raw` | `/rebot_arm_rs/camera2/image_raw/compressed` |

上表为默认话题，仅在相应设备已分配后提供。网页手动选择设备时订阅该设备的独立话题，
不会修改默认话题的分配。订阅 `/rebot_arm_rs/cameras`（`std_msgs/msg/String`）即可获得设备列表。
`data` 为 JSON 数组，包含名称 `name`、路径 `device`、内置标记 `internal`、默认位置 `slot`
和 JPEG 话题 `topic`。去掉话题末尾的 `/compressed` 即为该设备的原始图像话题。
能访问 rosbridge 的客户端可直接订阅列表中的摄像头，包括内置相机，请仅在可信网络使用。

网页默认选择节省带宽的 JPEG。原始图像使用 `bgr8`，适合本机图像处理。每台相机只采集一次，
同一帧的两种格式共用时间戳，仅在有订阅者时生成所需格式。两个 `device` 话题
（`std_msgs/msg/String`）提供设备名称，直接订阅图像无需读取它们。
要查看其他驱动发布的标准图像，在预览中点击「刷新话题」，用下拉框切换来源。
页面支持 JPEG、PNG 和常用 8 位彩色、灰度图像，不显示深度图。

其他客户端可直接连接上述 WebSocket，发送标准 rosbridge 订阅消息。例如订阅相机 1：

```json
{"op":"subscribe","topic":"/rebot_arm_rs/camera/image_raw/compressed","type":"sensor_msgs/msg/CompressedImage","throttle_rate":125}
```

在 Ubuntu 主机上检查原生 ROS 2 接口：

```bash
source scripts/rs_env.sh
ros2 topic list -t | grep '/rebot_arm_rs/camera'
ros2 topic hz /rebot_arm_rs/camera/image_raw/compressed
```

项目默认将 DDS 发现范围限制在本机。跨电脑使用 rosbridge 无需 SSH，也无需在 Mac 上安装 ROS 2。

### 9.4 真机姿态 MuJoCo 跟随

真机控制器运行后，可在新终端执行：

```bash
./scripts/start_rs_mujoco_follow.sh
```

该脚本只订阅 `/rebot_arm_rs/joint_states` 做运动学显示，不打开 SocketCAN，也不向真机发送
力矩命令。

## 10. 停止和恢复

```bash
# 查看管理进程、端口和 CAN
./rebotarm status

# 停止由 rebotarm 管理的网页/rosbridge 子进程
./rebotarm stop
```

前台仿真、网页、AI 或真机进程在各自终端按 `Ctrl+C`。真机异常时优先按物理急停。

## 11. 常见故障

### ROS 未连接

```bash
ss -ltnp | grep 9090
ros2 node list
./rebotarm status
```

远程浏览器不能使用它自己的 `localhost` 连接虚拟机，应填写虚拟机 IP。

### 视觉按钮没有动作

```bash
ros2 topic echo /rebot_arm_rs_sim/vision/color_blocks/detections --once
ros2 topic echo /rebot_arm_rs_sim/mujoco/object_states --once
ros2 service list | grep /rebot_arm_rs_sim/
```

确认 MuJoCo 是 `physics` 模式。按钮显示已排队时等待当前串行动作结束。

### rosbridge 调用超时

如果网页显示在线，但 `/rebot_arm_rs_sim/enable` 超时，检查仿真主机的 rosbridge
日志中是否有 `Write queue full, dropping outgoing message`。这表示发送队列已满，
服务回包可能被丢弃。刷新网页并重新连接。新版网页在同一端口上单独连接相机，
预览移出屏幕时暂停传图，网络拥堵时自动降低预览帧率。关节反馈和颜色识别仍会更新。

```bash
ros2 node list | sort
ps -ef | grep -E 'mujoco_sync|fake_rs|rosbridge' | grep -v grep
```

检查是否重复启动节点。网页已串行化抓取和放置请求，不应同时启动多次 IK 服务。

### 夹爪闭合但物体没抬起

- 确认是 `physics` 模式；
- 检查日志是否显示接触稳定和物理抓取验证通过；
- “夹爪为空”会停止抬升，避免假抓取；
- 黄色圆柱的可见空隙可能来自不可见碰撞垫。

### 网页模型抖动

- 确认只有一个控制器和一个反馈源；
- 检查 `/joint_states` 是否有多个发布者；
- 不要同时运行低层回放和手动连续拖动。

### CAN 无反馈

```bash
ip -details -statistics link show can0
candump can0
```

检查供电、波特率、终端电阻和电机 ID。错误计数持续增加时立即停止测试。

## 12. 本地 SDK 与 MuJoCo 模型边界

父仓库直接跟踪：

```text
rebotarm_ros2_RS/third_party/reBotArm_control_py
Rebot_Arm_description/RS
```

SDK 与[共享模型](Rebot_Arm_description/RS/README.md)由主仓库统一管理。来源基线分别记录在 `rebotarm_ros2_RS/third_party/README.md`
和 `rebotarm_ros2_RS/src/rebotarm_mujoco_rs/README.md`。

SDK 没有修改设备协议、CAN 通信、MIT 发包或电机参数读写。SDK 的 RS 配置指向共享 URDF。RS 笛卡尔轨迹保留速度保护，根据关节空间总行程自动延长过短轨迹，使真机速度不超过约
`0.60 rad/s`。该逻辑已经直接包含在主仓库跟踪的 SDK 源码中。

主工程没有导入原 MuJoCo 工程的 `rebot_b601_rs_sim` 算法、QP 求解器、独立示例或测试。
更新 SDK 或模型时应在父仓库中审查差异并作为普通文件提交，确保一次 clone 就得到完整
可构建工程。

## 13. 验证命令

```bash
source scripts/rs_env.sh
python3 -m pytest rebotarm_ros2_RS/src/rebotarmcontroller/test -q

bash -n setup.sh rebotarm scripts/*.sh
node --check reBotArm_simulator-RS/server.js
node --check reBotArm_simulator-RS/public/js/rebot-sim.js
node --check reBotArm_simulator-RS/public/js/ros/rebot-ros-client.js
node --check reBotArm_simulator-RS/public/js/ros/rebot-ros-ui.js
node --check reBotArm_simulator-RS/public/js/rebot-llm.js
```

排障时保留启动日志、网页 ROS 日志、发生时间、目标颜色、仿真模式及相关 ROS 输出。不要
公开 API Key、Token 或硬件凭据。

## 14. 快速命令表

```bash
./setup.sh --check
./setup.sh --yes
./rebotarm doctor
./rebotarm start rs_sim
./rebotarm start web
./scripts/start_rs_text_agent.sh
REBOTARM_RS_HARDWARE_CONFIRM=I_UNDERSTAND_RS_WILL_MOVE ./rebotarm start rs
./rebotarm status
./rebotarm stop
```
