# reBot Arm B601-RS · 机械臂数字孪生

在浏览器里拖动机械臂末端、录制轨迹，再用 MuJoCo 验证抓取。连接 RobStride 真机后，同一套控制台可以显示关节反馈、对比目标姿态，并通过 ROS 2 控制六轴和夹爪。

[快速开始](#快速开始) · [仿真抓取](#仿真抓取) · [本地 Qwen 和云端 API](#本地-qwen-和云端-api) · [工程与开发](#工程与开发) · [连接真机](#连接真机) · [常见问题](#常见问题)

![B601-RS 网页控制台，右侧为 ROS 连接和机械臂控制，下方为末端坐标、姿态预设和 TCP 拖拽](docs/images/rs-console.png)

*本地预览中的示例姿态。顶部「模型就绪」表示 3D 模型加载完成，ROS 连接状态显示在「控制」面板。收起侧栏后，仍可在底栏查看末端坐标、[保存自定义姿态](USER_MANUAL_ZH.md#自定义姿态)和控制 TCP。*

## 快速开始

| 想做什么 | 启动方式 | 需要的环境 |
| --- | --- | --- |
| 看模型、试关节和末端拖拽 | `node reBotArm_simulator-RS/server.js` | Node.js 18+、支持 WebGL 的浏览器 |
| 验证碰撞、抓取和放置 | `./rebotarm start rs_sim` 和 `./rebotarm start web` | Ubuntu、ROS 2、MuJoCo |
| 用本地 AI 助手抓取 | 在仿真和网页运行时执行 [`./rebotarm start agent local`](#本地-qwen-和云端-api) | 首次下载约 1.1 GB，无需密钥 |
| 预览 USB 摄像头或[三维桌面](USER_MANUAL_ZH.md#d435i-三维桌面) | `./rebotarm start tabletop` | ROS 2、USB 摄像头，无需 CAN。三维预览需要 RGB-D 相机 |
| 控制实体机械臂 | [按真机步骤启动](#连接真机) | ROS 2、SocketCAN、B601-RS |

### 先试网页

```bash
git clone https://github.com/Yang-Ci/reBot_Arm_DigitalTwin_RS.git
cd reBot_Arm_DigitalTwin_RS
node reBotArm_simulator-RS/server.js
```

打开 [localhost:3002](http://localhost:3002)。悬停或点按模型两侧的关节读数即可展开滑块。J1–J6 调整角度，J7 调节夹爪总开口（0–100 mm）。点击「引导线」可同时查看七个关节在模型上的位置。

点击「TCP 拖拽」打开[末端坐标轴和旋转环](docs/images/rs-tcp-gizmo.png)。拖动中心圆点可在视图平面内移动，拖箭头沿单轴平移，拖同色圆环绕该轴旋转。选择「基座」使用固定坐标轴，选择「工具」让坐标轴跟随夹爪。再次点击高亮的「TCP 拖拽」即可退出。

「停止」只在有可中断的运动任务时显示。「图层」里可以开关可达包络、切换腕部相机模型。

本地预览使用 Three.js，桌面和物体只作展示。需要验证接触和抓取时，用 `Ctrl+C` 停止这个网页服务，再启动下方的完整仿真。独立的浏览器 MuJoCo 演示在 [reBot_RS_Sim](https://github.com/Yang-Ci/reBot_RS_Sim) 维护。

### 安装 ROS 2 工作区

推荐 Ubuntu 24.04、ROS 2 Jazzy 和 Python 3.12。安装脚本也支持 Ubuntu 22.04、Humble 和 Python 3.10。以下命令均从仓库根目录运行。

```bash
./setup.sh --check       # 查看缺失的依赖
./setup.sh --yes         # 安装依赖并构建工作区
./rebotarm doctor        # 复查环境和构建产物
```

[控制 SDK](rebotarm_ros2_RS/third_party/README.md) 和 [RS 模型](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/RS/README.md) 随仓库提供。安装会保留已有的网页 `.env`。日常只重建工作区可运行 `./scripts/setup_rs_workspace.sh`。

## 仿真抓取

在两个终端中依次运行以下命令。第一个启动 Fake Driver、MuJoCo 动力学、相机、检测、MCP 和 rosbridge，第二个启动网页并复用已有的 rosbridge。

```bash
# 终端 1
./rebotarm start rs_sim
```

```bash
# 终端 2
./rebotarm start web
```

1. 在 [网页控制台](http://localhost:3002) 的「控制」面板中选择 **RS 仿真**，确认 WebSocket 地址后点击「连接」。悬停在「RS 仿真」上可查看命名空间 `/rebot_arm_rs_sim`。
2. 等待驱动在线，在「视觉」面板确认俯视图显示目标检测框，选择黄色圆柱，点击「抓取入仓」。
3. 观察夹爪是否对正圆柱、物体是否随夹爪离桌，以及松爪后是否落在黄色框内。完整流程见[视觉识别和抓放](USER_MANUAL_ZH.md#7-视觉识别和抓放)。

| MuJoCo 全景 · 查看物体和收纳区 | 腕部相机 · 查看夹指与目标的相对位置 |
| :---: | :---: |
| ![机械臂在黄色圆柱上方，右侧为三色收纳区](docs/images/mujoco-grasp.png) | ![同一姿态下，腕部相机看到两指之间的黄色圆柱](docs/images/mujoco-wrist.png) |

两图由仓库的 [RS 抓取场景](reBot_Arm_description/RS/mjcf/rs_grasp_scene.xml) 在同一姿态下渲染。

### 俯视相机与 YOLOE 抓取

仿真采用 [reBot_RS_Sim 的三类 YOLOE-11s 分割模型](https://github.com/Yang-Ci/reBot_RS_Sim/tree/80271950ded184cfcbf5e5dddadd7bd6a17899f4/web_mujoco/public/yolo)。[权重和许可说明](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/models/yolo/README.md)随仓库提供。ROS 2 节点用 ONNX Runtime 在本地 CPU 上推理，网页和 MCP 共用结果，无需外部推理服务。

| 抓取前 · 完整桌面和三类目标 | 入仓后 · 返回观察位重新检测 |
| :---: | :---: |
| ![YOLOE 检出的红色方块、蓝色长方体、黄色圆柱](docs/images/mujoco-yolo.jpg) | ![三个物体放入对应收纳区后再次检测](docs/images/mujoco-yolo-stored.jpg) |

上图来自实际 ROS 检测预览。俯视相机位于基座坐标系 `(0.34, 0, 0.78) m`，垂直向下，垂直视场角 70°，640 × 480 画面覆盖整张桌面和三个收纳区。模型给出类别、置信度和掩码，程序利用同帧深度和标定估计中心与朝向。抓取前会移开夹爪并用新图像复核。夹紧后用物理反馈验证抬升和落点。真机可使用 [D435i 三维桌面](USER_MANUAL_ZH.md#d435i-三维桌面)或[单目腕部相机](USER_MANUAL_ZH.md#腕部手眼标定与抓取)。

升级已有工作区时运行一次 `./scripts/setup_rs_workspace.sh`，重启 `./rebotarm start rs_sim` 并刷新网页。用 `./rebotarm doctor` 可检查模型校验值和 CPU 推理环境。

<details>
<summary><strong>无窗口运行和切换相机</strong></summary>

以下命令各自替代终端 1 的默认启动命令。

```bash
REBOTARM_MUJOCO_VIEWER=false ./rebotarm start rs_sim   # 保留动力学，关闭原生窗口
REBOTARM_MUJOCO_MODE=kinematic ./rebotarm start rs_sim # 只验证运动学与接口
REBOTARM_START_AGENT=false ./rebotarm start rs_sim     # 关闭 MCP 服务
```

数字孪生默认不装腕部相机。[相机加载器](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/wrist_cameras.py)支持在 MuJoCo 窗口中按 `C` 或用选择器切换型号，机身、支架、碰撞体和光学位姿随之更新。选「无相机」可卸下装配并关闭腕部画面，俯视图保持可用。查看 [UVC32、D405、D435i 和 Gemini 2 的装配图](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/Camera/README.md)。

选装相机后，在网页「视觉」中开启「显示相机窗口」和「显示腕部画面」，可同时查看俯视图和夹指近景。物理仿真开启镜像后，网页会跟踪三个物块的位置和旋转。橙色点表示碰撞，绿色点表示两指夹持，物块离桌后显示「已抓起」。左下角显示 MuJoCo 反馈的法向力。

</details>

## 本地 Qwen 和云端 API

### 本地运行

完成上方的 [ROS 2 工作区安装](#安装-ros-2-工作区)，保持 `./rebotarm start rs_sim` 和 `./rebotarm start web` 运行。在同一台 Ubuntu 主机的**第三个终端**进入仓库根目录，执行以下命令。

```bash
./rebotarm start agent local
```

首次启动会下载 [Qwen3-1.7B Q4_K_M](https://huggingface.co/unsloth/Qwen3-1.7B-GGUF/blob/main/Qwen3-1.7B-Q4_K_M.gguf) 和 [llama.cpp 的 Ubuntu x86-64 版本](https://github.com/ggml-org/llama.cpp/releases/tag/b13742)，共约 1.1 GB。下载后校验 SHA-256，默认保存在 `~/.cache/rebotarm/llm/`。也可提前运行 `./rebotarm setup local`。准备完成后可离线运行，使用 CPU，无需 GPU 或 API 密钥。

1. 等待终端显示 `Qwen 已就绪` 和 `listening on`，保持终端开启。浏览器打开 [控制台](http://localhost:3002)，在「控制」中连接 **RS 仿真**。
2. 进入「工具 → AI 助手」，点击「连接 AI 助手」。标题下方显示 **本地 · Qwen3-1.7B** 即可对话。右上角的双箭头可展开聊天区，按 `Esc` 收起。
3. 点「检测桌面」查看物体，再发送「请把桌子上的蓝色长方体提起来，保持夹持」。回复里会给出实测抬升距离，下方显示模型用时和含运动的总用时。点开耗时行，看到 `LLM → MCP · pick_color` 即可确认模型参与了抓取。
4. 夹爪还夹着物体时，直接说「放到收纳仓里面」。助手会读取仿真中的夹持状态，把手里的物体放进同色框，并报告落点距中心多少毫米。想放回抓取前的位置，可点击「视觉 → 放置物体」。

也可以**一句话抓放**。在 RS 物理仿真中发送「把蓝色长方体抓起来放到蓝色框里」。已在框内的物体会跳过抓取。只说「放到蓝色框里」时，助手只会放置已夹住的蓝色物体。夹爪为空或颜色不符时不会动作。

上述收纳指令和「抓取红色方块」「检测桌面的色块」都直接调用 MCP，网页会注明「快捷指令 · 未调用模型」。本地 Qwen 负责理解其他自然语言指令，YOLOE 识别物体并复核落点，MuJoCo 验证夹持、抬升和落桌状态。按 `Ctrl+C` 结束助手时，由它启动的本地推理进程也会退出。

![用本地 Qwen 对话，查看 YOLOE 检测结果并夹起蓝色长方体](docs/images/mujoco-yolo-agent.jpg)

### 云端或双模式

在第三个终端按 `Ctrl+C` 停止原助手。在 Bash 中输入 [DeepSeek API](https://api-docs.deepseek.com/zh-cn/) 密钥，输入时不回显。密钥只配置在运行助手的终端。

```bash
read -rsp 'DeepSeek API Key: ' DEEPSEEK_API_KEY
echo
export DEEPSEEK_API_KEY
./rebotarm start agent cloud
```

若希望在网页切换，用 `./rebotarm start agent both` 替换最后一行。重新连接助手后默认使用本地 Qwen，点击「AI 助手」标题下方的模型名即可选择云端 API。切换会开始新对话。选择云端时，请求可能包含指令和工具返回值。相机图像始终交给本地 YOLOE 处理。本地模型异常时不会自动转到云端。

可通过 [助手健康检查](http://127.0.0.1:8082/health) 查看可用模型。自定义 API、离线安装和排查步骤见 [Agent 说明](rebotarm_ros2_RS/src/rebotarm_agent/README.md) 和 [AI 助手手册](USER_MANUAL_ZH.md#8-ai-助手)。

## 工程与开发

下图展示默认的 ROSBridge 控制路径。实线表示命令和任务流，虚线表示真机或仿真状态经 rosbridge 返回网页的路径。

<details open>
<summary><strong>控制架构与模块索引</strong></summary>

```mermaid
flowchart TB
    Move["关节滑块 · TCP 拖拽"] --> Web["网页控制台<br/>Three.js · 解析雅可比 · DLS"]
    Teach["示教录制与回放"] --> Web
    Web --> Bridge["rosbridge · WebSocket 9090"]
    Bridge -->|真机| HW["ROS 2 真机控制器<br/>/rebot_arm_rs"]
    Bridge -->|仿真| Sim["ROS 2 仿真接口<br/>/rebot_arm_rs_sim"]
    HW -->|连续目标| Stream["在线平滑"]
    HW -->|轨迹动作| Path["Hermite 校时与采样<br/>真机 100 Hz"]
    Stream --> Control["HardwareManager<br/>125 Hz MIT 控制"]
    Path --> Control
    Leader["Arm102 主臂"] -->|六轴直跟| Control
    Control --> Motors["控制 SDK · SocketCAN<br/>RobStride 电机"]
    Sim -->|位姿或轨迹| Task["仿真任务服务器<br/>TCP 逆解 · Hermite 60 Hz"]
    Sim -->|关节命令| Fake["Fake Driver · 100 Hz"]
    Task --> Fake
    Fake --> Physics["MuJoCo · 250 Hz 同步"]
    Motors -.->|电机反馈| Feedback["ROS 2 状态话题"]
    Physics -.->|仿真状态| Feedback
    Feedback -.->|更新画面| Web
    Physics --> Camera["俯视 RGB-D 相机"]
    Camera --> Detector["YOLOE 分割与三维定位"]
    Detector --> Web
    Detector --> Agent["MCP 抓取工具"]
    Physics -.->|夹紧后验证抬升| Agent
    Agent -->|任务请求| Sim
```

| 责任 | 入口 |
| --- | --- |
| 统一启动、环境检查、进程管理 | [rebotarm](rebotarm) · [setup.sh](setup.sh) · [启动脚本](scripts/) |
| RS 模型、碰撞分片和相机 | [目录与加载流程](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/RS/README.md) · [整臂 MJCF](reBot_Arm_description/RS/mjcf/rs_arm.xml) · [ROS 安装包](rebotarm_ros2_RS/src/rebotarm_description/) |
| 关节、惯量、零件分色和夹爪传动 | [共享配置](reBot_Arm_description/RS/config/rs_model.json) · [分色流程](DEVELOPER_GUIDE_ZH.md#零件分色与装饰片) · [统一导出](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tools/build_rs_finishes.py) |
| 提供网页、URDF 和网格资源 | [server.js](reBotArm_simulator-RS/server.js) · [mesh-bundle.js](reBotArm_simulator-RS/mesh-bundle.js) |
| 末端正逆运动学、工作空间采样、拖拽与示教 | [tcp-kinematics.js](reBotArm_simulator-RS/public/js/tcp-kinematics.js) · [tcp-gizmo.js](reBotArm_simulator-RS/public/js/tcp-gizmo.js) · [rebot-sim.js](reBotArm_simulator-RS/public/js/rebot-sim.js) |
| ROS 消息收发、目标选择、命令节流和反馈显示 | [rebot-ros-client.js](reBotArm_simulator-RS/public/js/ros/rebot-ros-client.js) · [rebot-ros-ui.js](reBotArm_simulator-RS/public/js/ros/rebot-ros-ui.js) |
| ROS 消息、服务和动作定义 | [rebotarm_msgs](rebotarm_ros2_RS/src/rebotarm_msgs/) |
| 真机状态机、命令仲裁、MIT 发送和重力补偿 | [hardware_manager.py](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/hardware_manager.py) · [motor_passthrough.py](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/motor_passthrough.py) |
| 连续目标平滑、轨迹校时及动作执行 | [motion_profiles.py](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/motion_profiles.py) · [trajectory_profiles.py](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/trajectory_profiles.py) · [ros_actions.py](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/ros_actions.py) |
| 仿真位姿求解、动作执行与录制 | [kinematics.py](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/kinematics.py) · [task_server.py](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/task_server.py) |
| 仿真关节驱动与动力学同步 | [fake_rs_driver.py](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/fake_rs_driver.py) · [mujoco_sync.py](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/mujoco_sync.py) |
| 仿真相机、YOLOE 分割与定位、USB 预览 | [scene_camera.py](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/scene_camera.py) · [yolo_rgbd.py](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/yolo_rgbd.py) · [scene_detector.py](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/scene_detector.py) · [usb_camera.py](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/usb_camera.py) |
| 主臂采样和遥操作 | [leader_worker.py](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/leader_worker.py) · [leader_teleop.py](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/leader_teleop.py) · [联调手册](LEADER_TELEOP_TEST_ZH.md) |
| 抓取工具和自然语言任务 | [MCP 服务](rebotarm_ros2_RS/src/rebotarm_agent/rebotarm_agent/rebotarm_mcp_server.py) · [文本助手](rebotarm_ros2_RS/src/rebotarm_agent/rebotarm_agent/rebotarm_text_agent.py) |
| 模型、控制参数和 MoveIt | [RS URDF](reBot_Arm_description/RS/urdf/reBot_Arm_RS.urdf) · [硬件配置](rebotarm_ros2_RS/src/rebotarm_bringup/config/rebotarm_hardware.yaml) · [MoveIt 配置](rebotarm_ros2_RS/src/rebotarm_moveit_config/) |

</details>

<details>
<summary><strong>拖拽、仿真逆解、回放和遥操作怎样计算</strong></summary>

| 输入 | 计算过程 | 如何验证 |
| --- | --- | --- |
| TCP 拖拽 | 中心圆点使用位置雅可比和自适应阻尼最小二乘法。箭头与圆环同时求解位置和四元数姿态误差，遵守 URDF 关节限位。 | 切换基座与工具坐标系，拖动各轴箭头和旋转环，观察位置与角度误差。仅提交 J1–J6 的结果，夹爪开口独立控制。 |
| 网页连续目标 | 关节滑块使用 30 ms 阻尼，最高 60 Hz 发布。真机以 125 Hz 生成参考，默认加速度上限 4 rad/s²，加加速度上限 30 rad/s³。 | 依次对比 `control_target`、`control_reference` 和 `joint_states`。 |
| MuJoCo 位姿目标 | 以夹爪实际抓取点为 TCP，通过 `mj_jac` 计算解析雅可比。给出姿态时同时求解旋转误差。 | [运动学测试](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/test/test_kinematics.py) 对比正解与完整仿真计算，并用有限差分检查雅可比。 |
| 真机完整示教 | 网页按约 30 Hz 等间隔重采样，保留首尾点。控制器批量计算各轴的单调三次 Hermite 曲线，比较端点与段内速度极值，只延长超速区段。 | 完整路径回放按 1.20 rad/s 校时，普通轨迹和仅终点回放按 0.60 rad/s。换向处该轴速度归零，录制停顿保留。 |
| Arm102 遥操作 | 点击「跟随模式」后，主臂以 100 Hz 为目标采样，J1–J6 按 1:1 映射。真机 125 Hz MIT 循环取最新目标和电机反馈，保留重力前馈并自动进行有限的速度补偿。夹爪单独限速。 | [首次联调](LEADER_TELEOP_TEST_ZH.md)先预览并核对方向，再缓慢小幅试动。停手后从臂仍可能继续运动。 |

**回放时间怎么算？** 真机和仿真共用同一套轨迹校时和采样代码。以 [1 秒轨迹测试](rebotarm_ros2_RS/src/rebotarm_mujoco_rs/test/test_task_trajectory.py) 为例，J1 从当前位置开始，每隔 1/30 秒增加 0.01 rad。31 个路点对应 30 段，仿真按 60 Hz 发出含首尾的 61 个参考点。回调晚到时跳过过期参考，保留终点。

**夹爪什么时候动？** 网页按[控制器反馈的轨迹进度](rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/trajectory_feedback.py)触发夹爪动作。某一段从 0.5 秒延长至 1.5 秒，原定在这段末尾闭合的夹爪也会等到 1.5 秒再闭合。

**怎样确认完成？** 真机按 100 Hz 更新轨迹参考，由 125 Hz 的 MIT 循环发送电机指令。轨迹结束后若 2 秒内位置或速度仍未达标，动作返回失败。仿真动作返回成功表示参考点已发完，实际姿态看仿真关节反馈。网页「停止」可请求取消本页发出的关节轨迹。详见[数据流与反馈](DATA_FLOW_RS_ZH.md)。

</details>

<details>
<summary><strong>开发验证与测试命令</strong></summary>

网页测试只依赖 Node.js。轨迹算法测试需要 Python、NumPy 和 pytest，可独立于 ROS 运行。

```bash
node --test reBotArm_simulator-RS/scripts/*.test.js
(cd rebotarm_ros2_RS/src/rebotarmcontroller && python3 -m pytest -q test/test_trajectory_profiles.py)
```

安装 MuJoCo、SciPy 和 pytest 后，可在 ROS 工作区外检查模型一致性、碰撞与仿真逆解。

开发工具和模型测试集中在 [reBot_Arm_description](https://github.com/Yang-Ci/reBot_Arm_description)。下面的 `MODELS` 指向与数字孪生仓库并列的完整模型仓库。只运行仿真时，项目已包含所需模型。修改模型后，同步 `RS/` 和 `Camera/` 的运行文件再构建 ROS 工作区。

```bash
git clone https://github.com/Yang-Ci/reBot_Arm_description.git ../reBot_Arm_description  # 首次获取
MODELS=../reBot_Arm_description
```

```bash
python3 "$MODELS"/tools/build_rs_finishes.py --check
python3 -m pytest -q "$MODELS"/tests
(cd rebotarm_ros2_RS/src/rebotarm_mujoco_rs && python3 -m pytest -q test/test_kinematics.py)
```

在已构建的 ROS 2 工作区执行控制器和仿真测试。

```bash
source scripts/rs_env.sh
python3 -m pytest -q rebotarm_ros2_RS/src/rebotarmcontroller/test
cd rebotarm_ros2_RS
colcon build --symlink-install
colcon test --packages-select rebotarmcontroller rebotarm_mujoco_rs
colcon test-result --verbose
```

测试入口包括 [TCP 求解与拖拽](reBotArm_simulator-RS/scripts/tcp-kinematics.test.js)、[轨迹插值与速度峰值](rebotarm_ros2_RS/src/rebotarmcontroller/test/test_trajectory_profiles.py) 和 [MuJoCo 模型一致性](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/tests/test_rs_model_consistency.py)。

</details>

## 连接真机

确认机械臂已固定、工作区清空、急停可用，检查机械零位和负载。下面的启动命令会连接实体设备。首次测试建议设置 0.2–0.4 rad/s，小幅移动单个关节，核对方向和反馈。

```bash
# 终端 1，配置 1 Mbps 的 SocketCAN 并启动控制器
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details link show can0

REBOTARM_RS_HARDWARE_CONFIRM=I_UNDERSTAND_RS_WILL_MOVE ./rebotarm start rs
```

在另一个终端运行 `./rebotarm start web`。网页选择 **RS 真机**，核对 `/rebot_arm_rs` 和关节反馈后，再允许网页控制并使能。实线机械臂表示反馈，半透明影子表示目标。

- **回零**默认保持夹爪开口。勾选「安全回零前先闭合夹爪」后，系统先确认 J7 闭合，再执行六轴回零。断开时是否回零并失能由独立选项决定。
- **同步显示**可另开终端运行 `./scripts/start_rs_mujoco_follow.sh`，让 MuJoCo 按真机反馈更新姿态。
- **停止**在控制器所在终端按 `Ctrl+C`。避免用 `Ctrl+Z` 挂起占用 CAN 的进程。`./rebotarm stop` 只处理启动器托管的网页和 rosbridge 进程。

**和本地助手聊天**  在网页服务所在主机的项目目录另开终端，运行 `REBOTARM_AGENT_HTTP_HOST=127.0.0.1 ./rebotarm start agent local`。等 Qwen 就绪后，进入「工具 → 真机助手」点击「打开助手」，可以直接聊天和追问，无需连接或使能真机。

**本地助手控制真机**  在真机助手里先发送 **机械臂状态**。确认网页控制已打开、机械臂已使能并空闲，再打开 **允许控制真机**。发送「回到中位就绪」「J2 转到 45 度」「末端向左移动 2 厘米」或「夹爪张开 30 毫米」，核对预览和现场后逐次确认。关闭开关可请求停止。详见[指令与使用边界](USER_MANUAL_ZH.md#本地助手控制真机)。

**腕部相机抓取**  在「RS 真机 → 视觉」打开[手眼标定](USER_MANUAL_ZH.md#腕部手眼标定与抓取)。将 [A4 棋盘格](reBotArm_simulator-RS/public/rs-handeye-a4.pdf) 按 100% 打印并固定在桌面。采集至少 12 组不同腕部姿态，换一个姿态复核并保存。填入单色物块的实测尺寸，按编号选择物块，预览目标残影后再确认是否抓取。单件抓取抬升后保持夹持。

**D435i 三维桌面**  运行 `./rebotarm start tabletop`，在「RS 真机 → 视觉」选择带 RGB-D 标记的 D435i。使用标准腕部支架时，可选「腕部 D435i · URDF 免标定」并点击「扫描桌面」，无需棋盘。无关节反馈时可旋转查看局部点云。连接真机后，单件抓取还需通过桌面检查和实测位置复核。切到真机启动流程前先执行 `./rebotarm stop`。D435 和 D435i 也可使用[腕部或固定俯拍标定](USER_MANUAL_ZH.md#d435i-三维桌面)。批量收纳需要已复核的标定。

**真机一句话收纳**  在「视觉 → 一句话收纳」[示教观察位和各色收纳位](USER_MANUAL_ZH.md#真机一句话收纳)，预检后允许本轮执行。在「工具 → 真机助手」打开「允许控制真机」，发送 **帮我把桌子上的物块都收纳起来**。机械臂逐件抓放，每次返回观察位，用新画面核对落点。收纳指令在当前网页处理，无需启动 Qwen 或仿真 Agent。只适用于同一桌面上完整可见、已配置尺寸的物块和独立平放位置。

<details>
<summary><strong>双路 USB 预览与局域网访问</strong></summary>

将 USB 彩色相机或 D435/D435i 接到运行 ROS 的主机。真机启动时会一起启动相机节点。只看画面时，在两个终端分别运行 `./rebotarm start camera` 和 `./rebotarm start web`，无需使能机械臂。在「RS 真机 → 视觉 → 抓取图像源」可选择并记住指定的外接相机。

打开 [双路预览](http://localhost:3002/?view=cameras)，在每幅画面下方选择来源。其他设备访问时把 `localhost` 换成 Ubuntu 主机的 IP。网页端口为 `3002`，rosbridge 端口为 `9090`。参见[真机摄像头预览](USER_MANUAL_ZH.md#真机摄像头预览)。

ROS 2 节点发现范围默认是 `LOCALHOST`。只有其他电脑上的 ROS 节点也需要直接加入 ROS 图时，才需在相关终端设置 `REBOTARM_ROS_DISCOVERY_RANGE=SUBNET`。

</details>

<details>
<summary><strong>重力补偿与当前 RS 模型</strong></summary>

网页请求 `/rebot_arm_rs/gravity_compensation/start` 后，`HardwareManager` 从测量缓存读取关节角，调用 SDK 的 `compute_generalized_gravity()`，再经 MotorBridge 和 SocketCAN 发送力矩。沿用 ROS 控制器已有的连接，避免重复开启 SDK 控制循环。

真机默认以 20 Hz 刷新测量缓存、60 Hz 发布 ROS 状态、125 Hz 发送 MIT 命令。进入重力补偿时增益平滑过渡，J7 默认低阻随动，退出后保持位置。配置和默认增益见 [rebotarm_hardware.yaml](rebotarm_ros2_RS/src/rebotarm_bringup/config/rebotarm_hardware.yaml)。

质量、惯量和关节限位来自 [B601-RS 实测 URDF](https://github.com/Yang-Ci/reBot_Arm_description/commit/f0243460beaf7a76298ef412d61f00a3df15d520)，总质量 **6.5503 kg**，每侧手指 **55.9 g**，单指行程 **0–50 mm**。

URDF、网页、RViz 和 MuJoCo 共用[官方 STEP 装配树生成的 42 个显示网格](DEVELOPER_GUIDE_ZH.md#零件分色与装饰片)，保留黑色底板、8 片银色装饰片和夹爪的独立运动件。[查看渲染图](docs/images/rs-step.png)。

MuJoCo 依据 RS STEP 生成 379 个底座与连杆碰撞分片，保留底板安装槽、J3 卡箍圆角、腕部支架间隙和电机台阶。[查看碰撞模型前后对比与姿态扫描结果](DEVELOPER_GUIDE_ZH.md#整臂碰撞与机构复核)。

J1 至 J6 已按官方 STEP 的电机轴线对齐。旧模型的 J1 偏心约 1.045 mm，升级后建议复核按基座坐标保存的抓取点和手眼标定。[查看轴心校正与复测结果](docs/RS_GRIPPER_MAPPING_ZH.md#j1-旋转轴心偏差)。

J7 当前按 **0–100 mm 总开口对应 0–5 rad 电机角度** 换算。实际净开口待量产机复核，详见[夹爪开口与电机角度核对单](docs/RS_GRIPPER_MAPPING_ZH.md#j7-夹爪开口与电机角度)。

夹爪由一个电机驱动两根反向齿条。下图隐藏外壳，用黑点标出小齿轮的转角。MuJoCo 的掌座、两指、齿条和四块硅胶垫共使用 113 个 RS 碰撞分片。[查看碰撞图和传动参数](DEVELOPER_GUIDE_ZH.md#rs-夹爪传动与碰撞)。

![RS 小齿轮驱动两根齿条反向运动](docs/images/rs-pinion.gif)

URDF 和 MJCF 由同一套关节、惯量、材质与 STEP 几何数据分别导出。网页、控制 SDK、RViz 和 MoveIt 共用[一份 URDF](reBot_Arm_description/RS/urdf/reBot_Arm_RS.urdf)。ROS 2 在安装时转换网格路径。机械臂与四款腕部相机合计 74 个 STL。参见[模型目录与生成流程](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/RS/README.md)和[模型更新步骤](DEVELOPER_GUIDE_ZH.md#更新-rs-模型)。

</details>

## 常见问题

| 现象 | 先检查什么 |
| --- | --- |
| 模型已加载，ROS 仍显示离线 | 运行 `./rebotarm status` 查看端口。确认 WebSocket 指向运行 rosbridge 的主机，如 `ws://localhost:9090`。 |
| 网页目标在动，机械臂没跟上 | 确认目标命名空间。仿真看 `/rebot_arm_rs_sim/mujoco/joint_states`，真机看 `/rebot_arm_rs/joint_states`。 |
| 能看到桌面，抓取没有反馈 | 确认已启动 `rs_sim` 的 `physics` 模式。确认 `vision/color_blocks/detections` 的 `source` 为 `yolo-rgbd`、`status` 为 `ok`，目标被遮挡时点击「返回观察位」。 |
| 升级后旧脚本收不到消息 | 真机前缀从 `/rebotarm` 改为 `/rebot_arm_rs`，仿真从 `/rebotarm_rs` 改为 `/rebot_arm_rs_sim`。同步修改订阅和录包配置，重新构建后重启服务。 |

更多资料见[使用手册](USER_MANUAL_ZH.md)、[开发者手册](DEVELOPER_GUIDE_ZH.md)、[控制与反馈数据流](DATA_FLOW_RS_ZH.md)、[DM 与 RS 对比](DM_RS_COMPARISON_ZH.md)和[网页控制台说明](reBotArm_simulator-RS/README.md)。
