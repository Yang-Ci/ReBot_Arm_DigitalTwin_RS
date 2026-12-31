# reBot Arm B601-RS 网页控制台

该目录提供 B601-RS 的 Three.js 网页模型和 ROS 2 控制面板。
它与仓库中的 `rebotarm_ros2_RS` 使用同一份 RS
[URDF、分色网格与相机](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/RS/README.md)。单独分发网页时，请将 `reBot_Arm_description/` 和 `reBotArm_simulator-RS/` 放在同一父目录下。

## 当前能力

| 能力 | 状态 |
| --- | --- |
| RS Three.js/URDF/STL | 可用 |
| 可切换腕部相机 URDF | 无相机 / UVC 32×32 · ET-S231 / RealSense D405 / RealSense D435i / Orbbec Gemini 2 |
| RS ROS 2 Fake Driver | 可用，命名空间 `/rebot_arm_rs_sim` |
| RS 真机 ROS 2 Controller | 可用，命名空间 `/rebot_arm_rs` |
| 新版 `JointPosVelCmd`/`JointMitCmd` | 已适配 |
| RS 网页夹爪命令量程 | 0–100 mm 对应电机 0–5 rad |
| RS URDF 模型参数 | 总质量 6.5503 kg，每侧手指 55.9 g，单指滑动行程 0–50 mm |
| RS MuJoCo 动力学 | 可用，启动脚本默认打开 Viewer 与 physics 模式 |
| 从零点执行当前姿态 | 可用，默认回零与目标两段各 2 秒 |
| 目标鬼影生命周期 | 到位或反馈等待超时后自动隐藏 |
| 三色物体抓取环境 | 可用，含俯视相机、检测、IK 与物理抬升验证 |
| MCP/Text 抓取 Agent | 可用，MCP 默认 `http://127.0.0.1:8081/mcp` |
| MotorBridge 直连 | 保留实现，网页入口暂时隐藏。启动时忽略旧的直连偏好 |

## 启动网页

```bash
cd reBotArm_simulator-RS
npm start
```

浏览器访问 `http://localhost:3002`。

同一局域网的 Mac 使用 `http://<Ubuntu-IP>:3002/`。从仓库根目录运行
`./rebotarm start web` 会同时提供网页和 ROS 桥。切换网段后用新地址打开网页，
检查 WebSocket 一栏是否为 `ws://<Ubuntu-IP>:9090`。仅看相机时，打开
`http://<Ubuntu-IP>:3002/?view=cameras`，返回控制台后才会加载 3D 模型。

在右侧「ROS 连接」中选择「RS 仿真」或「RS 真机」，确认地址后点击「连接」。
悬停在目标上可查看命名空间，切换目标前请先断开连接。
模型底栏提供 TCP 坐标、姿态预设和「TCP 拖拽」，收起侧栏后仍可操作。右上角的月亮或太阳图标可切换外观。
点击「自定义」可以命名并保存当前关节角和夹爪开口，或手动输入数值。
自定义姿态保存在当前浏览器中，点击名称可以编辑或删除，点击「调用」才会执行。

悬停或点按视图两侧的关节读数可展开滑块。J1–J6 的单位是度，
J7 的单位是毫米，表示夹爪总开口。选中滑块后用方向键微调，按 Esc 收起。
点击「引导线」查看所有关节的位置，点击「重置视角」恢复从工作台前方看向机械臂的默认取景。

连接 ROS 后，相机预览在宽屏上停靠于视图左上角，窗口较窄时移至侧栏上方或模型下方。
点击预览窗口的关闭按钮即可隐藏，在「视觉」面板勾选「显示相机窗口」即可恢复。
浏览器会记住此设置，隐藏时仍可使用「放大预览」。
拖动标题栏可移动预览，双击标题栏
或点击“停靠”可放回原位。标题栏获得焦点后也可以用方向键移动、Home 键停靠。
在“放大 / 选源”里选择一台或两台相机，返回控制台后仍可边操作边看画面。

局域网访问时，网页优先订阅相机的 `image_preview/compressed` 话题
（`sensor_msgs/msg/CompressedImage`，保持宽高比，最大 320×240）。
勾选“原分辨率”可切回 `image_raw/compressed`。旧版驱动或第三方相机没有预览话题时
仍使用原话题。两路画面独立调节帧率，网络恢复后逐步提速。

网页可在模型下载期间连接 ROS 和查看相机。运动控件等模型就绪后再开放。
网页从 `/api/urdf` 直接读取关节、材质、网格和小齿轮的 `mimic` 关系。当前姿态和目标预览各自驱动小齿轮，见[传动说明](../DEVELOPER_GUIDE_ZH.md#rs-夹爪传动与碰撞)。
网页、RViz 与 MuJoCo 共用[官方 STEP 装配树生成的 42 个显示网格](../reBot_Arm_description/RS/meshes/visual/)。
服务端从 URDF 的 `visual` 节点生成 `/api/visuals-v1` 压缩包，后续通过 ETag 复用。压缩包不可用时按文件加载同一套 STL。

视图上方「图层」里的「腕部相机模型」可以切换四种相机及其支架，默认无相机。刷新后恢复上次
成功选择的型号。切换保留关节姿态、夹爪和示教状态，相机随腕部运动，目标残影同步显示
对应装配。加载失败时保留原装配，可以重新选择重试。

D405、D435i、Gemini 2 的安装位置来自 `xiehuangbao888/rebot_visual_grasp` 的三份装配 Xacro，
相机本体和光学坐标系使用 RealSense / Orbbec 描述包。UVC 支架由官方 STEP 文件生成，
32×32 mm 板卡和镜头参考 Seeed ET-S231 120°，孔距为 28×28 mm。镜筒和板载元件按照片近似还原。
资源已随项目保存，无需在浏览器运行 ROS 或 Xacro。
这个选择器更改网页模型；ROS 相机图像话题仍由已有连接配置决定。
来源、安装参数和 URDF 重新生成方法见
[腕部相机资源说明](https://github.com/Yang-Ci/reBot_Arm_description/blob/5fab472592feef003388ba0cb098b778276b48e4/Camera/README.md)。

## 独立浏览器仿真

可在 [reBot_RS_Sim](https://github.com/Yang-Ci/reBot_RS_Sim) 使用独立的浏览器 MuJoCo 演示。

## 启动安全仿真

先在仓库根目录构建 ROS 2 工作区：

```bash
./scripts/setup_rs_workspace.sh
```

然后启动 RS Fake Driver、MuJoCo 动力学 Viewer、抓取 Agent 和 rosbridge：

```bash
./scripts/start_rs_sim.sh
```

网页选择「RS 仿真」（命名空间 `/rebot_arm_rs_sim`），填写 `ws://<Ubuntu-IP>:9090` 并连接。收到
`fake_rs_pos_vel` 状态后，网页会自动允许仿真控制。

网页自然语言助手另开终端启动：

```bash
export DEEPSEEK_API_KEY="你的 Key"
./scripts/start_rs_text_agent.sh
```

## RS 真机

真机使用 SocketCAN `can0`，默认控制模式为 MIT。真机脚本设有显式保护：

```bash
export REBOTARM_RS_HARDWARE_CONFIRM=I_UNDERSTAND_RS_WILL_MOVE
./scripts/start_rs_hardware.sh
```

同时启动真机、Fake Driver 和 rosbridge：

```bash
export REBOTARM_RS_HARDWARE_CONFIRM=I_UNDERSTAND_RS_WILL_MOVE
./scripts/start_rs_dual.sh
```

执行前必须确认 `can0` 配置正确、机械臂工作区无人、物理急停可用。网页真机
模式不会自动打开控制锁。

在 ROS 真机面板点击「安全回零」时，默认保持夹爪开口。勾选「安全回零前先闭合夹爪」后，
J7 先以 `3 rad/s` 为速度上限闭合，确认到位后 J1–J6 再回零。该选项与「断开时自动安全回零并失能」独立设置。

### 重力补偿示教

1. 启动 RS 真机 ROS 2 Controller 与 rosbridge，网页选择“RS 真机”。
2. 连接 rosbridge，收到 `/rebot_arm_rs/joint_states` 后打开控制锁。
3. 在“机械臂示教”区选择“完整路径（按原时间回放）”或“仅最终位置（每段 3 秒）”，再点击
   “重力补偿示教”。网页会请求进入重力补偿，成功后开始记录。
4. 用手轻推机械臂完成需要的轨迹，再点击“结束真机示教”。网页会先退出
   重力补偿，成功后自动执行安全回零。
5. 点击“回放”执行，或点击“导出 / 下载 JSON”保存；之后可用“导入 JSON”
   恢复同一条轨迹。

“完整路径”模式的数据来自 `/joint_states` 的原始 `position`，不做滤波、死区、抽稀或平滑；
时间优先使用 `header.stamp` 的整数纳秒，缺失时才回退到浏览器时钟。导出为
JSON 时保留原始采样值和整数纳秒时间戳。回放时单独生成约 30 Hz 的等间隔采样，平滑编码器噪声，
并从当前姿态引导至示教起点。夹爪按控制器反馈的录制进度下发，详见[回放数据流](../DATA_FLOW_RS_ZH.md)。
录制期间网页滑块、TCP 拖拽和回放命令会被拒绝，避免和人工推动互相抢控制权。

“仅最终位置”也适用于网页 TCP 拖拽示教。该模式只记录最后一个点。每次回放先到“回放初始姿态”
（默认零位），再到示教终点，每段请求 3 秒。已在初始姿态时跳过第一段。可选内置预设、自定义姿态，
或点“用当前姿态”读取六轴角度。设置起点不发送运动指令，前往起点时保持夹爪开口。
终点 JSON 用 `initial_joints` 单独保存 J1–J6 的弧度值，旧文件缺省时使用零位。

导入兼容 `rebotarm_ros_waypoints_v1` 与 `rebotarm_rs_teach_v1`。新格式会校验
关节名、点位数量、数值、时间单调性以及 `ros_stamp` 与 `time_from_start`
的一致性，避免导入被篡改或精度受损的数据。

## ROS 2 接口约定

- 关节位置速度：`/<namespace>/joints/<joint>/cmd/pos_vel`
- 关节 MIT：`/<namespace>/joints/<joint>/cmd/mit`
- 夹爪位置速度：`/<namespace>/gripper/cmd/pos_vel`
- 状态：`/<namespace>/joint_states`、`arm_status`、`gripper/state`
- 网页内部夹爪单位是米；ROS 2 夹爪电机位置单位是弧度。
