# reBotArm RS Agent

该包把 DM 版本的 MCP/Text Agent 接入 B601-RS 仿真接口。默认命名空间是
`/rebot_arm_rs_sim`，运动工具默认保持锁定；仓库的 `start_rs_sim.sh` 只在安全仿真中
使用 `motion_mode:=allow`。

## RS 适配

- Agent 对外使用夹爪总开度 `0~100 mm`。
- ROS RS 驱动内部使用夹爪电机位置 `0~5 rad`，Agent 会自动换算。
- `pick_color` 使用 RS 专用 TCP 偏移、俯视姿态和抓取高度。
- 仿真从 `/rebot_arm_rs_sim/vision/color_blocks/detections` 接收 YOLOE RGB-D 目标。可用 `detect_blocks` 查看置信度、中心、偏航角和采集时刻。
- `pick_color` 会先移到观察位，再使用新图像复核位置和方向。若目标丢失、检测过期或移动超限，就停止下探。
- 夹紧后通过 MuJoCo 物理反馈验证两指夹持、脱离桌面、抬升至少 35 mm，水平偏差不得超过 30 mm。`pick_color` 成功后保持夹持。`store_color` 和网页「抓取入仓」会继续完成放置。
- 收纳区中的物体使用单独的可达抓取姿态，IK 不可达时停止。

## 网页对话

在仓库根目录打开三个终端，分别运行以下命令。先按[主仓库快速开始](../../../README.md#快速开始)完成 ROS 2 安装。

```bash
# 终端 1，启动仿真、相机、YOLOE 和 MCP
./rebotarm start rs_sim
# 终端 2，启动网页
./rebotarm start web
# 终端 3，启动本地 Qwen 和文字助手
./rebotarm start agent local
```

等终端出现 `Qwen 已就绪` 和 `listening on` 后，打开[控制台](http://localhost:3002)，在「控制」连接 RS 仿真。进入「工具 → AI 助手」点击「连接 AI 助手」。标题下方应出现「本地 · Qwen3-1.7B」。右上角双箭头可放大聊天区。[查看对话示例](../../../docs/images/agent-chat.png)

1. 点「检测桌面」，核对三件物体的颜色、中心坐标和置信度。坐标在网页中以毫米显示，在 MCP 结果中以米表示。
2. 发送「请把桌子上的蓝色长方体提起来，保持夹持」。点击回复下的耗时行，检查 `LLM → MCP · pick_color`、`target.source`、`grasped` 和 `verified_lift_m`。模型用时是本轮所有推理请求的合计，服务端总用时还包括 MCP 通信、检测、动作和复核。
3. 确认抬升后发送「放到收纳仓里面」。助手从 `get_robot_status` 读取夹持颜色，在同色框上方下放，确认接触桌面后松爪。工具记录中 `steps` 以 `resume_hold` 开始。若要放回抓取前的位置，点「视觉 → 放置物体」。
4. 发送「帮我把红色的物体收纳起来」。助手会读取最新的俯视相机检测结果，抓起红块并放到红色收纳区。确认物体稳定落桌后才会松爪。回到观察位后，检查 `MCP · store_color` 中的 `final_target`、`verified_placement` 和 `placement_error_m`。再次发送相同指令，物块仍在对应区域时会返回 `already_stored=true` 并跳过抓取。

收纳只支持已启用运动的 RS 物理仿真。可以直接说「把蓝色长方体抓起来放到蓝色框里」，也可以先说「抓取蓝色方块」，再说「放到蓝色框里」。这些指令直接调用 MCP，页面显示「未调用模型」。只说目的地时，夹爪为空或颜色不符都会停止，后者会保持夹持。助手重连后仍以仿真的夹持状态为准。

### 一句话收纳整桌物块

直接发送「帮我把桌子上的物块都收纳起来」或「全部收纳」，终端可用 `/store all`。无需预先点击「检测桌面」。更新后重启仿真、网页服务和助手，刷新控制台即可看到逐件进度。

- 助手调用一次 `store_all`。每一轮都获取新的 YOLOE RGB-D 图像，先核对已在同色收纳区的物块，再从可见的待收物块中选择置信度最高的一件。仿真反馈用于核对物块数量、夹持和落点。
- 机械臂每次只抓一件。松爪并确认物块稳定落桌后，机械臂回到观察位，再次识别桌面。最后复核所有收纳区。展开聊天中的耗时行可查看每件物块的 `results` 和最终检测 `final_detections`。
- 开始时夹爪须为空。若目标遮挡、出现同色歧义、抓取失败或落点无法确认，助手会停止并说明此前已确认的物块。检查现场后可以再次发送「全部收纳」，已在位的物块会跳过。

「检测桌面的色块」「抓取红色方块」「机械臂状态」等快捷指令可直接调用 MCP。记录中 `via=builtin` 表示快捷指令，`via=llm` 表示由语言模型选择。模型只选择视觉动作和颜色。MCP 负责轨迹和物理复核，失败原因见 `failed_step`。

## 本地和云端

| 第三个终端的命令 | 用途 |
| --- | --- |
| `./rebotarm start agent local` | 默认方式，CPU 推理，无需密钥。与 `./rebotarm start agent` 相同。 |
| `./rebotarm start agent cloud` | 只启用云端，默认调用 DeepSeek 的 `deepseek-flash`。 |
| `./rebotarm start agent both` | 同时启用两种方式。默认本地，点击网页「AI 助手」下的模型名可切换。 |

切换启动方式前，先在第三个终端按 `Ctrl+C`，等待旧助手和它启动的本地模型退出。云端需要在同一终端设置 `DEEPSEEK_API_KEY`。用其他兼容 Chat Completions 和工具调用的服务时，设置以下三个环境变量，再执行 `cloud` 或 `both` 命令。

```bash
export REBOTARM_LLM_BASE_URL='https://your-provider.example/v1'
export REBOTARM_LLM_MODEL='your-model'
read -rsp 'API Key: ' REBOTARM_LLM_API_KEY
echo
export REBOTARM_LLM_API_KEY
./rebotarm start agent both
```

将示例中的服务地址和模型名替换为服务商提供的值。密钥只在终端输入。选择云端后，模型请求可能包含用户消息和工具结果，YOLOE 仍在本机处理图像。两种模式的对话相互独立，切换后会清空当前对话并保留机械臂状态。本地推理出错时不会转发到云端。

[服务状态](http://127.0.0.1:8082/health)列出可用的模型和默认选择。网页经 `/api/llm/chat` 转发到文字助手的 `POST /chat`。传入 `text` 和可选的 `provider`（`local` 或 `cloud`），首条消息设置 `reset=true`。返回的 `timing.model_ms`、`timing.model_calls` 和 `timing.total_ms` 可用于比较延迟。8082 端口的独立 Dashboard 用于调试 MCP。旧入口 `./scripts/start_rs_text_agent.sh` 保留自动选择逻辑，未设置模型服务和密钥时只提供快捷指令。

## 真机助手

选择 RS 真机后，网页使用[本地助手的真机控制流程](../../../USER_MANUAL_ZH.md#本地助手控制真机)，不复用仿真对话、模型选择器或 MCP 工具。网页直接解析明确指令。需要普通聊天或口语识别时，在网页服务所在主机运行 `REBOTARM_AGENT_HTTP_HOST=127.0.0.1 ./rebotarm start agent local`，等 Qwen 就绪后即可聊天。「允许控制真机」只用于运动授权。

普通聊天使用 `POST /hardware-chat`，仅接受 `text` 和可选的 `history`。历史最多三轮，每轮为一对 `user` 和 `assistant` 文本，由当前网页临时维护。输出只包含文字或错误，不提供工具。仿真页仍走 `/chat`，本地模型无需连接仿真 MCP 就能回答普通闲聊。

网页代理通过 `GET /hardware-intent` 检查本地模型是否可用。只有已通过网页解析的口语变体才会提交到 `POST /hardware-intent`。该接口只接收 `{"text":"…"}`，用本地模型分类，回复仅含是否成功和类别。网页独立读取关节、方向、数值和单位。两者不一致时不生成预览。未启用本地模型时，明确指令仍可使用。模型端没有真机执行接口。

## 离线准备

Ubuntu x86-64 上的首次本地启动会使用 `curl` 和 `tar` 下载并校验约 1.1 GB 的文件。也可以在联网时提前执行 `./rebotarm setup local`，等待 `SHA-256 OK`。默认缓存为 `~/.cache/rebotarm/llm/`。如果设置了 `XDG_CACHE_HOME`，则使用它下面的 `rebotarm/llm/`。

要迁移到已安装 ROS 2 工作区的离线电脑，把以下两个文件复制到目标缓存目录，保持原文件名。然后在目标主机执行 `./rebotarm setup local`，从本地压缩包解压运行程序并校验模型。

- [Qwen3-1.7B-Q4_K_M.gguf](https://huggingface.co/unsloth/Qwen3-1.7B-GGUF/blob/d7f544eead698dbd1f15126ef60b45a1e1933222/Qwen3-1.7B-Q4_K_M.gguf)，由 Unsloth 提供的 Qwen3 量化权重。
- [llama-b13742-bin-ubuntu-x64.tar.gz](https://github.com/ggml-org/llama.cpp/releases/tag/b13742)，llama.cpp 发布包。

| 可选环境变量 | 作用 |
| --- | --- |
| `REBOTARM_LLM_DIR` | 指定模型缓存目录。准备和启动时使用同一个值。 |
| `REBOTARM_LLAMA_SERVER` | 指向已安装、兼容上述参数的 `llama-server` 可执行文件。其他 CPU 架构需自行提供。 |
| `REBOTARM_LOCAL_THREADS` | 设置本机推理线程数，默认取逻辑 CPU 数和 4 的较小值。 |
| `REBOTARM_LOCAL_PORT` | 本地模型只监听 `127.0.0.1`，默认端口 18088。端口被占用时可设为 18090。 |

模型路径、版本和校验值见 [local_qwen.py](rebotarm_agent/local_qwen.py)。若校验失败，检查报错路径，移走损坏的文件后重新执行准备命令。若只有助手可以连接而检测失败，请检查仿真终端、MCP 和相机图像。

## 单独调试 MCP

仿真会自动启动 `http://127.0.0.1:8081/mcp`，无需重复启动。仅在单独调试已运行的 RS 仿真时手动启动以下节点。

```bash
source scripts/rs_env.sh
ros2 launch rebotarm_agent rebotarm_mcp.launch.py \
  arm_namespace:=rebot_arm_rs_sim motion_mode:=allow
```

## 主要工具

- `diagnose_ros`：检查抓取链路的 topic、service 和 action。
- `detect_blocks`：读取红、蓝、黄三种物体。
- `pick_color`：执行打开、接近、下降、闭合、抬升及物理验证。
- `store_color` 将指定物块放入同色收纳区，用物理反馈和 YOLOE 复核落点。设置 `held_only=true` 时，工具在获得运动锁后再次确认夹持，禁止从桌面发起新抓取。文字终端也可以发送 `/store red` 完成抓放。
- `store_all` 逐件收纳桌面上的物块。仅在每件物块和最终全景都通过复核后返回 `verified_all=true`。
- `set_gripper_opening_mm`：以毫米控制 RS 夹爪。
- `ik_check`、`move_to_pose`、`move_joints`：IK 和运动控制。
- `record_start`、`record_stop`、`record_replay`：仿真动作录制回放。

不启动 Text Agent 也可以通过任意 MCP 客户端直接调用这些工具。
