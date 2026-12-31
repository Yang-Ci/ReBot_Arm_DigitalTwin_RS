# B601-RS 模型

[整臂 MJCF](mjcf/rs_arm.xml) · [抓取场景](mjcf/rs_grasp_scene.xml) · [机械臂 URDF](urdf/ReBot_Arm_RS.urdf) · [四款腕部相机](cameras/README.md) · [来源与许可](THIRD_PARTY_MODELS.md)

![按官方 STEP 装配树分色的 B601-RS](../../docs/images/rs-step.png)

在 MuJoCo 中直接打开 `mjcf/rs_grasp_scene.xml` 即可查看完整场景。单独嵌入机械臂时使用 `mjcf/rs_arm.xml`，保留相邻的网格和相机目录。日常运行直接读取生成好的资源，无需安装 CAD 工具。

整臂模型和腕部相机资源同步自 [Seeed 官方 B601-RS 模型（a5dc7d8）](https://github.com/Seeed-Projects/reBot-DevArm/tree/a5dc7d8b2c822d90ede0bb0dd4796822a998216d/Rebot_Arm_description/RS)。[抓取场景](mjcf/rs_grasp_scene.xml) 保留本项目的 70° 俯视视场角、摩擦和物块接触参数。

**一套机械臂网格，两个模型入口。** URDF、MuJoCo、网页和 RViz 共用 [42 个分色 STL](meshes/visual/)，覆盖整臂、双指、小齿轮和 M7 转子。四种腕部相机另用 67 个 STL。整套 RS 共 109 个 STL。

## 目录与使用方

```text
RS/
├── urdf/                 机械臂关节、惯量、限位与原始 CSV
├── mjcf/
│   ├── rs_arm.xml        整臂、驱动与约束
│   ├── rs_grasp_scene.xml  引用整臂并加入桌面和抓取物体
│   └── wrist/            相机资源和几何体的两个引用文件
├── meshes/
│   ├── visual/           42 个 STEP 分色网格，URDF 和 MJCF 共用
│   └── collision/        arm.xml、gripper.xml、cameras.xml
├── cameras/              四套装配 URDF、网格、上游源文件和装配图
├── config/
│   ├── rs_model.json     关节、惯量和九种材质的共享配置
│   ├── rs_step.json      STEP 零件、网格、凸包和传动参数
│   └── wrist_cameras.json  相机切换配置
├── tools/                模型生成、导入和碰撞复核
├── tests/                机构、网格引用与碰撞回归测试
└── licenses/             第三方许可
```

<details open>
<summary><strong>模型生成与加载路径</strong></summary>

```mermaid
flowchart TD
  K[官方 URDF] -->|导入关节与惯量| P[rs_model.json · 机构与配色]
  S[官方 STEP 装配树] --> G[按连杆处理零件与碰撞面]
  S -.->|核对六轴原点与方向| P
  P -->|闭合零位| G
  G --> D[rs_step.json · 网格与传动]
  P --> R[共享模型数据]
  D --> R
  R --> U[URDF 导出器]
  R --> M[MJCF 导出器]
  U --> A[ReBot_Arm_RS.urdf]
  M --> B[rs_arm.xml]
  C[腕部相机与支架] -->|装配和碰撞| B
  A --> W[网页与控制 SDK]
  A --> L[ROS 2 · RViz 与 MoveIt]
  B --> T[MuJoCo · 整臂与抓取场景]
```

两个导出器各自读取共享模型数据。URDF 对外部接触保留 40 个精细表面，MJCF 保留底座、连杆和夹爪的 492 个独立凸包。两端的碰撞几何都来自同一次 STEP 装配处理。腕部相机额外提供 120 个可切换的碰撞体。

| 要修改的内容 | 入口 |
| --- | --- |
| 关节轴、限位、质量、质心与颜色 | [rs_model.json](config/rs_model.json) · [导入与共享数据](tools/rs_model.py) |
| 装配树、连杆归属和材质分组 | [STEP 读取](tools/rs_step.py) · [几何处理](tools/rs_geometry.py) · [零件清单](config/rs_step.json) |
| 连杆碰撞与夹爪传动 | [整臂分片](tools/rs_contacts.py) · [夹爪、齿条与小齿轮](tools/rs_gripper.py) · [碰撞复核](tools/check_rs_contacts.py) |
| 模型导出 | [统一入口](tools/build_rs_finishes.py) · [URDF](tools/sync_rs_urdf.py) · [MJCF](tools/sync_rs_mjcf.py) |
| 相机安装位置和光学坐标 | [装配说明](cameras/README.md) · [MuJoCo 转换](tools/build_wrist_cameras.py) · [切换配置](config/wrist_cameras.json) |
| ROS 2 安装路径 | [rebotarm_description](../../rebotarm_ros2_RS/src/rebotarm_description/CMakeLists.txt) |

</details>

## 文件数量与碰撞

按文件路径统计，扩展名忽略大小写。对比基准是 [main 的 25a20fc](https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS/tree/25a20fc48bf611e72f69f22cd1442844e1b6649b)。下表各行独立统计，主模型行已包含腕部相机。

| 统计范围 | 25a20fc | 统一后 |
| --- | ---: | ---: |
| RS 主模型及相机 | 191 | 109 |
| 网页旧版独立夹爪 | 4 | 0 |
| DM 和示教臂 | 17 | 17 |
| **全仓 STL** | **212** | **126** |
| 全仓 STL 文件体积 | 312.9 MiB | 111.6 MiB |

旧版主模型目录中，网页、ROS 和 SDK 各有 33 个 STL，MuJoCo 有 76 个，独立相机目录有 16 个。现在三端直接使用同一份 URDF 和分色网格。早期本地开发版曾把 428 个碰撞分片单独导出，加上 77 个显示网格和 23 个旧网格，单个 MuJoCo 目录就有 528 个 STL。

**URDF** 用 42 个网格显示整臂，其中 40 个同时用于表面碰撞。小齿轮和转子位于掌内，只参与显示。这样能保留槽口和夹指细节，代价是 MoveIt 需要处理约 130 万个三角面。原始 CSV 作为上游导出记录保留，运行时不读取其中的文件名和质量。

**MuJoCo** 通过 MJCF `<include>` 读取三个碰撞文件。每个凸包独立参与检测，D435i 和 Gemini 2 共用 37 个支架网格。四款相机按所选型号切换。

| 部分 | 碰撞几何体数 | 独立网格数 | 文件 |
| --- | ---: | ---: | --- |
| 底座与六段连杆 | 379 | 379 | [arm.xml](meshes/collision/arm.xml) |
| 掌部、齿条与两侧夹指 | 113 | 113 | [gripper.xml](meshes/collision/gripper.xml) |
| 四款相机与支架 | 120 | 83 | [cameras.xml](meshes/collision/cameras.xml) |

底板与 J3 卡箍接近时，耳片和根部圆角分别参与碰撞检测。[临界姿态测试](tests/test_arm_contacts.py)同时检查保留间隙和转入接触两种情况，详见[卡箍复核记录](../../docs/RS_GRIPPER_MAPPING_ZH.md#底板与-j3-卡箍的临界接触)。

单指行程为 0–50 mm，URDF 的单指力和速度上限为 32 N 和 24 mm/s。MuJoCo 的 `joint7_motor` 同时驱动两根齿条，控制范围为 ±64 N。`finger_speed_limit` 记录单指速度上限，MuJoCo 不会据此自动限速。

小齿轮通过 URDF `mimic` 跟随左指，MuJoCo 使用同一传动比。网页和 MeshCat 均可看到转动。SDK 动力学保留六轴和两指共 8 个独立坐标。控制端仍按总开口 100 mm 对应电机 5 rad 处理，[几何转角与电机角的区别](../../docs/RS_GRIPPER_MAPPING_ZH.md#j7-夹爪开口与电机角度)待真机确认。

## 更新和验证

从仓库根目录运行以下命令。重导出机械臂 URDF 和 MJCF 只需要 Python 标准库。`--check` 仅报告差异，省略后才会写入变化的文件。

```bash
RS=Rebot_Arm_description/RS
python3 "$RS/tools/build_rs_finishes.py" --check
```

| 改动 | 处理方式 |
| --- | --- |
| 调整配色、质量或关节限位 | 编辑 [rs_model.json](config/rs_model.json)，执行 `python3 "$RS/tools/build_rs_finishes.py"` |
| 只导出一种格式 | 执行 `python3 "$RS/tools/sync_rs_urdf.py"` 或 `python3 "$RS/tools/sync_rs_mjcf.py"` |
| 更新装配、关节坐标系、夹爪传动或分片 | 用官方 STEP 重建局部网格和两种模型。需要同步上游参数时再加 `--urdf` |
| 修改相机机身、支架或光学位置 | 按[相机说明](cameras/README.md)更新装配，执行 `python3 "$RS/tools/build_wrist_cameras.py"` |

轴线以[官方 STEP 的电机圆柱面](../../docs/RS_GRIPPER_MAPPING_ZH.md#j1-旋转轴心偏差)为基准。J1 通过底板孔组中心，`link1` 的局部质心和 J2 的原点已同步换算。J4 保留装配尺寸的小数位，J2、J5、J6 和 TCP 的直角变换使用双精度。改动关节坐标系后要重建局部网格，避免网格和转轴错位。

官方 v1.0 STEP 中，`link2` 在 STEP 负 Z 侧的金属板 `2-LINK-2_3` 装反，四个安装孔比螺钉轴线低 11 mm。[生成脚本](tools/rs_geometry.py) 在分色和碰撞分片前识别这个偏差，绕经过 J2、J3 孔心连线中点的 STEP Z 向轴旋转该板 180°。打印件和对侧板保持原位。已修正的 STEP 会跳过这一步。[回归测试](tests/test_joint_frames.py) 核对两侧孔位以及折边、打印件和碰撞体的高度。

仅更新 STEP 时可省略 `--urdf`，沿用 [rs_model.json](config/rs_model.json) 中的参数。导入上游 URDF 时，脚本用[原始 CSV](urdf/ReBot_Arm_RS.csv) 识别旧版关节原点和姿态，对仍为旧值的字段沿用本仓库的轴线校正，并将 `link1` 的质心及在旧坐标系中测得的 J2 原点换算到新坐标系。若单指力和速度仍为 CSV 中的占位值，脚本保留当前配置中的两项限值。其他更新过的字段、质量和限位按输入导入。CSV 只在导入时使用。

完整重建示例使用[开发指南中的 CAD 依赖](../../DEVELOPER_GUIDE_ZH.md#零件分色与装饰片)。

```bash
STEP=/path/to/reBot_B601_RS_v1.0_20260625.step
UPSTREAM=/path/to/ReBot_Arm_RS.urdf
python3 "$RS/tools/build_rs_finishes.py" "$STEP" --urdf "$UPSTREAM"
python3 "$RS/tools/build_rs_finishes.py" "$STEP" --urdf "$UPSTREAM" --check
python3 -m pytest -q "$RS/tests"
```

模型测试使用 NumPy、MuJoCo 和 pytest。SDK 直接读取相对路径，ROS 2 使用 `./scripts/setup_rs_workspace.sh` 重新安装后从 `package://rebotarm_description/` 加载模型。

[查看碰撞仿真对比](../../DEVELOPER_GUIDE_ZH.md#整臂碰撞与机构复核) · [六轴对齐、J7 开口与相机配置核对单](../../docs/RS_GRIPPER_MAPPING_ZH.md)
