# B601-RS 模型与真机问题核对单

| 问题 | 已确认 | 还需确认 |
| --- | --- | --- |
| [J1 旋转轴心](#j1-旋转轴心偏差) | 已按 STEP 消除旧版 **1.045 mm** 的轴心偏差。基座坐标系中 J1 的 X、Y 均为 0。 | 核对量产图纸和实物转轴，复测旧版抓取点与手眼标定。 |
| [J2 至 J6 轴线](#j2-至-j6-轴线复核) | 已修正坐标和角度舍入，原先最大的垂距为 J5 的 **0.674 µm**。 | 用独立测量验证末端定位。J2、J3 的上游限位差异单独记录。 |
| [J7 夹爪开口](#j7-夹爪开口与电机角度) | 当前控制端沿用 **100 mm 总开口对应 5 rad**。STEP 齿距、BOM 齿制和软件比例给出不同的估算。 | 实测张开、闭合两个方向的反馈角度和净开口，确认传动比与工作端点。 |
| [底板与 J3 卡箍](#底板与-j3-卡箍的临界接触) | 已按 STEP 圆角分片，原误报姿态保留约 0.155 mm 间隙。 | 换版时复测间隙和相邻真实接触。 |
| [腕部相机旧配置](#腕部相机旧配置兼容性) | 旧版相机配置缺少碰撞几何体清单，和新版加载器混用会报错。 | 使用独立导出包时检查模型和配置版本。 |

## J1 旋转轴心偏差

**本仓库的 URDF 和 MJCF 已按官方 STEP 校正六根轴线，实机待复核。** STEP 的底座安装孔组、电机、推力轴承和转子共用同一条中心线。[上游 URDF](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf#L103-L120) 的 `joint1` 轴向为 −Z，轴线在导出精度内穿过定子端面的形心，偏离了电机中心。旧版数字孪生沿用了该偏移。

### 修正后的模型

- **关节与几何**　[共享参数](../Rebot_Arm_description/RS/config/rs_model.json#L16-L191)将 J1 原点移至基座坐标系的 `(0, 0, 75) mm`。同步换算 J2 和 `link1` 质心，按新坐标系重建显示与碰撞网格。J1 只改变转轴位置，正转方向和限位保持不变。
- **零位与转动**　零位 TCP 为 `(301.710, 0, 217.746134) mm`，两种格式相对各自旧版的位置变化均小于 **0.001 mm**。其余关节为零、J1 转到 ±90° 时，六轴一起校正前后的 TCP 位置相差约 **1.478 mm**。使用旧版基座坐标保存的任务，应复核抓取点、手眼标定和贴近底座的轨迹。
- **运动学与动力学**　用 STEP 电机轴线和同一零位 TCP 独立计算正解。以 `default_rng(601)` 在六轴限位内抽取 10,000 组姿态，Pinocchio 4.1.0 和 MuJoCo 3.17.0 的 TCP 与该参考值的最大位置差均小于 10⁻⁸ mm。同一批姿态中，新旧模型的 TCP 位置最大相差 **2.061 mm**。另抽查其中 1,000 组，六轴静态重力补偿力矩相对旧版的最大变化约为 0.000006 N·m。
- **几何回归**　[轴线测试](../Rebot_Arm_description/RS/tests/test_joint_frames.py)检查两种格式的六轴原点和方向，并在五个 J1 转角下核对转子轮廓与 TCP。校正后补上 J1 侧板的外露螺钉，并细分底座、腕部、齿条、掌座和相机夹座的碰撞体。在 [1,327,500 次静态碰撞对比](../DEVELOPER_GUIDE_ZH.md#整臂碰撞与机构复核)中，凸包与三角面结果一致。

这些数值反映模型之间的一致性。真机的轴心、装配偏差和绝对定位精度需要独立测量。

### 底板与 J3 卡箍的临界接触

**已修复。** 在种子 `1227016` 的 10,000 组姿态中，从 0 开始计数的第 `5812` 组曾出现底板与 J3 卡箍提前接触。显示网格的间距为 0.15455 mm，旧凸包报告穿入 0.24316 mm。分别替换两侧几何后，定位到卡箍左耳片的凸包填平了根部凹槽。

- **分片**　[STEP 碰撞生成器](../Rebot_Arm_description/RS/tools/rs_contacts.py)保留 `1-O-CLIP` 的中央箍带，按半径 31.5 mm 的箍带、宽 29 mm 的耳片和 R1 圆角计算切点。两侧各增加三个凸包，分别覆盖肩部和两段圆角。底板、接触参数与碰撞过滤保持不变。
- **临界位置**　[整臂与抓取场景的回归测试](../Rebot_Arm_description/RS/tests/test_arm_contacts.py)检查原姿态的 0.155 mm 间距。仅将 J3 减小 0.001 rad，两侧网格相交，MuJoCo 检出约 0.103 mm 穿入。
- **局部复核**　围绕原姿态分别对 J1、J2、J3 在 ±0.01 rad 范围各取 101 点，303 次比较中的 107 次提前接触全部消除，105 次表面相交全部检出。另用 `default_rng(1270217)` 对前三轴各加入 ±0.005 rad 的均匀随机扰动，4,096 次底板与 `link3` 比较均与 FCL 一致。
- **全臂复核**　这批 10,000 组姿态共比较 590,000 次。仅凸包检出从 12 次降至 11 次，两种方法均检出 6,832 次，仅三角面检出 0 次。余下 11 对差异分布在 10 个已有其他部件相交的姿态，切换四款相机均未改变整臂自碰撞结论。这些静态结果不能代表实机间隙。

从仓库根目录复现这批扫描，需要 `mujoco`、`numpy` 和 `python-fcl`。扫描包含自相交姿态，仅用于离线比对。

```bash
python3 Rebot_Arm_description/RS/tools/check_rs_contacts.py --tools --seed 1227016 --samples 10000
```

### 单独修正 J1 对定位和抓取的影响

**下表只计算旧版 J1 偏心的影响。** 以旧版 `1c4429a` 为基准，保持零位和下游关节不变，对比绕原轴和绕 STEP 电机轴转动的结果。1.045 mm 是修正前的轴间距。

| J1 相对零位的转角 | 末端水平位置差 | 如何理解 |
| --- | ---: | --- |
| 0° | 0 mm | 只看零位装配图发现不了偏心。 |
| ±30° | 0.541 mm | 小角度转动时已经能产生亚毫米差异。 |
| ±60° | 1.045 mm | 若任务的横向容差为 1 mm，仅这项模型差异就已超过该值。 |
| ±90° | 1.477 mm | 正转和反转差值大小一样，方向不同。 |
| ±2.8 rad（约 ±160.43°） | **2.059 mm** | 旧版 J1 关节范围内，两种模型在相同关节角下的最大位置差。 |

| 用途 | 影响 |
| --- | --- |
| 按坐标抓取、插装、轨迹跟随 | 工具中心点（TCP）的水平坐标随 J1 转角产生偏移。同一目标点经逆运动学求出的关节角可能不同。臂展不会把这项偏移继续放大。 |
| 视觉定位与手眼标定 | 腕部相机和夹爪一起平移，两者相对位姿不变。把目标换算到底座坐标系时会带入偏差。在一个角度调好的固定平移无法覆盖其余转角。 |
| 碰撞与避障 | 运动连杆之间的相对位置不变。手臂与固定底座、治具或障碍物之间的间隙可能改变，尤其要复查贴近边界的轨迹。 |
| 关节示教与回放 | 直接回放同一串关节角时，指令和编码器读数不因模型原点而改变。不能由此推断真机重复定位精度下降。 |
| 高度、姿态和夹爪 | 相同关节角下，基座坐标系中的 Z 高度、末端朝向、两指间距均相同。J7 的开口换算需要另行核对。 |
| 速度与动力学 | J1 转动时，两版模型预测的末端线速度有差异。涉及 J1 的惯量项也会变化。底座水平、重力沿 −Z 时，静态重力补偿在数值精度内一致。 |

<details>
<summary>零位为何对得上，转动后如何计算偏差</summary>

原始 `link1.STL` 的转子圆心在局部坐标中偏向 (+0.342833, +0.986831) mm，恰好抵消了 URDF 原点的负向偏移。转动后，只有局部偏移随连杆旋转。

令 `d = (−0.34283, −0.98683, 0) mm`，`R` 为绕 −Z 轴转动 J1 角度 `q` 的旋转矩阵。旧版模型减去同轴模型，位置差为 `Δ = d − R d`，大小为 `2 ‖d‖ |sin(q/2)|`。J1 下游各点共享这个平移。以旧版 MJCF 为例，+90° 时的 XY 差为 (+0.644, −1.330) mm，−90° 时为 (−1.330, −0.644) mm。

</details>

### 旧版与只修正 J1 的对照结果

- **运动学**　用 Pinocchio 4.1.0 读取官方 URDF，用 MuJoCo 3.17.0 读取[旧版 MJCF](https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS/blob/1c4429a1f87b6a2438c1db0b53e0cb90ef4843bb/Rebot_Arm_description/RS/mjcf/rs_arm.xml)。各抽取 1,000 组姿态，与各自同轴对照模型的末端位置差均符合上式，残差小于 10⁻⁹ mm。MJCF 对原点坐标做了舍入，两种格式在表中显示的精度下一致。
- **动力学**　另用 Pinocchio 对比 1,000 组姿态。末端线速度雅可比矩阵中，只有 J1 一列变化，差向量长度约为 1.045 mm/rad。角速度雅可比保持一致。质量矩阵的差异集中在 J1 所在行和列。
- **碰撞**　四款腕部相机分别用同一批 10,000 组静态姿态复测。变化全部出现在固定底座与运动部件之间。有时一处接触消失，另一处仍在，因此接触刚体对有变化的姿态中，只有一部分会改变整臂有无接触的判断。

| 相机 | 接触刚体对有变化 | 仅旧版模型有接触 | 仅同轴模型有接触 | 有无接触判断不同 |
| --- | ---: | ---: | ---: | ---: |
| D405（默认） | 32 | 2 | 4 | **6** |
| D435i | 31 | 1 | 5 | **6** |
| Gemini 2 | 31 | 1 | 4 | **5** |
| UVC32 | 30 | 2 | 4 | **6** |

以默认 D405 为例，判断不同的 6 组中，底座与夹爪外壳接触 2 组，与夹爪电机、相机支架、右指和第三连杆接触各 1 组。

这次对照固定碰撞几何，只改变 J1 轴心。[凸包对三角面的精度检查](../DEVELOPER_GUIDE_ZH.md#整臂碰撞与机构复核)则固定关节链，比较两种几何表示。这里没有实物接触测量，无法认定哪组是误报或漏报，也无法由此估计实际作业中的发生率。

<details>
<summary>碰撞复测条件和两种同轴对照方法</summary>

使用[数字孪生 1c4429a](https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS/tree/1c4429a1f87b6a2438c1db0b53e0cb90ef4843bb) 的 `rs_arm.xml`，通过[相机切换接口](../rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/wrist_cameras.py#L39-L55)分别启用四种装配，保留各自的碰撞过滤。NumPy 2.1.2 使用 `default_rng(601)`，按 `joint1` 至 `joint7` 顺序，在各自的 `range` 内一次均匀抽取 `(10000, 7)` 个数。这里 `joint7` 是单指位移（m）。两指取相同位移，`pinion_joint` 按 `rack_pinion` 的比例联动。用 `mj_fwdPosition` 计算每个姿态，按刚体对归并 `dist ≤ 0` 的接触。这批随机样本仅用于离线计算。

1. 保留旧 `link1` 坐标，只给 MJCF 的 `joint1` 设置局部 `pos="0.0003428 0.0009868 0"`，使铰链穿过电机轴心。
2. 另建一份对照模型，把 `link1` 原点移到电机轴线上，同时换算 J2、质心和局部几何的位置。该方案的铰链局部位置为零。

两种对照方法分别使用，所得旧版 594 个几何体的位姿、质心位置及 TCP 均在数值精度内一致，四种相机配置下的接触刚体对也逐组一致。只移动 `link1` 的 body 原点而不换算下游坐标，会让零位 TCP 偏移约 1.045 mm。

</details>

### 为什么优先核对 URDF

[官方装配 STEP](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/hardware/reBot_B601_RS/reBot_B601_RS_v1.0_20260625.step) 中的 J1 轴通过基座 XY 坐标 (0, 0) mm。[官方 URDF](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf#L103-L120) 将轴放在 (−0.34283, −0.98683) mm，与定子顶面形心吻合。两个仓库共 8 次 URDF 文件提交均保留了这组坐标。优先检查 SolidWorks 中 `link1` 参考坐标系的原点是否落在 `joint1` 参考轴上。

<details>
<summary>查看 STEP、URDF 和原始 STL 的几何证据</summary>

本次检查以 [Seeed 官方仓库 bb8561f](https://github.com/Seeed-Projects/reBot-DevArm/tree/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8) 为准。使用 Open CASCADE 读取 [RS v1.0 装配 STEP](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/hardware/reBot_B601_RS/reBot_B601_RS_v1.0_20260625.step) 中 263 个零件实例的装配变换和解析曲面。采用基座坐标系，单位 mm。STEP 坐标按 `(−X, Z, Y)` 旋转，底板四个安装沉孔的中心为 `(±34, ±34)`，孔组中心在 `(0, 0)`。

| 取证对象 | 方法 | 结果 |
| --- | --- | --- |
| RS06 电机、推力轴承 | 分别提取半径 38.50 和 38.85 的竖直圆柱面 | 两者轴线均通过 XY (0, 0) |
| 定子 `2-RSM1-STATOR-2`、转子 `2-RSM1-ROTOR-1` | 分别提取半径 27.4 和 18.5 的竖直圆柱面 | 两者轴线均通过 XY (0, 0) |
| [定子上端面](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/hardware/reBot_B601_RS/Metal_Parts/2-RSM1-STATOR-2.step) | 对 Z = 75 处带开孔的平面做面积积分，面积 2756.778050 mm² | 形心 (−0.34283279, −0.98683090, 75) |
| [官方 URDF 的 joint1](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf#L103-L120) | 相对 base_link 的原点，轴向为 −Z | (−0.34283, −0.98683, 75) |
| [原始底座 STL](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/meshes/shared/base_link.STL) | 拟合轴承外圆 40 个顶点 | 圆心 (0, 0) |
| [原始 link1 STL](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/meshes/shared/link1.STL) | 在局部 Z = −9 和 −9.3 两个截面独立拟合，各 18 个顶点 | 两圆心均约为 (+0.342833, +0.986831) |

URDF 原点与定子端面形心仅差 **0.00000293 mm**。这是数字文件间的计算残差，不表示实物测量精度。端面开孔和缺口分布不对称，面积形心会偏离圆柱轴心。

**排除不同基座坐标系的解释**　两条轴线间的最短距离在刚体变换下保持不变。STEP 的 J1 为竖直轴，J2 沿 Y，经过 X = 20、Z = 145，轴间距为 **20.000 mm**。URDF 的 [J2 局部原点](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf#L197-L212) 的 X 分量为 **20.343 mm**，即两轴间距。仅调整整个模型的基座变换无法消除这项差异。0.343 mm 只反映垂直于两轴的距离差，完整的 J1 平面偏移由两项坐标分量共同决定。

</details>

<details>
<summary>查看 CSV、SolidWorks 导出逻辑和历史版本</summary>

[原始 CSV](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.csv#L3) 已记载这个偏移，同时列出了坐标系 `link1` 和参考轴 `joint1`。CSV 的轴向符号与现行 URDF 有差异，这里仅用它追溯原点。现行 J1 仍按 −Z 计算。

[URDF 文件头](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf#L6-L8) 指向 SolidWorks 导出器版本 `7f85cfe`。对应实现[从命名坐标系提取原点和姿态](https://github.com/ros/solidworks_urdf_exporter/blob/7f85cfef146e2441b380dc9975b461732bf95f84/SW2URDF/URDFExport/ExportHelperExtension.cs#L902-L919)，并[从参考轴两端点的差提取方向](https://github.com/ros/solidworks_urdf_exporter/blob/7f85cfef146e2441b380dc9975b461732bf95f84/SW2URDF/URDFExport/ExportHelperExtension.cs#L1050-L1065)。因此即使轴方向正确，参考坐标系原点偏离轴线也会使输出的转动中心偏移。没有原生装配特征树和导出操作记录，无法断言由人工选择还是工具自动生成。

| 来源 | 核查范围 | J1 和 J2 原点 |
| --- | --- | --- |
| [Yang-Ci 机械描述仓库初始版](https://github.com/Yang-Ci/Rebot_Arm_description/blob/f9deaea4f4be82435589fec5d33f7e47b628d6ff/RS/urdf/ReBot_Arm_RS.urdf) | 2026-08-25 至 2026-11-23 的 3 次文件提交 | 全部相同 |
| [Seeed 首次引入版本](https://github.com/Seeed-Projects/reBot-DevArm/blob/0b0b29ef92b4e03f0553dbe7502a8afe164dbb29/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf) | 2026-09-01 至 2026-11-23 的 5 次文件提交 | 全部相同 |
| [官方 MJCF](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/mjcf/rs_arm.xml#L134-L141) 和[旧版数字孪生配置](https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS/blob/1c4429a1f87b6a2438c1db0b53e0cb90ef4843bb/Rebot_Arm_description/RS/config/rs_model.json#L17-L59) | MJCF 保留到 0.0000001 m | 已继承同一偏移 |

</details>

### J1 待确认与修正清单

- [ ] **设计基准**　核对量产图纸、原生 SolidWorks 装配与导出设置。记录底板孔组中心、电机输出轴、推力轴承轴线和 `link1` 原点的关系。
- [ ] **实物轴心**　以底板四孔建立基准，用外部量具跟踪随转子运动的同一偏心标记。覆盖零位和正负多个转角，拟合 XY 圆心，记录拟合残差、重复性与测量不确定度。保留独立的测量数据，避免用模型正解验证模型本身。
- [x] **模型修正**　以电机轴线与 Z = 75 mm 基准面的交点为 `link1` 原点，换算 J2、质心和局部网格。
- [x] **仿真回归**　按[模型更新步骤](../Rebot_Arm_description/RS/README.md#更新和验证)重建网格、碰撞分片、URDF 和 MJCF，检查多角度 TCP、相机装配和底座附近的接触。
- [ ] **实机定位**　用独立测量的 TCP 和视觉标定点对比正负多个 J1 角度，记录校正前后的残差。

<details>
<summary>查看校正前后的局部坐标</summary>

表内长度单位为 m。仅作坐标平移时，旧版 J1 与 J2 两级平移相加得到 `(0.02000017, 0.02625017, 0.070)`。再按 STEP 的名义尺寸消除导出舍入，得到右列 J2 原点。

| 参数 | 旧版 | 校正后 |
| --- | --- | --- |
| `joint1/origin` | −0.00034283, −0.00098683, 0.075 | 0, 0, 0.075 |
| `joint2/origin` | 0.020343, 0.027237, 0.070 | 0.020, 0.02625, 0.070 |
| `link1/inertial/origin` | 0.0081765228032, 0.0012258421192, 0.0331419658967 | 0.0078336928032, 0.0002390121192, 0.0331419658967 |
| `link1` 显示网格 | 顶点相对旧原点 | 按新原点从 STEP 重建 |

平移原点后，质心处惯量张量、质量、轴向和限位均保持原值。新网格已经包含坐标换算。若手工沿用旧版 `link1` 网格，才需要额外平移 `(−0.00034283, −0.00098683, 0)`。

</details>

| J1 待归档内容 | 确认结果 |
| --- | --- |
| 设备批次、图纸及装配版本、测量日期 | 待填 |
| 基准孔位、转角与标记坐标、拟合轴心、测量不确定度 | 待填 |
| 不同 J1 角度下的 TCP 实测值与模型残差 | 待填 |
| 机械与软件确认人、结论、关联版本及回归结果 | 待填 |

## J2 至 J6 轴线复核

**J2 至 J6 未发现与 J1 类似的毫米级偏心。** J2 的局部原点已随 J1 调整，J3 的 236 mm 轴间距保持不变。J4 恢复高精度装配尺寸，J2、J5、J6 及固定 TCP 使用双精度的 π/2 或 π。MJCF 导出保留原始位置精度和 16 位有效数字的四元数。校正后，两种格式的六个关节原点到 STEP 对应轴线的垂距均小于 10⁻⁸ mm，轴线夹角均小于 10⁻¹⁰°。

将[官方 STEP](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/hardware/reBot_B601_RS/reBot_B601_RS_v1.0_20260625.step)、[官方 URDF](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf#L197-L539) 和[官方 MJCF](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/mjcf/rs_arm.xml#L139-L171)统一到整臂零位的 `base_link` 坐标系。下表给出上游及本仓库修正前的差异。当前 [URDF](../Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf#L122-L419) 和 [MJCF](../Rebot_Arm_description/RS/mjcf/rs_arm.xml#L167-L437) 由校正后的共享参数导出。

| 关节 | STEP 轴线所处位置（mm） | 原 URDF 垂距（µm） | 原 MJCF 垂距（µm） | 原最大夹角 |
| --- | --- | ---: | ---: | ---: |
| J2 | 平行 Y，X = 20，Z = 145 | 0.170 | 0.200 | 0.000211° |
| J3 | 平行 Y，X = −216，Z = 145 | 0.170 | 0.200 | 0.000211° |
| J4 | 平行 Y，X = 12，Z = 217.746134 | 0.227 | 0.250 | 0.000211° |
| J5 | 平行 Z，X = 99，Y = 0 | **0.637** | **0.674** | **0.000421°** |
| J6 | 平行 X，Y = 0，Z = 217.746134 | 0.264 | 0.293 | 0.000211° |

垂距取关节原点到 STEP 电机轴线的最短距离，沿轴线移动原点不会改变转轴。末列取 URDF、MJCF 各自与 STEP 轴线夹角中的较大值。圆柱面只能确定轴线，电机正转方向仍以驱动和编码器定义为准。

**为什么旧版 J2 的 X 是 20.343 mm？** 这是相对 `link1` 的局部坐标。旧版零位在基座中的 X 为 `−0.34283 + 20.343 = 20.00017 mm`。本次[联动换算 J1 与 J2](#j1-待确认与修正清单)后，J2 在局部坐标和基座坐标中的零位 X 均为 20 mm。

<details>
<summary>查看逐轴取证、旧版舍入复算与末端位置对照</summary>

从 263 个 STEP 零件实例中读取装配变换和解析圆柱面，以底板四个安装沉孔的中心建立基准。J2、J3 取 RS06 电机的 38.5 mm 半径圆柱，J4 至 J6 取 RS00 电机的 28.5 mm 半径圆柱。按装配树区分腕部电机和与它同轴的夹爪电机。下列配合件分别给出了相同的名义轴线。

| 关节 | 独立核对的装配特征 |
| --- | --- |
| J2 | 左右 `2-RSM-ROTOR`、F6803ZZ 轴承、定子和连杆安装孔 |
| J3 | 左右 `2-RSM3-ROTATOR`、定子和连杆安装孔 |
| J4 | F6803ZZ 轴承、`2-SPACE-M4-STATOR`、两侧连杆安装孔 |
| J5 | `2-RSM5-STATOR`、电机抱箍、`2-RSM6-RORATOR-1` |
| J6 | 腕部电机抱箍、`2-M6-ROTOR` 中心孔 |

- **版本追溯**　上文记录的两个仓库共 8 版 URDF 中，J2 至 J6 的父子连杆、局部原点、姿态和轴向逐项相同。
- **舍入对照**　[官方 CSV](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.csv#L19-L31) 中 `cnc2` 至 `cnc5` 的固定件与相应关节共用参考坐标系，保留了更多小数。只用这四行的位置和姿态替换 J2 至 J5 的变换，保留 J1、J6 和原轴向，五轴最大垂距从 0.637 µm 降至约 0.003 µm。J5 叠加了两次 `−1.5708 rad` 的舍入。另把 J6 的 `1.5708 rad` 换成 π/2 后，五根轴的方向差在数值精度内消失。
- **轴线倾斜**　修正前沿所选电机圆柱检查两端截面，最大偏离仍在 J5，URDF 约 1.009 µm，MJCF 约 1.044 µm。该值包含倾斜沿轴向累积的影响。
- **运动对照**　在旧版模型中保持 J1、零位装配和工具中心点（TCP）不变，只把 J2 至 J6 的旋转轴对齐 STEP。使用 NumPy `default_rng(601)` 在本仓库六轴限位内均匀抽取同一批 10,000 组关节角。Pinocchio 4.1.0 的 `gripper_end` 最大位置差为 **0.003407 mm**，MuJoCo 3.17.0 的 `tcp` 为 **0.003454 mm**。两项均为样本最大值，未包含 J1 偏心或真机误差。

</details>

**另记 J2、J3 限位差异。** 官方 URDF 的 [J2](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf#L197-L213) 和 [J3](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf#L311-L327) 下限均为 0 rad，同一版本的[官方 MJCF](https://github.com/Seeed-Projects/reBot-DevArm/blob/bb8561f5902a826d7fa5ba6424e7485aa3aa6aa8/Rebot_Arm_description/RS/mjcf/rs_arm.xml#L139-L148) 仍为 −0.2 rad。本仓库两种格式已统一为 0 rad。上游同步时需单独核对限位，轴心检查无法确定机械止挡位置。

## J7 夹爪开口与电机角度

**状态　待机械图纸与真机测量确认。当前继续使用总开口 100 mm 对应 J7 电机 5 rad。**

待确认的问题是，量产 B601-RS 在 J7 反馈为 5 rad 时，两侧硅胶垫之间的实际净开口是多少？如果和网页显示不同，差异来自零位、传动比例、软件工作范围，还是 CAD 与量产件的版本差异？

### 当前约定

网页和 ROS 2 按线性比例换算。设 `q` 为 J7 电机角度（rad），`W` 为两指总开口（mm），则 `W = 20 × q`，每侧手指位移为 `W / 2`。下表是软件约定值，实测结果留待填写。

| J7 电机角度 | 软件总开口 | 单指位移 | 张开时实测净开口 | 闭合时实测净开口 |
|---:|---:|---:|---:|---:|
| 0 rad | 0 mm | 0 mm | — | — |
| 1 rad | 20 mm | 10 mm | — | — |
| 2 rad | 40 mm | 20 mm | — | — |
| 2.5 rad | 50 mm | 25 mm | — | — |
| 3 rad | 60 mm | 30 mm | — | — |
| 4 rad | 80 mm | 40 mm | — | — |
| **5 rad** | **100 mm** | **50 mm** | — | — |

核对时以实际反馈角度为准，不必凑整。当前配置见 [J7 开闭端点](../rebotarm_ros2_RS/src/rebotarm_bringup/config/rebotarm_hardware.yaml#L26-L29)、[网页双向换算](https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS/blob/1c4429a1f87b6a2438c1db0b53e0cb90ef4843bb/reBotArm_simulator-RS/public/js/ros/rebot-ros-ui.js#L4317-L4334)和 [ROS 2 反馈发布](../rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/ros_publishers.py#L139-L171)。

### 为什么需要复核

| 证据 | 已确认的内容 | 尚不能据此确认的内容 |
|---|---|---|
| [ROS 2 引入 RS 开闭端点的提交](https://github.com/Seeed-Projects/reBotArmController_ROS2/commit/b4411b8665d4f27be2ba4e308ad790f0cd4c0468) | 2026-06-09 将 RS 闭合设为 0、张开设为 +5 rad，DM 张开设为 −5 rad。 | 提交中未找到 RS 端点的标定数据或计算过程。 |
| [早期 90 mm 映射](https://github.com/Seeed-Projects/reBotArmController_ROS2/commit/4ad6ac86258c321bee7589147dfbcb3e9e942a61)和 [ROS 2 PR #8](https://github.com/Seeed-Projects/reBotArmController_ROS2/pull/8) | 早期按总开口 90 mm 发布，后续统一为每侧 50 mm。现有角度端点仍为 5 rad。 | 手指模型行程与电机端点是否在同一台量产机上配对测过。 |
| [Python SDK 配置](https://github.com/Seeed-Projects/reBotArm_control_py/blob/52664c976f8e24eb2ea371c8a9c17b8389213a63/config/rebotarm_rs.yaml#L127-L139) | `POS_VEL.vlim = 5.0` 表示速度上限，单位 rad/s。 | 该字段不能证明张开位置为 5 rad。 |
| [Seeed 产品规格](https://wiki.seeedstudio.com/rebot_arm_b601_rs_pinocchio_meshcat/) | 标称夹爪角度范围为 0–345°，约 0–6.0214 rad。 | 规格对应的版本、零位和可用工作范围是否与本机一致。 |
| [RS 硬件 BOM](https://github.com/Seeed-Projects/reBot-DevArm/blob/ca8fa17e5e8b2581dcf0c4d31f8ef95064e66f13/hardware/reBot_B601_RS/README.md) | 小齿轮标注为模数 1、16 齿，标准配套直齿条的齿距约为 3.14159 mm。 | 量产齿轮和齿条是否采用同一齿制。 |
| [整机 STEP 测量记录](../Rebot_Arm_description/RS/config/rs_step.json#L3039-L3054)和 [独立齿条 STEP](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/hardware/reBot_B601_RS/Metal_Parts/2-RACK-1M.step) | 整机与独立件量得的齿距均约 3.32484 mm。独立件检查了 27 个齿顶、26 段间距。该数值接近英制 24 DP 的 3.32485 mm。 | 目前只能提出齿制或版本差异的假设，需核查生产图纸与实物。 |

### 三种换算相差多少

以下几何估算假定两指对称、闭合零偏为零，且 J7 反馈角与小齿轮转角为 1∶1。若齿轮有 16 齿、齿条齿距为 `p` mm，则齿轮每转一圈，单指走 `16 × p` mm，总开口变化为其两倍。

| 依据 | 总开口斜率 | 5 rad 对应总开口 |
|---|---:|---:|
| 当前软件约定 | 20.000 mm/rad | 100.00 mm |
| 按 STEP 齿条每齿前进一个齿距估算 | 16.933 mm/rad | 84.67 mm |
| 标准模数 1、16 齿直接驱动 | 16.000 mm/rad | 80.00 mm |

**仿真角度与电机指令分开记录。** 网页和 MuJoCo 中的 `pinion_joint` 根据 STEP 齿距随齿条转动。总开口 100 mm 时，从动齿轮相对闭合位转约 5.9055 rad，J7 软件指令仍为 5 rad。这个差值是待核对项。不得把几何估算角度直接写入真机控制端点。

**闭合位的齿轮相位也要核对。** 原始 STEP 在闭合位存在齿顶重叠。[生成脚本](../Rebot_Arm_description/RS/tools/rs_gripper.py#L13-L47)按齿槽与齿条对齐的方式计算初始偏角，约 −9.36°，再[写入小齿轮和转子网格](../Rebot_Arm_description/RS/tools/rs_geometry.py#L113-L131)。该角度只用于装配对齐，不能据此推算编码器零位或电机行程。

### 后续核对清单

- [ ] **机械**　记录量产批次、齿轮与齿条图号及版本，核对齿数、齿制、实际齿距、闭合位啮合相位和轴系传动比。若实测齿距，量多个相邻齿的同名位置，用总距离除以间隔数。
- [ ] **驱动**　确认 J7 反馈对应的轴、单位、正方向和零位。查明 5 rad 的选取依据，以及 345° 标称范围适用的硬件版本。
- [ ] **实测**　在现有工作范围内沿张开和闭合方向各取 6–10 点，记录原始角度和同一对硅胶垫的总净开口。保留近闭合位和接近 5 rad 的实际读数，不为测量扩大行程。
- [ ] **分析**　分别拟合两方向的 `W = a × q + b`。比较斜率、零偏、各点残差及相同角度下的方向差。若实测未覆盖 5 rad，将该点标为未验证。
- [ ] **结论**　由机械与控制双方确认后，记录是否需要更新图纸、STEP、软件换算、仿真传动或产品文档。分别确认电机工作端点和几何行程。

#### 测量入口

在已运行真机 ROS 2 控制器的电脑上，从仓库根目录另开终端。详见[只读标定操作说明](../USER_MANUAL_ZH.md#测量-j7-角度与夹爪实际开口)。

```bash
source scripts/rs_env.sh
python3 scripts/calibrate_rs_gripper.py
```

取 `/rebot_arm_rs/gripper/state` 的 `position` 与卡尺读数配对。`joint_states` 和网页显示值已经使用当前比例换算，用它们验证同一比例会得到循环论证。

| 待归档内容 | 确认结果 |
|---|---|
| 设备批次、图纸版本、固件版本、测量日期 | 待填 |
| 标定记录 `points.csv` 与 `fit.json` | 待填 |
| 5 rad 附近的实际角度、净开口与两方向差值 | 待填 |
| 确认后的工作端点、换算关系、适用版本 | 待填 |
| 机械与控制确认人、结论及关联变更 | 待填 |

## 腕部相机旧配置兼容性

**仅在混用不同版本的导出文件时复现。** [旧版相机配置 25a20fc](https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS/blob/25a20fc48bf611e72f69f22cd1442844e1b6649b/rebotarm_ros2_RS/src/rebotarm_mujoco_rs/models/wrist_cameras.json) 缺少 `contacts` 字段。[当前加载器](../rebotarm_ros2_RS/src/rebotarm_mujoco_rs/rebotarm_mujoco_rs/wrist_cameras.py#L13-L31) 根据这个字段切换相机碰撞体，读取旧配置会报 `KeyError: 'contacts'`。

使用独立导出包时，一起更新 [MJCF](../Rebot_Arm_description/RS/mjcf/rs_arm.xml)、[相机配置](../Rebot_Arm_description/RS/config/wrist_cameras.json)和[相机碰撞网格](../Rebot_Arm_description/RS/meshes/collision/cameras.xml)。当前同版本资源已验证 D405、D435i、Gemini 2 和 UVC32 的切换。该兼容性问题与 J1 轴心、J7 开口换算相互独立。
