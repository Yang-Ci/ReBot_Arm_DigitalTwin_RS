# B601-RS 夹爪开口与 J7 电机角度核对单

**状态　待机械图纸与真机测量确认。当前继续使用总开口 100 mm 对应 J7 电机 5 rad。**

待确认的问题是，量产 B601-RS 在 J7 反馈为 5 rad 时，两侧硅胶垫之间的实际净开口是多少？如果和网页显示不同，差异来自零位、传动比例、软件工作范围，还是 CAD 与量产件的版本差异？

## 当前约定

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

核对时以实际反馈角度为准，不必凑整。当前配置见 [J7 开闭端点](../rebotarm_ros2_RS/src/rebotarm_bringup/config/rebotarm_hardware.yaml#L26-L29)、[网页双向换算](../reBotArm_simulator-RS/public/js/ros/rebot-ros-ui.js#L4314-L4332)和 [ROS 2 反馈发布](../rebotarm_ros2_RS/src/rebotarmcontroller/rebotarmcontroller/ros_publishers.py#L139-L171)。

## 为什么需要复核

| 证据 | 已确认的内容 | 尚不能据此确认的内容 |
|---|---|---|
| [ROS 2 引入 RS 开闭端点的提交](https://github.com/Seeed-Projects/reBotArmController_ROS2/commit/b4411b8665d4f27be2ba4e308ad790f0cd4c0468) | 2026-06-09 将 RS 闭合设为 0、张开设为 +5 rad，DM 张开设为 −5 rad。 | 提交中未找到 RS 端点的标定数据或计算过程。 |
| [早期 90 mm 映射](https://github.com/Seeed-Projects/reBotArmController_ROS2/commit/4ad6ac86258c321bee7589147dfbcb3e9e942a61)和 [ROS 2 PR #8](https://github.com/Seeed-Projects/reBotArmController_ROS2/pull/8) | 早期按总开口 90 mm 发布，后续统一为每侧 50 mm。现有角度端点仍为 5 rad。 | 手指模型行程与电机端点是否在同一台量产机上配对测过。 |
| [Python SDK 配置](https://github.com/Seeed-Projects/reBotArm_control_py/blob/52664c976f8e24eb2ea371c8a9c17b8389213a63/config/rebotarm_rs.yaml#L127-L139) | `POS_VEL.vlim = 5.0` 表示速度上限，单位 rad/s。 | 该字段不能证明张开位置为 5 rad。 |
| [Seeed 产品规格](https://wiki.seeedstudio.com/rebot_arm_b601_rs_pinocchio_meshcat/) | 标称夹爪角度范围为 0–345°，约 0–6.0214 rad。 | 规格对应的版本、零位和可用工作范围是否与本机一致。 |
| [RS 硬件 BOM](https://github.com/Seeed-Projects/reBot-DevArm/blob/ca8fa17e5e8b2581dcf0c4d31f8ef95064e66f13/hardware/reBot_B601_RS/README.md) | 小齿轮标注为模数 1、16 齿，标准配套直齿条的齿距约为 3.14159 mm。 | 量产齿轮和齿条是否采用同一齿制。 |
| [整机 STEP 测量记录](../Rebot_Arm_description/RS/config/rs_step.json)和 [独立齿条 STEP](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/hardware/reBot_B601_RS/Metal_Parts/2-RACK-1M.step) | 整机与独立件量得的齿距均约 3.32484 mm。独立件检查了 27 个齿顶、26 段间距。该数值接近英制 24 DP 的 3.32485 mm。 | 目前只能提出齿制或版本差异的假设，需核查生产图纸与实物。 |

## 三种换算相差多少

以下几何估算假定两指对称、闭合零偏为零，且 J7 反馈角与小齿轮转角为 1∶1。若齿轮有 16 齿、齿条齿距为 `p` mm，则齿轮每转一圈，单指走 `16 × p` mm，总开口变化为其两倍。

| 依据 | 总开口斜率 | 5 rad 对应总开口 |
|---|---:|---:|
| 当前软件约定 | 20.000 mm/rad | 100.00 mm |
| 按 STEP 齿条每齿前进一个齿距估算 | 16.933 mm/rad | 84.67 mm |
| 标准模数 1、16 齿直接驱动 | 16.000 mm/rad | 80.00 mm |

**仿真角度与电机指令分开记录。** 网页和 MuJoCo 中的 `pinion_joint` 根据 STEP 齿距随齿条转动。总开口 100 mm 时，从动齿轮相对闭合位转约 5.9055 rad，J7 软件指令仍为 5 rad。这个差值是待核对项。不得把几何估算角度直接写入真机控制端点。

## 后续核对清单

- [ ] **机械**　记录量产批次、齿轮与齿条图号及版本，核对齿数、齿制、实际齿距和轴系传动比。若实测齿距，量多个相邻齿的同名位置，用总距离除以间隔数。
- [ ] **驱动**　确认 J7 反馈对应的轴、单位、正方向和零位。查明 5 rad 的选取依据，以及 345° 标称范围适用的硬件版本。
- [ ] **实测**　在现有工作范围内沿张开和闭合方向各取 6–10 点，记录原始角度和同一对硅胶垫的总净开口。保留近闭合位和接近 5 rad 的实际读数，不为测量扩大行程。
- [ ] **分析**　分别拟合两方向的 `W = a × q + b`。比较斜率、零偏、各点残差及相同角度下的方向差。若实测未覆盖 5 rad，将该点标为未验证。
- [ ] **结论**　由机械与控制双方确认后，记录是否需要更新图纸、STEP、软件换算、仿真传动或产品文档。分别确认电机工作端点和几何行程。

### 测量入口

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
