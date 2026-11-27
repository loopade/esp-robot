# 整机孪生资产清单（任务 E）

> **更正（2026-11-27）：本文归档的是旧导出物，已被项目主人确认落后，不是当前孪生基线。**
> 权威来源是 Fusion 360 中的最新装配，通过 `A:\Develop\fusion360-urdf-ros2\Fusion_URDF_Exporter_ROS2` 导出。
> 底盘尚未在 Fusion 中处理完成，整机导出未开始。下面第 2–7 节只作为旧版本的历史盘点保留，**不得据此宣称整机孪生已完成或按它拼装模型**。

本清单归档当时可找到的 Fusion 导出物。它是**资产盘点**，不是 RViz 验收报告：本轮没有运行 ROS 2，也没有录制帧可喂入离线视图。凡未实测的结论均标为待确认。

## 1. 旧版本盘点结论（仅供参考）

- 当时机械臂部分有可归档的 ROS 2 包：`arm_description`，16 个 STL、Xacro、RViz 配置和启动文件齐全。
- 整机部分**缺件**：底盘只有 `.3mf`，没有转成 STL/URDF；电池、鹅型壳、Astra 相机、手机都没有导出网格；没有 GLB。
- Fusion 装配审计不是一棵以 `底盘` 为根的树：接地实例是 `手机:1`，根候选是 `底盘:1`，`is_tree_candidate=false`、`base_link_reachable=false`。没有闭环和多父节点。
- 这些结论不构成任务 E 的验收；项目主人已明确这些模型落后，后续一律从最新 Fusion 装配重新导出。

## 2. 资产位置

| 资产 | 位置 | 说明 |
|---|---|---|
| 机械臂 ROS 2 包 | `D:\OneDrive\Design\3D\机械臂\ros2\arm_description` | 唯一源；按项目约定不进 Git |
| 工作区入口 | `A:\Develop\esp-robot\pc\arm_stack\ros2_ws\src\arm_description` | Junction，目标已核实为上面的 D 盘目录 |
| 底盘外壳 | `D:\OneDrive\Design\3D\机械臂\底盘.3mf` | 未转网格，未进 URDF |
| Fusion 装配审计 | `C:\Users\ming8\Desktop\fusion_tree_report.json` | 只读脚本产物，未进 Git；哈希已记入清单 |
| 哈希清单 | `twin_assets.sha256` | 前 34 行相对 `arm_description`，末 2 行以 `EXTERNAL/` 标记外部文件 |

重新导出时**直接覆盖 D 盘目录**，不要在主项目下新建第二份 `arm_description`。Junction 检查命令：

```powershell
Get-Item A:\Develop\esp-robot\pc\arm_stack\ros2_ws\src\arm_description | Select-Object LinkType,Target
```

预期 `LinkType=Junction`，`Target=D:\OneDrive\Design\3D\机械臂\ros2\arm_description`。

## 3. 导出网格

16 个 STL：底座、J1 中心轴、J1 主动/从动齿轮、隔套、J2 底座、J2 臂、J3 臂、3 个 MG996R、2 个 MG90S、夹爪、夹爪主动/从动齿轮。其中 3 个 MG996R 文件内容相同，2 个 MG90S 内容相同。

Xacro 中所有 mesh 使用 `scale="0.001 0.001 0.001"`，即假定 STL 单位为毫米。这个比例尚未用实物已知长度核对；核对前不要把它当作米制可信。

## 4. 关节映射与联动

| Fusion 关节 | 类型/限位 | 当前导出行为 | 与固件对应 |
|---|---|---|---|
| 旋转 2 | continuous | 主动底座输入，MG996R.SLDPRT:1 → J1主动齿轮 | 对应 `joint_1`（CH0） |
| 旋转 10 | continuous | `mimic 旋转 2 multiplier=1.0` | 从动中心轴，不是独立输入；齿轮啮合应为反向 1:1，当前导出符号需改 |
| 旋转 35 | revolute，-2.356..0 rad | 大臂抬起 | 对应 `joint_2`（CH1），轴正方向待确认 |
| 旋转 36 | revolute，±1.5708 rad | 肘 | 对应 `joint_3`（CH2），待确认 |
| 旋转 37 | continuous | 腕 | 对应 `joint_4`（CH3），待确认 |
| 旋转 38 | revolute，0..1.8326 rad | 夹爪主动 | 对应 `joint_5`（CH4），待确认 |
| 旋转 39 | revolute，-1.8326..0 rad | `mimic 旋转 38 multiplier=1.0` | 夹爪从动；齿轮对方向待确认 |
| 刚性 1/11/15/19/24/25/41 等 | fixed | 刚性连接 | 不占控制通道 |

固件侧实际控制为 CH0–CH4 加固定 CH12，见 `CONTROL_BASELINE.md`。**不要把上表的对应关系当成已实测结论**：除 `旋转 2` 底座和 `旋转 35` 大臂外，其余映射和符号都需要实物小角度验证。

## 5. 缺件与已知不一致

1. 整机：缺底盘 STL/URDF、电池、鹅型壳、Astra 相机、手机网格；缺 GLB，Android/Filament 暂无可加载资产。
2. Fusion 根节点不一致：接地实例是手机，根候选是底盘；如果整机树要做正确，必须先确定唯一根节点并让所有零件从它可达。
3. `pc/arm_stack/ros2_ws/src/arm_debug/launch/visual_debug.launch.py` 仍寻找 `urdf/arm_platform.urdf.xacro` 和 `rviz/arm_debug.rviz`，实际导出是 `urdf/机械臂.xacro` 与 `config/display.rviz`。该启动文件目前不能直接用；本轮未改代码，先记录差异。
4. `arm_description/display.launch.py` 会自动挑选含 `<link ` 的 Xacro，因此机械臂静态显示路径与当前导出兼容。
5. 没有实测轴角反馈；即使 RViz 随目标角运动，也只能说明轨迹估计，不能证明实体到位。

## 6. 干净环境恢复步骤

1. 将 D 盘 `arm_description` 整体复制到新环境的 `pc/arm_stack/ros2_ws/src/arm_description`，或重建 Junction。
2. 校验版本：在 `arm_description` 目录执行

   ```bash
   grep -v EXTERNAL ../../twin_assets.sha256 | sha256sum -c -
   ```

   外部两个文件按 `twin_assets.sha256` 中的绝对路径另行核对。哈希不一致就停止，先查是否重新导出过。

3. 构建并加载环境：

   ```bash
   cd ~/esp-robot/pc/arm_stack/ros2_ws
   source /opt/ros/lyrical/setup.bash
   colcon build --symlink-install --packages-select arm_description
   source install/setup.bash
   ```

4. 静态显示（机械臂）：

   ```bash
   ros2 launch arm_description display.launch.py
   ```

5. 对照 `CONTROL_BASELINE.md` 的通道表检查关节正方向、夹爪联动、两端限位和一个已知长度。**这些检查尚未执行**，执行者需逐项填写结果，不得代填。

## 7. 仍需证据才能收口

- 任务 B 的成对 RGB-D 帧：任务 E 要求“离线视图读入一帧录制数据”，目前没有录制帧。
- 整机模型：补齐底盘/相机/外壳/手机资产并确定唯一根节点。
- `visual_debug.launch.py` 的路径修正，以及修正后的 ROS 2 构建验证。
- 实物静态姿态：零位照片、轴正方向、一个已知长度的尺量结果。

## 8. 正确导出路径（覆盖以上旧结论）

- 唯一权威源：Fusion 360 中打开的最新装配。当前活动文档标题为 `机械臂`，仅是机械臂；整机需先完成底盘并处理根节点，再导出。
- 唯一导出器：`A:\Develop\fusion360-urdf-ros2\Fusion_URDF_Exporter_ROS2`。它自身的 `utils.export_stl()` 负责按 occurrence 导出网格，`Write` 模块负责 URDF/Xacro/launch。**禁止手工逐个导出 STL 再自行拼装 URDF**。
- 通过本机 `http://127.0.0.1:27182/mcp` 连接 Fusion 后，调用该导出器的 `Joint.make_joints_dict()`、`Link.make_inertial_dict()`、`Write.write_*()` 和 `utils.export_stl()`，避开原脚本的弹窗和文件夹选择框； Gazebo 版本按 Fusion 装配实际选择，不得凭旧包猜测。
- 导出目标仍是 `D:\OneDrive\Design\3D\机械臂\ros2\arm_description`，通过现有 Junction 供 ROS 2 工作区使用；新导出必须重新计算 `twin_assets.sha256`，旧哈希作废。
- 底盘未处理完成前，不写“整机孪生已通”；E 的验收只能在整机装配导出并离线加载成功后进行。

## 9. 2026-11-27 导出器试跑结果（未产出可用包）

通过 `http://127.0.0.1:27182/mcp` 连接 Fusion，活动文档 `机械臂` 含底盘、鹅型壳、Astra、电池、手机和机械臂，共 22 个组件、21 个顶层实例、11 个关节。调用导出器自身的 `Joint.make_joints_dict()` / `Link.make_inertial_dict()` 成功，得到 19 个关节、21 个 link 惯量且包含 `base_link`；随后 `Write.write_urdf_sim()` 抛 `KeyError: 'base_link_1'`，导出中止，临时目录里的包不完整，未覆盖 D 盘现有包。

这不是手工拼装能绕过的失败，而是模型拓扑还没整理好：

1. `刚性 44` 把 `底盘_1` 作为父、`base_link_1` 作为子；惯量表只有 `base_link`，没有 `base_link_1`。同时 `底盘_1` 没有任何父关节，形成第二个根。
2. `刚性 46` 引用 `Astra_1`，惯量表对应的是 `astra_v1_1`；`astra v1` 是含子组件的空壳组件，违反导出器“组件只装实体、不嵌套组件”的前提。
3. `手机_1` 和 `astra_v1_1` 有惯量但没有任何关节连到树里。
4. 齿轮从动关节的 `mimic multiplier` 仍是 `+1.0`，需在运动验证后再确认符号。

收口条件：在 Fusion 里把 `base_link` 变成唯一根，去掉重复的 `base_link` 子实例，展平 `astra v1` 嵌套，给底盘/相机/手机补上到 `base_link` 的刚性关节，再重跑第 8 节的导出器路径。在此之前不宣称 E 完成。
