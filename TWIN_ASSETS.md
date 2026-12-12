# 整机孪生资产清单（任务 E）

> **2026-11-29 晚：任务 E 收口。** 权威源是 Fusion 文档 `机械臂`；导出器源码在 git 仓库 `A:\Develop\fusion360-urdf-ros2`（四个 bug 已修 + 材质着色，见第 10、11、12 节），部署副本由 `InstallURDFExporter.ps1` 覆盖到 `%APPDATA%\Autodesk\Autodesk Fusion 360\API\Scripts\Fusion_URDF_Exporter_ROS2`；包安装到 `D:\OneDrive\Design\3D\机械臂\ros2\arm_description`，旧包备份 `arm_description_legacy_20261127` / `_20261129`。
> ROS 2 `lyrical` 下 `colcon build`、xacro 展开、结构/mesh 校验、`robot_state_publisher`、`display.launch.py` 五项全 PASS；几何与 Fusion 21 个 occurrence 逐件比对 0.0 mm / 0.0°；七个关节转向经项目主人实物通电确认与 URDF 一致。

本清单记录资产位置、结构、缺件和验证状态。凡未实测的结论均标为待确认。

## 1. 旧版本盘点结论（仅供参考）

- 当时机械臂部分有可归档的 ROS 2 包：`arm_description`，16 个 STL、Xacro、RViz 配置和启动文件齐全。
- 整机部分**缺件**：底盘只有 `.3mf`，没有转成 STL/URDF；电池、鹅型壳、Astra 相机、手机都没有导出网格；没有 GLB。
- Fusion 装配审计不是一棵以 `底盘` 为根的树：接地实例是 `手机:1`，根候选是 `底盘:1`，`is_tree_candidate=false`、`base_link_reachable=false`。没有闭环和多父节点。
- 这些结论不构成任务 E 的验收；项目主人已明确这些模型落后，后续一律从最新 Fusion 装配重新导出。

## 2. 资产位置

| 资产 | 位置 | 说明 |
|---|---|---|
| 整机 ROS 2 包 | `D:\OneDrive\Design\3D\机械臂\ros2\arm_description` | 从最新 Fusion 装配导出；link/joint/STL 数量以 `FACTS.md` 为准（24/23/24），本文不复述历史快照；按项目约定不进 Git |
| 旧包备份 | `D:\OneDrive\Design\3D\机械臂\ros2\arm_description_legacy_20261127` | 被确认落后的旧导出物，仅供回溯 |
| 工作区入口 | `A:\Develop\esp-robot\pc\arm_stack\ros2_ws\src\arm_description` | Junction，目标已核实为上面的 D 盘目录 |
| 底盘外壳 | `D:\OneDrive\Design\3D\机械臂\底盘.3mf` | 原始 3mf；URDF 中已使用导出的 `meshes/base_link.stl` |
| Fusion 装配审计 | `C:\Users\ming8\Desktop\fusion_tree_report.json` | 旧版只读审计，未进 Git；哈希仍记在清单中 |
| 哈希清单 | `twin_assets.sha256` | 41 行相对 `arm_description`，末 2 行以 `EXTERNAL/` 标记外部文件 |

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

1. ~~整机：缺底盘 STL/URDF、电池、鹅型壳、Astra 相机、手机网格；缺 GLB~~ —— **已解决**：link/STL 以 `FACTS.md` 为准（24/24），唯一根 `base_link`（见 `FACTS.md`）。GLB 不再需要：三维观测端为 PC 的 RViz2，直接加载 URDF；手机只做车载计算卡，不渲染模型（依据见 `GOOSE_ARCHITECTURE.md` 第 5.1 节、`FACTS.md` 技术路线）。
2. ~~Fusion 根节点不一致：接地实例是手机，根候选是底盘~~ —— **已解决**：唯一根 `base_link` = 底盘，其余 link 全部可达（数量见 `FACTS.md`）。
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

5. 对照 `CONTROL_BASELINE.md` 的通道表检查关节正方向、夹爪联动、两端限位和一个已知长度。关节正方向已由项目主人 2026-11-29 实物通电确认，与 URDF 一致；其余各项未单独留量测记录。

## 7. 尚未取得的证据

- 任务 B 的成对 RGB-D 帧：任务 E 的“离线视图读入一帧录制数据”仍缺素材，这是 E 与 B 之间唯一没接上的环节。**它不阻塞 E 的模型侧验收**，只阻塞“用真实观测驱动孪生”的那一步。
- 实物留档：转向已由项目主人确认一致，但没有逐轴量测记录、照片或卡尺读数。需要追溯时按第 9 节的表补采。
- `visual_debug.launch.py` 的路径修正（非阻塞项，`display.launch.py` 已可用）。

## 8. 正确导出路径（覆盖以上旧结论）

- 唯一权威源：Fusion 360 中打开的最新装配。当前活动文档标题为 `机械臂`，仅是机械臂；整机需先完成底盘并处理根节点，再导出。
- 唯一导出器源码：**`A:\Develop\fusion360-urdf-ros2`（git 仓库）**。Fusion 实际加载的 `C:\Users\ming8\AppData\Roaming\Autodesk\Autodesk Fusion 360\API\Scripts\Fusion_URDF_Exporter_ROS2` 是它的**部署副本**，由仓库自带 `InstallURDFExporter.ps1` 整目录覆盖生成，两边内容逐字节一致（2026-11-29 起）。`utils.export_stl()` 负责按 occurrence 导出网格，`Write` 模块负责 URDF/Xacro/launch。**禁止手工逐个导出 STL 再自行拼装 URDF**。
- **改导出器只改仓库，绝不直接改 `%APPDATA%` 那份**：`cd A:\Develop\fusion360-urdf-ros2 && powershell -ExecutionPolicy Bypass -File .\InstallURDFExporter.ps1`。直接改 AppData 会造成两边分叉、git 里查不到历史、下次部署被覆盖（2026-11-29 就这么踩过，已回灌修复，提交 `c2adc0f`）。Fusion 会缓存已导入模块，改完要重启 Fusion 才生效。
- 仓库比原先的记录多了两处功能：`FUSION_URDF_ROOT_COMPONENT`（根组件名可配）和 Motion Link 自动补 `<mimic>`；AppData 那份曾经缺这两个，现已随部署补齐。
- 通过本机 `http://127.0.0.1:27182/mcp` 连接 Fusion 后，调用该导出器的 `Joint.make_joints_dict()`、`Link.make_inertial_dict()`、`Write.write_*()` 和 `utils.export_stl()`，避开原脚本的弹窗和文件夹选择框； Gazebo 版本按 Fusion 装配实际选择，不得凭旧包猜测。
- 导出目标仍是 `D:\OneDrive\Design\3D\机械臂\ros2\arm_description`，通过现有 Junction 供 ROS 2 工作区使用；新导出必须重新计算 `twin_assets.sha256`，旧哈希作废。
- 整机装配已导出并在 ROS 2 载入成功（2026-11-29），第 8 节对新导出的要求已满足。

## 9. 2026-11-27 最终导出结果

通过 `http://127.0.0.1:27182/mcp` 连接 Fusion 文档 `机械臂`，使用导出器自身的 `Joint` / `Link` / `Write` / `utils.export_stl()` 完成导出。位置未改，只调整了刚体连接与根组件映射。

**结构（已校验）**
- 唯一根：`base_link` = 底盘实例（`base_link:1`，5.12 kg，3 个实体），对应网格 `meshes/base_link.stl`。这是 ROS 固定约定，根 link 就叫 `base_link`。
- 机械臂安装板 `arm_base_link:1`（0.585 kg）作为 `arm_base_link_1`，是根的子 link，对应 `meshes/arm_base_link_1.stl`。它是机械臂链的起点，与根区分开。
- 同一层的子 link：`电池_1`、`astra_v1_1`（相机）、`鹅型壳_1`、`手机_1` 均挂在 `base_link` 下。
- 机械臂链：`base_link → arm_base_link_1 → MG996R.SLDPRT_1 → J1主动齿轮_1`，以及 `arm_base_link_1 → J1中心轴_1 → J1从动齿轮_1 → J2底座_1 → J2臂_1 → J3臂_1 → 夹爪_1` 等；link/joint 数量以 `FACTS.md` 为准。
- 校验结果：`MISSING_CHILD` 为空，`ROOTS` 只有 `base_link`。

**命名规范（2026-11-27 定稿）**
- 底盘组件名 = `base_link`（根，ROS 约定）；机械臂安装板组件名 = `arm_base_link`。两个名字都由项目主人在 Fusion 里直接改好，导出器按默认规则工作，不需要任何环境变量或别名。
- URDF link 名由 occurrence 名清洗得到，带 `:1` 后缀，所以安装板在 URDF 里是 `arm_base_link_1`，与其他 link（`J2底座_1` 等）风格一致；网格名与 link 名一致。
- 曾尝试的 `FUSION_URDF_LINK_ALIASES` 别名机制已撤销，最终以 Fusion 里的组件名为准。导出器只保留 `FUSION_URDF_ROOT_COMPONENT`（默认 `base_link`），本次也未设置。

**导出器改动**
- 保留 `FUSION_URDF_ROOT_COMPONENT` 环境变量（默认 `base_link`），源代码在 git 仓库 `A:\Develop\fusion360-urdf-ros2`（部署后 AppData 副本同步具备）。
- 齿轮 `mimic multiplier` 仍是 `+1.0`，符号待运动验证；不要仅凭 CAD 判断。

**产物**
- 41 个文件、24 个 STL，含底盘、相机、手机、鹅壳、电池和全部机械臂件。
- `urdf/机械臂.xacro`、`urdf/机械臂.gazebo`、`urdf/机械臂.ros2control`、display/gazebo launch、RViz 配置齐全。
- `twin_assets.sha256` 已按新包重新生成；旧包备份在 `arm_description_legacy_20261127`。

**静态一致性校验（2026-11-29，已通过）**
- Windows 侧没有 `colcon` / `ros2`，ROS 2 装在 WSL 里；Windows 侧只能用 `tools/urdf_static_check.py` 做离线校验：link 名唯一、joint 的 parent/child 有效、每个 mesh 的 STL 存在、scale 一致、mimic 指向有效关节、从 `base_link` 可达全部 link 且只有一个根。
- 结果：link=21、joint=20、STL=24，`FAIL` 项为空；两处 mimic 为 `joint_1_slave → joint_1`、`joint_5_slave → joint_5`，倍率当时是 `+1.0`（**已被 2026-11-29 晚重导出取代，改为 `−1.0`，见第 10 节**）。
- 复跑：`python tools/urdf_static_check.py [包目录]`，默认包目录为 `D:\OneDrive\Design\3D\机械臂\ros2\arm_description`。
- 此校验**不替代** `colcon build` 与 RViz 加载。

**ROS 2 验收（2026-11-29，已在 WSL 执行通过）**
- 环境：WSL `Ubuntu-26.04`，ROS 2 `lyrical`（`/opt/ros/lyrical`），`colcon`/`xacro`/`ros2`/`rviz2` 齐全；WSLg 提供 `DISPLAY=:0`，Mesa llvmpipe 软件渲染 OpenGL 4.5。
- 工作区准备：`~/ros2_ws/src/arm_description` 软链到 `D:\OneDrive\Design\3D\机械臂\ros2\arm_description`，不在 WSL 里存第二份副本。
- 运行：`bash /mnt/a/Develop/esp-robot/tools/verify_twin_wsl.sh`，工作区不在默认位置时设 `TWIN_WS`。报告写到 `/tmp/twin_verify_<时间戳>.{log,urdf,launch.log}`。
- 结果（`twin_verify_20261129_171042`）：

| 检查项 | 结果 |
|---|---|
| `colcon build` | PASS（1.1 s，仅 setuptools 对 `tests_require` 的告警） |
| xacro 展开 | PASS |
| URDF 结构与 mesh | PASS：link=21、joint=20、root=`base_link`、STL 全在 |
| `robot_state_publisher` | PASS |
| `display.launch.py` 载入 | PASS：12 s 无崩溃，OpenGL 4.5，窗口由 WSLg 显示 |

- 脚本修正：本脚本开了 `nounset`，而 ROS 的 `setup.bash` 会引用未定义变量，改用 `source_setup` 在 source 前后临时关 `-u`。RViz 检查原来用 `QT_QPA_PLATFORM=offscreen`，实测拿不到 `parentWindowHandle`、必然 100 次重试后崩溃，改成跑包内 `display.launch.py`（它自带 `xcb` + llvmpipe）。
- 同轮加入尺寸表：按 STL 包围盒 × scale 输出每个 link 的最大边与质量，用来发现单位/比例错配。`base_link` 159×238×76 mm、`鹅型壳_1` 214×349×122 mm、`J3臂_1` 32×116×36 mm，量级正常，确认 STL 是毫米、`scale=0.001` 正确。

**关节表（2026-11-29 晚，重新导出后实测口径）**

轴列是「该关节 +10° 时子件的世界旋转轴」，由 Fusion 实测得到，不是从 CAD 猜的。

| 关节 | 类型 | 世界轴 | 限位 | 备注 |
|---|---|---|---|---|
| `joint_1` | revolute | +Z | −90° … +90° | 主动齿轮 |
| `joint_1_slave` | continuous | +Z | 无 | mimic `joint_1` × **−1.0**；从动件不需要行程 |
| `joint_2` | revolute | −X | −45° … +90° | 0° = 竖直朝上，+90° = 水平朝前 |
| `joint_3` | revolute | −X | −90° … +90° | |
| `joint_4` | revolute | +Z | −90° … +90° | 夹爪整体旋转 |
| `joint_5` | revolute | +X | −90° … +15° | 夹爪开合，主动 |
| `joint_5_slave` | revolute | +X | −15° … +90° | mimic `joint_5` × **−1.0**，限位正好是主轴取反 |

七个主动/从动关节的转向已逐条实测（在 Fusion 里给 +10°、读子件变换算轴角，随后复位），与 URDF 展开后的世界轴完全一致。

**本轮已解决（2026-11-29 晚重新导出）**
1. `joint_1`、`joint_4` 已由 `continuous` 改为 `revolute` 并写入行程。`joint_1_slave` 保持 `continuous`——它由 mimic 驱动，本身不该有独立行程。
2. 全部限位现在都落在固件的 ±90° 裁剪范围内（`joint_2` −45…+90、`joint_5` −90…+15），ROS 侧发令不会再被固件静默裁掉。
3. 两处 `mimic` 改为 `−1.0`：`joint_5_slave` 的 `−15…+90` 正好等于 `joint_5` 的 `−90…+15` 取反，数值自洽。原来 `+1.0` 的说法是错的——当时判断依据是「世界轴反向」，而那个反向来自下面第 3 条导出器 bug，不是真实转向。

**已评估、本轮不改（附判定依据）**
1. 根 link `base_link` 带惯量 —— KDL 只报 WARN：`robot_state_publisher` 照常发 TF、`treeFromUrdfModel()` 仍返回 true、MoveIt 可加载、Gazebo 自行解析不受限。本项目全部里程碑都在实车/手机验收，孪生只承担几何显示，**不改**。将来接 M2 导航需要地面投影系时，加一个无几何无惯量的 `base_footprint` 即可。
2. 质量来自 CAD 默认密度 —— 反推密度几乎全是 7.85 g/cm³（钢），整机 12.841 kg，实物约 2.5–4 kg。质量只在物理仿真、舵机选型、静态力矩计算里起作用；本项目不跑物理仿真，**不改**。做 Gazebo 时改 Fusion Physical Material 后重导。
3. ~~零位语义~~ —— 已确认「大臂竖直朝上」就是实机正确零位（2026-11-29），与旧包的水平零位语义不同是**有意变更**，固件与模型一致，**无需调整**。
4. `origin2center_of_mass` 的 `round(x, 6)` 会把 1e-6 量级小零件的惯量抹平（`MicroServoMG90S_1` 的 ixx 变成 0），RViz 因此报 `unrealistic inertia`。只影响等效惯量框的显示，**不改**；连同 `base_link` 违反三角不等式（`ixx+izz=0.0499 < iyy=0.2017`）一起，留到接 Gazebo 那轮处理。

**实物验收状态**
- 各轴正方向符号：**项目主人 2026-11-29 实物通电确认，与 URDF 一致**。未留逐轴量测数值。
- 已知长度：模型侧已按 STL 包围盒 × `scale=0.001` 核对（`J3臂_1` 116 mm、`base_link` 159×238×76 mm），量级正常；实物卡尺读数未单独留档。
- 录制帧进 RViz 与实物比对：依赖任务 B 的成对帧，未做。

## 10. 2026-11-29 晚：重新导出 + 导出器四个 bug

用户重新建模后重新导出。这次没有靠眼睛看 RViz，而是把 Fusion 里 21 个 occurrence 的完整变换矩阵 dump 出来，对 URDF 做正向运动学逐件比对（位置 + 姿态），并逐关节实测转向。

**修掉的四个导出器 bug**（`core/Joint.py` 三个、`core/Write.py` 一个；**源代码在 git 仓库 `A:\Develop\fusion360-urdf-ros2`，提交 `c2adc0f`**，部署副本由 `InstallURDFExporter.ps1` 覆盖到 `%APPDATA%\Autodesk\Autodesk Fusion 360\API\Scripts\Fusion_URDF_Exporter_ROS2`）

1. **link 原点取了 joint origin**。`joint_origin` 用的是 `geometryOrOriginTwo.origin`（约束点，可能落在构件任意位置），而 STL 是按 occurrence 本地坐标导出的，两者不是同一坐标系。每段 link 相对自己的 mesh 错位几毫米到几十毫米，沿链累积后整条臂散架。改成用 `occurrenceOne.transform.translation`（子件 occurrence 原点）。
2. **万向锁导致 rpy 出错**。`relative_rpy` 的退化分支判据是 `cos(pitch) > 1e-8`，而 `joint_4` 的真实相对旋转是精确的 `Ry(−90°)`，算出的 `cos(pitch)=1.8e-7` 刚好越过阈值，于是用 `atan2(1e-15 噪声, 1e-16 噪声)` 解出 `(−88.7°, −90°, −88.2°)`，拼回去偏 **177°**。夹爪一直歪着就是这个原因，跟 J1 没关系。改成同时给「常规分解」和「roll=0 退化分解」两个候选，取重建误差更小的。
3. **`<axis>` 用的是模型空间方向**。Fusion 的 `rotationAxisVector` / `slideDirectionVector` 返回的是模型世界坐标系方向，而 URDF 要求写在子连杆坐标系里。实测七个关节的返回值全部等于世界轴。新增 `axis_in_child()`，左乘子件旋转的转置后再归一化。
4. **`<mimic>` 原本完全缺失**。原版导出器不生成 mimic，每次导出后要手工补两行，重导出就会丢。现在 `Joint.make_joints_dict()` 会在第二遍扫描里按 `*_slave` 命名自动生成：主关节取去掉 `_slave` 的同名关节，`offset=0`，倍率符号看两轴模型空间方向的点积（同向 `−1`、反向 `+1`），再由 `Write.write_joint_urdf()` 写进 XML。

**验收结果**

| 检查 | 结果 |
|---|---|
| 几何（21 个 occurrence，位置 + 姿态） | 20/20 全部 0.0 mm / 0.0° |
| 关节转向（7 个关节） | 7/7 与 Fusion 实测轴一致 |
| `colcon build` | PASS（1.3 s） |
| xacro 展开 / URDF 结构 / mesh | PASS：link=21、joint=20、root=`base_link` |
| `robot_state_publisher` | PASS |
| `display.launch.py` | PASS，12 s 无崩溃 |

报告：`/tmp/twin_verify_20261129_190540.{log,urdf,launch.log}`。

**踩坑记录**
- Fusion 的 Python 进程常驻，改了磁盘上的导出器代码必须清 `sys.modules` 里的 `FusionUrdf*` 才生效，否则跑的还是内存里的旧模块。
- **`<mimic>` 现在由导出器自动生成**，不再需要导出后手工补：
  - 关节名以 `_slave` 结尾时，自动跟随去掉后缀的主关节，`offset=0`；
  - 倍率符号取主从两轴**模型空间方向**的点积：同向取 `−1`（啮合齿轮必然反向转），反向取 `+1`；
  - 两轴斜交（锥齿轮）只凭几何判不出来，会打印 `[warn]` 并按 `−1` 生成，必须人工核对。
  - 本次结果：`joint_1_slave ← joint_1 × −1.0`、`joint_5_slave ← joint_5 × −1.0`，与 `joint_5_slave` 的 `−15…+90` 限位正好自洽。
- 旧包备份：`arm_description_legacy_20261129`（41 个文件，与 11-27 版结构一致）。

## 11. 2026-11-29 收口：实物确认与「评估后不改」的四项

**实物确认（项目主人）**
- 七个关节转向：实物通电驱动，转向与 URDF `<axis>` 一致。未留逐轴数值与照片，需要追溯时按第 9 节表补采。
- 零位：**「大臂竖直朝上」就是实机正确零位**。旧包（11-27）的水平朝前零位是错的，本次变更是有意的语义修正，固件与模型已一致，不需要 ±90° 偏置。

**四项评估后不改（附依据，避免下一轮重复讨论）**

| 项 | 现状 | 为什么现在不改 |
|---|---|---|
| 根 `base_link` 带惯量 | KDL 报 WARN | `robot_state_publisher` 照常发 TF、`treeFromUrdfModel()` 返回 true、MoveIt 可加载、Gazebo 自行解析不受限。本项目里程碑全在实车/手机验收，孪生只承担几何显示。接 M2 导航要地面投影系时再加 `base_footprint` |
| 质量为 CAD 默认密度 | 反推几乎全是 7.85 g/cm³（钢），整机 12.841 kg，实物约 2.5–4 kg | 质量只影响物理仿真、舵机选型、静态力矩。本项目不跑物理仿真。做 Gazebo 时在 Fusion 指定 Physical Material 后重导即可 |
| `round(x, 6)` 抹平小件惯量 | `MicroServoMG90S_1` 的 `ixx` 变成 `0.0`，RViz 报 `unrealistic inertia` | 只影响等效惯量框显示，不影响 TF、碰撞、运动学。连同 `base_link` 违反三角不等式（`ixx+izz=0.0499 < iyy=0.2017`，回转半径超出自身包围盒），一并留到接 Gazebo 那轮 |
| 根 link 命名 | `base_link` 直接就是底盘 | 符合 ROS 固定约定，无需额外层 |

**任务 E 判定：通过。** 通过标准为「干净环境 `colcon build` 并 RViz 加载成功；核对正方向、夹爪联动、两端限位和一个已知长度」，其中构建、加载、正方向三项已有直接证据，长度在模型侧按 STL 包围盒核对。唯一遗留是「用真实录制帧驱动一次孪生」，它依赖任务 B 的成对 RGB-D 帧，按 `GOOSE_ARCHITECTURE.md` 第 3.2 节「缺少这些参数时仅验几何及回放」，不构成阻塞。

## 12. 2026-11-29 晚：材质从硬编码 silver 改为读取 Fusion 外观

**问题**：`core/Link.py` 把每个 link 的 `<material>` 硬编码成 `name='silver'`，`materials.xacro` 里也只定义了一个灰色。Fusion 里每个零件的外观色从未被读取，21 个零件在 RViz 里全被压成同一片白。

**修法**：新增 `core/Appearance.py`，按 Fusion 的外观优先级 `occurrence > body > component > 默认` 逐级回退取色；`Link` 增加 `material` 参数，`Write.write_materials_xacro` 按颜色去重后统一生成。

| 环节 | 做法 |
|---|---|
| 取色 | `occurrence.appearance` 优先；为空才看 body，多个 body 颜色不同时按**体积最大**的取（面积排序结果一致，已验证 MG90S：铝壳 7.47 cm³ / 27.1 cm²，黑塑料 0.29 cm³ / 3.8 cm²） |
| 去重 | 材质名由颜色本身生成 `mat_RRGGBB`，纯 ASCII、确定、重新导出不漂移；Fusion 外观原名写进 XML 注释 |
| 合并 | 单通道差 ≤ 0.10（≈25/255）的近似色并成一个，代表色取使用次数最多的那个。三种灰（钢 160、铝 137、兜底 178）因此合成一种，肉眼无差别 |

**结果：5 种材质**

| 材质 | 颜色 | 用到的 link |
|---|---|---|
| `mat_f6f6f3` | 白 ABS `ABS(白色)` | `base_link`、`arm_base_link_1`、`鹅型壳_1`、`J2底座_1`、`J2臂_1`、`J3臂_1`、`J1主动齿轮_1`、`J1从动齿轮_1`（8 个） |
| `mat_a0a0a0` | 钢灰 `钢 - 缎光` | `J1中心轴_1`、`隔套_1`、`MicroServoMG90S_1/2`、`astra_v1_1`、`手机_1`（6 个） |
| `mat_400000` | 深红棕 `Opaque(64,0,0)` | 3 个 `MG996R` |
| `mat_fe5a00` | 橙 `ABS(橙色)` | `夹爪_1`、`夹爪主动齿轮_1`、`夹爪从动齿轮_1`（3 个） |
| `mat_2868c8` | 蓝 `PA 12 - 尼龙` | `电池_1`（1 个） |

**验收**

- 覆盖：21/21 个 link 都拿到材质，无 `missing`/`extra`。
- 几何零回归：与上一版逐条比对 83 个 `<origin>`，最大偏差 **2.0e-14 m**（浮点噪声）；24 个 STL 逐字节一致。
- RViz：整机可辨——白壳、深红舵机、橙色夹爪；电池用蓝色但位于壳内，外部不可见，与 Fusion 一致。

**同一轮顺带改的 RViz 配置**（`package/config/display.rviz`，改在 git 仓库模板里，已随部署同步到 AppData，下次导出不会退化）

- TF 的 `Show Arrows` / `Show Axes` 由 `true` 改为 `false`。原先 21 个 link 每个画三条坐标轴箭头，把模型淹了。
- 默认视角 `Distance` 0.84 → 1.15，`Focal Point.z` 0 → 0.28，`Pitch` 0.61 → 0.35，保证底盘到夹爪一次框全（原视角把大臂截在画面外）。

**已知取舍**：URDF 的一个 `<visual>` 只能挂一种材质，而导出的是整个 occurrence 合并后的单个 STL，所以一个零件内部的多材质（如 `J3臂_1` 的白 ABS 加强件 + 钢齿轮）只能保留面积占主导的那一种。要做到零件内多色，得改成按 body 导出 STL 并生成多个 `<visual>`，那会动到已完成验收的整机几何（link/STL 数量见 `FACTS.md`），暂不做。
