# 工程事实源（单一权威）

本文只记录**当前为真的工程契约与已经拍板的技术路线**。每条必须带出处。过程、试错、已推翻的结论不写这里，见 `.workbuddy/memory/`。

其他文档引用本文，不复制事实。发现事实冲突时，先更新本文并解决冲突，再改引用处。

## 物理与机械契约

| 契约 | 出处 |
|---|---|
| 整机是履带移动机器人；`base_link` = 底盘本体（不是固定基座），有 x/y/yaw 自由度 | `chassis/README.md`、`TWIN_ASSETS.md`、`GOOSE_ARCHITECTURE.md` 第 1 节 |
| 机械臂不是五轴：J1/J2/J3 定位置，J4 滚转，J5 夹爪（mimic），J6 **相机**云台俯仰（Astra 相机挂在它下面）；笛卡尔接口只能 `move(x,y,z,roll)` | `GOOSE_ARCHITECTURE.md` 第 2 节（CH0–5/CH5=joint_6）、第 8.1 节（`look` 转云台）、`arm/src/` |
| 整机 URDF = **25 link / 24 joint / 24 STL**，根 `base_link`；2026-12-12 新增 `astra云台_1_*` 四 link、joint_6 与两个刚性关节；2026-12-20 新增无质量光学系 link `camera_optical_frame`（fixed joint 挂 Astra link，无 STL/visual/collision/inertial）。本条为 link/joint 计数的唯一权威 | 实测 `D:/OneDrive/Design/3D/机械臂/ros2/arm_description/urdf/机械臂.xacro`（2026-12-20 导出，SHA-256 前缀 `e9bfbdd0`，grep `<link`/`<joint` 得 25/24）、`verify_twin.py`、`.workbuddy/memory/2026-12-20.md` |
| 零位 = 大臂竖直朝上，**不加偏置**；`joint_2=+90°` 才是水平 | 项目主人实物通电确认，`.workbuddy/memory/2026-11-29.md` 第 45 行 |
| mimic：`joint_1_slave←joint_1×−1`、`joint_5_slave←joint_5×−1`；真正带动臂的是从动轴 | URDF、IK 实测 |
| 三份 `.cargo/config.toml` 的 `target-dir` 固定 `A:/ct`，不许另建 | 三份 config，产物路径契约 |

## 技术路线（已拍板，非取代关系）

**研发主线**　以整机数字孪生为研发基础，仿真与实机共用机器人能力，代码级 RUA 负责决策，模型端点可替换。优先验证空间感知、可达性和移动操作，同步实测本体在目标任务中的能力。暂不自行训练大型 VLA。动作预演、技能复用和经验提取列为待验证方向。出处为项目主人确认的技术路线评审方案，研发顺序与验收见 `GOOSE_ARCHITECTURE.md` 第 5.2、5.3 节。

| 路线 | 用途 | 权威文档 | 状态 |
|---|---|---|---|
| RViz2 + ROS 2 观测线 | 产品运行时的三维观测：真实遥测/定位驱动模型显示 | `GOOSE_ARCHITECTURE.md` 第 5.1 节、`DIGITAL_TWIN_NEXT_STEPS.md` | 正式路线，2026-11-29 定调「只用 ROS 2 官方栈、观测端固定在 PC」 |
| MuJoCo 物理仿真线 | 整机移动操作、机械设计验证、工具开发和 RUA 评测，独立启动并隔离数据源 | `GOOSE_ARCHITECTURE.md` 第 5.2 节、`pc/twin/` | 仿真源码已入库（`3d9a6fb`）；任务 T 整机移动仿真验收 9/10（T0 计数断言已随新增光学系 link 更新为 25/24；T0s 静止靶标像素 1.00 px 是阈值 <1 的边界值，由内参 depth→color 缩放变化引起，未改阈值，2026-12-20，`pc/twin/verify_twin_mobility.py`）；`verify_twin.py` 15/15（F 组判到位后稳态误差，瞬态滞后记 DIAG）。仿真臂限位按 URDF 收紧（J2≥−45°、J5≤+15°、J6 锁 0°），固件默认值更宽松且 J6 符号相反，真机固件未改。Fusion 导出器嵌套件相机位姿已修复（`fusion360-urdf-ros2` 的 `af4a8c4`，`world_matrix()` 用 `transform2`），正式路径 xacro 中 Astra link 在 base 上方 10.9 cm；**Astra 相机挂在 `joint_6`（相机云台俯仰）下面**，随 J6 俯仰（URDF 限位 −28°…0°），不随 J1–J5。2026-12-20 起仿真 goose 机位改挂 `camera_optical_frame`（位姿由 URDF 关节链正解、随 J6 动、内参用彩色口），不再使用 assumed quat/连杆原点；导出器已支持把装配内用户坐标系导出为无质量 fixed link。光学系原点为 CAD 摆位；真实 RGB 光心/光轴仅有近似标定（`pc/calibration/rgb_optical_extrinsic.json`，`status=approximate`，rms 未达合格线，见下条），G0 仍未验证。实机对照仍按第 5.2 节第 4 步执行 |
| 孪生建模债（已知未修） | `joint_1`（电机齿轮）与 `joint_1_slave`（中心轴，真正带动整臂）各挂一个位置伺服、二者之间无 gear/equality 约束，齿轮网格接触互相顶 → 瞬态滞后约 49°、2.4 s 才到位；`joint_5_slave` 同理。理想做法：为 mimic 生成 equality 约束并排除齿轮对碰撞。 | `pc/twin/verify_twin.py` 的 F3 DIAG 实测、`pc/twin/mjcf.py` 的 `_actuator_lines` |

### 移动操作与工具契约

- **车头与导出坐标。** 项目主人确认实车 Astra 镜头朝车头；正规约定与架构第 5 节一致：整机 `base_link` 前 X、左 Y、上 Z，`pc/twin/twin.py:base_pose`、`_write_chassis` 均按 +X 前向。2026-12-20 项目主人修正 Fusion 根零件局部系后，`base_link` 局部轴为单位阵，**base +X = 世界 +X = 车头**（Fusion MCP 只读复核 `worldX_in_base_local=(1,0,0)`）。正式 xacro 于 2026-12-20 重新导出（SHA-256 前缀 `e9bfbdd0`，25 link/24 joint，含 `camera_optical_frame`），Astra link 在 base 局部 `(0.05635, 0.00001, 0.10925) m`（+X 侧）、电池在 −X 后端。依据 `.workbuddy/tmp/fusion-mcp/g0_recheck.py` 与导出器 `fusion360-urdf-ros2@af4a8c4` 的 `utils/utils.py:world_matrix`（取相对根零件的变换，整车与根零件同时旋转不改变该相对变换）。
- **车载视觉基准。** 鹅头彩色口已有装机实拍。五帧索引见 `pc/calibration/fpv_reference.json`（五张摘要逐一匹配，取自 2026-12-13 `calib_data3.json`），来源为 `calib_collect3.py` 对 `pc/rua_esp/live_view.py` 的 FPV 采集。相机云台（`joint_6`）指令角与实际俯仰角不一致：2026-12-20 实拍（每次先回零再切目标）图像纯旋转测得指令 −4/−8/−12/−16/−20/−24° 对应约 1.0/3.1/7.2/9.6/13.0/16.6°，小角度粘滞；项目主人不安排量角、接受近似值。2026-12-20 真机单轴小幅扫描（`.workbuddy/tmp/joint_gain/`，FPV 夹爪掩膜特征与孪生灵敏度对照、J6 用棋盘格角点射线）：J1 指令 −8…+8° 累计实际约 8.8°（0.55，分档约 0.33–0.78）、回零残差约 2.5°；J2 −8…+8° 累计约 12.1°（0.75，分档 0.30–1.13）、回零残差约 2.2°；J6 −4/−8/−12/−16/−20° 实测 1.2/2.4/7.8/9.0/12.9°（小角约 1/3，≥12° 约 0.6）；J5 开合随指令线性、重复性好（回零差约 1 px，像素灵敏度约 3 px/°）；J3 指令 40→85°（45° 变化，预期约百像素）图像无可见响应；J4 首次 0/45/90° 无响应（夹爪侧对相机），重新移动后 −45/45/90° 明显旋转（橙色掩膜宽 132/164/231 px），疑舵机/接线接触不良，待查。实际/指令比 0.6–0.67 与舵机按 180° 脉宽驱动 270° 舵机的行程差数值相符，但舵机型号未确认（待看标签），且该假设不解释粘滞回差与 J3 不响应。其余关节记录为舵机开环指令，不能替代实测姿态。CAD 的 Astra 连杆原点不能直接认定为 RGB 光心：2026-12-20 重新导出后 xacro FK 在 J6=0 时 Astra 连杆原点为 base `(0.05635, 0.00001, 0.10925) m`（+X 侧），原点落在 Astra 网格包围盒内部；`joint_6` 随相机云台俯仰（URDF 限位 −28°…0°），Astra 连杆原点到旋转轴半径 34.72 mm、全行程最大位移 16.8 mm。`camera_optical_frame` 原点是 CAD 摆位，真实 RGB 光心/光轴仅有近似标定`pc/calibration/rgb_optical_extrinsic.json`（`status=approximate`，12 帧立放 free + 图像俯仰角，rms 1.486 px 未达 1.0 px 合格线；`T_optical_frame_rgb` 平移 (−12.19, −3.98, −3.97) mm、旋转 2.80°，绕/沿相机 X 轴不可辨、平移 y/z 弱可辨）。2026-12-20 起 `scene_goose.json`、`scene_parking.json`、`scene_grounding.json` 的 goose 机位改挂 URDF 光学系 link `camera_optical_frame`（位姿由关节链正解、随 J6 动），不再使用 assumed quat/连杆原点假设。渲染内参由 `pc/twin/mjcf.py:load_calibration` 读彩色口（fx=fy 544.30、cx=313.96、cy=235.46、FOV 60.9°×47.59°、k1=0.1035/k2=−0.1364/k3=−0.0795），与实拍同口径。2026-12-20 起仿真 `pc/twin/mjcf.py:_optical_cam_pose` 在上述光学系 link 下叠加该近似外参。按 `pc/rua_esp/verify_fpv.py` 复核（退出码 1），停车与换目标两场景均 `failed`：双颚已可见（像素计数 1326–3936）、实拍颚尖端点跨中线成立，但仿真双颚质心的垂直顺序与实拍相反（实拍 ex_00 质心 y=116.6 > ex_01 46.7，即 ex_00 更低；仿真 ex_00 112.6 < ex_01 126.5）。整只夹爪投影宽度实拍/仿真 213/220、252/243、183/190 px（差 ≤4%），排除内参与尺度大错；颚尖纵向仿真 ex_00/01 为 176/158 对实拍 255–259/118–123、j1 三档仿真实拍差约 17–27 px；J1 ±9° 扫描实拍中点横移 158.5 px、仿真 264 px，比值 0.60，与此前 J6 俯仰实测 0.6–0.7× 一致；同一指令位姿两次采集（`calib_data3` 的 j1_+00 与 `calib_data4` 的 j3_+62）实拍颚尖 y 差约 25 px（≈2°）。判断为舵机开环导致指令角≠实际关节角（比例与重复性），不是光心/内参问题。2026-12-20 `verify_fpv.py` 方向判据按第 5.2 节文字改正为「仿真质心顺序与实拍一致 + 实拍端点跨中线」（旧码以质心 y 与 240 比较，连实拍质心 117/47 也不满足），改正后两场景仍 `failed`。下一步先排查真机 J3 不响应、J4 间歇失灵（通道 CH2/CH3 接线、舵机与舵盘）并确认舵机是否 270° 行程；硬件复核后用各轴实测比例/零偏决定改固件脉宽映射或模型传动比，再重跑 G0。独立留出：现有 FPV 样本共 38 组（`calib_data*.json` 10/8/14/6 组），全部为同日同一台架、同一装机与相机，只有指令关节角（首批 10 组因到位判定早退、姿态不可信作废，五帧取自 `calib_data3`），其余同源同期，无独立留出、无误差预算。证据：`pc/rua_esp/runs/fpv/<scene>/report.json` 与对照图；过程见 `.workbuddy/memory/2026-12-20.md`。按第 5.2 节 G0 判据车载能力未验证；车载停靠、近场抓取均未验收。放行条件见 `GOOSE_ARCHITECTURE.md` 第 5.2 节。
- **远近场感知。** 远场使用有效 RGB-D 建图、定位目标和规划停靠。近场抓取的实时视觉输入只有 RGB，仿真与实机都须在关闭整帧实时深度的条件下验收。允许使用进入近场前的带时间和坐标系的观测、已核验的标定与运动学。历史点、几何估计与当帧实测分开标注。出处为项目主人确认的抓取条件及技术路线，传感器实测边界见 `ASTRA_CAMERA.md` 第三节，候选方法与验收见 `GOOSE_ARCHITECTURE.md` 第 5.4 节。
- **只读观测（look / locate）。** `look` 绑定证据帧。F1 直接测量须有当帧目标的有效深度，禁止用背景或零点代填。观测时效自采集时刻起算，采集延迟与接收后过期分开；采集时刻来自帧源自身时基（孪生单调钟、回放时钟、墙钟仅在到达瞬间比较），缺失、时基不符或超前即拒绝。`simulation_assumed` 外参只对来源为孪生的帧可用，回放保留录制时原始来源。发布实机车身点须核验对应姿态的安装外参。实机误差表和安装外参尚未验收。验收：`pc/rua_esp/verify_observation.py` 21/21、`verify_observation_regression.py` 16/16、`verify_observation_framework.py` 8/8（需已安装 `uni-robot-agent` 0.2.x）。依据 `GOOSE_ARCHITECTURE.md` 第 5、5.4、6、8.1 节，复验条件见 `pc/rua_esp/README.md`「只读观测复验」。
- **仿真静止条件。** `pc/twin/scene_mobility.json` 的相机静止对照机制：场景把 `table` 移出行程后须补 z=0 履带支撑面，控制器只写平面 (x,y,yaw)、垂直交给重力与接触，避免底盘悬空与 qvel_z 覆写把重力积分成持续下沉；复原旧配置 T0s 必然失败（判定性检查）。判据为 `verify_twin_mobility.py` 的 T0s 在底盘零指令 2.5 s 下车身位移 <1e-3 m、光心位移 <1e-3 m、静止靶标像素 <1 px。2026-12-20 内参由 depth 改读彩色后，静止靶标像素到 1.00 px（阈值 <1 的边界，由内参缩放变化引起，未改阈值），任务 T 回归 9/10。出处 `pc/twin/twin.py:_write_chassis`、`pc/twin/scene_mobility.json:platforms`、`pc/twin/verify_twin_mobility.py:T0s`，过程见 `.workbuddy/memory/2026-12-19.md`、`.workbuddy/memory/2026-12-20.md`。
- **底盘必须可移动。** 整机模型、默认场景和任务验收均须保留上文规定的底盘自由度。允许停车操作，禁止把底盘固连世界或把所有目标预放在臂展内来代替移动操作。出处为项目主人明确否决固定底盘的决定及上文物理契约。
- **共用工具。** 同一策略、提示、工具及其感知、规划、任务核验逻辑适用于两端。后端负责接入各自的传感器、执行器和标定配置。仿真真值仅供独立评测，禁止向策略或工具提供实机无法获得的信息。出处为项目主人确认的仿真与实机共用方案。
- **复用框架。** 运行时、调度和回执采用 [uni-robot-agent](https://github.com/Open-RUA/uni-robot-agent)，本项目实现本体适配和共享能力。出处为项目主人关于框架分工的决定，见 `.workbuddy/memory/2026-12-12.md`「RUA 路线改为接真实框架」。
- **抓取执行链。** 策略 → `move_joints` 工具（关节角序列，非开度）→ EnvironmentService → `ArmLink` UDP 紧凑 JSON → 孪生或真机。框架自带的 `grasp` 工具是开度语义，本臂夹爪 `fixed` 无开度反馈，不适用。出处 `pc/rua_esp/README.md`、`pc/rua_esp/backend.py`。
- **不结单。** 环境侧没有物体位姿真值与夹持力反馈，`finish()` 的 `task_success` 恒 `None`；抓取是否成功由人看 monitor 画面判定。出处 `pc/rua_esp/backend.py` 的 `finish`。
- **IK 模型唯一来源。** `pc/rua_esp/ik_solver.py` 在导入时从 junction 的正式 xacro（`pc/arm_stack/ros2_ws/src/arm_description/urdf/机械臂.xacro`）读取限位与几何，不读副本；可用 `ARM_XACRO` 覆盖。出处 `pc/rua_esp/ik_solver.py`。
- **可达性与停靠（Q + P + T）。** 共享核心按「终点无解 / 路径中间点无解 / 路径干涉 / 无碰撞模型 / 可达 / 证据不足」分层判定；无解返回限位内最近可达解与三维偏差，不静默截断，`backend.step_pose` 对无解位姿拒收不下发。规划只接受当帧 `base_link` 三维观测点，二维或外参扣留即拒绝；路径干涉由调用方注入碰撞模型（未注入只报 `path_unverified`，不冒充可达）。接近路径的预抓点高度固定 `0.300 m`、XY 取观测点加偏移，与 `trajectory.build` 共用 `NOMINAL_GRASP_XY_M (0.240, 0.060)` 与 `PRE_GRASP_M`，低观测 Z 不再把预抓点压低。停靠位取仿真标称夹持点 XY `(0.240, 0.060)`、Z 随观测由 IK 验证；首版仅直行停靠（横向偏差 >0.015 m 拒绝 `requires_lateral_motion`），停车后须用新帧重新定位复核，旧观测退入历史（无跟踪点选以 `superseded_by_new_look`；有活动文本跟踪时随新帧以 `tracked_frame_updated` 替换）。出处 `pc/rua_esp/reachability.py`、`trajectory.py`、`verify_reachability.py`（软件回归，缺项：10 个台架实测可达位姿待真机数据）、`pc/twin/scene_parking.json`。
- **中文指物与轻量跟踪（G）。** `locate(text)` 只做确定性中文属性词表解析（颜色红/蓝、类别方块类、方位左/右；词表外或无图像分割依据的类别如杯子/袜子一律 `text_unparsed`）与当帧 RGB 颜色连通域候选（`MIN_REGION_PIXELS=80`）；候选带像素区域、采样像素与来源。多个同类候选且未指方位拒绝 `ambiguous_candidates` 并附 `clarification` 追问载荷（左/右选项），不擅自挑选、不登记实时点；唯一候选登记实时层。已指认目标由后续 `look` 轻量跟踪逐帧更新采样像素（关联门限 24 px），`tracker.history` 每条绑定 `frame_id`、该帧 `T_base_from_optical`、标定 ID/模式与三维点重投影回采样像素的残差（阈值 0.05 px）；同类歧义（`tracking_ambiguous_same_class`）或遮挡/出视场/丢失（`tracking_lost*`）时撤下实时点，只保留二维与原因，重新 `locate(text)` 以 `target_reidentified` 指认。无当帧深度只回 `2d_only/near_field_rgb_only`（候选同标 `2d_only`，history 记 `depth_available=false`）。验证范围见 `pc/rua_esp/verify_gp.py` 的软件回归及本节「车载视觉基准」。停车后使用 RGB-D 规划，纯 RGB 测试只覆盖接口。主流程未抬起，持物和交付未到达，预置对齐对照单列。出处 `pc/rua_esp/grounding.py`、`observation.py`、`verify_gp.py` 的 `park_by_text` 与 `stages.main_flow`。

`DIGITAL_TWIN_NEXT_STEPS.md` 管理 RViz2 观测线。整机研发的当前任务入口见 `GOOSE_ARCHITECTURE.md` 第 7 节。

最终目标：M1 人工控制与三维观测 → M2 无标记导航 → M3 中文巡检 → M4 抓取交付；决策走 RUA（策略模型 + 工具层 + 本体），端点三档可换。出处 `GOOSE_ARCHITECTURE.md` 第 1 节。

## 实物验证边界

- `pc/twin/scene_goose.json` 使用立在桌面的低物体，台面为 z=0。该场景只定义本次仿真的作业面。夹爪能力、可抓区域与机械改动的判断依据见 `GOOSE_ARCHITECTURE.md` 第 8.4 节。场景选取依据见 `.workbuddy/memory/2026-12-13.md`。
- 台架实测数据只能由项目主人填写，未实测项留空，见 `STOP_BEHAVIOR.md` 第 6 节。
