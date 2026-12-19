# rua_esp — 桌面臂的框架适配与抓取执行链

本目录是「自然语言 → 抓取」这条链路的**执行端**：把本项目 4 自由度桌面臂接成
[uni-robot-agent](https://github.com/Open-RUA/uni-robot-agent) 的标准环境后端，
并提供一个一条命令跑完的演示入口。它只做适配，不实现调度、回执、工具层与
episode 生命周期——那些由框架负责。

```
策略 policies/grasp.py
  └─ Robot().call('move_joints')         框架工具层
      └─ EnvironmentService :18760       本目录 serve.py + backend.py
          └─ ArmLink UDP :8888           本目录 arm_link.py（真机/孪生同一份）
              └─ 固件紧凑 JSON            真机 = ESP32；孪生 = pc/twin/server.py
```

事实出处：技术路线与「复用框架」见 `FACTS.md`「技术路线」；固件协议与停止语义见
`STOP_BEHAVIOR.md`；孪生见 `pc/twin/README.md`。

## 一条命令

```bash
cd pc/rua_esp
python grasp_demo.py                        # 孪生 + 抓取，场景 scene_goose.json
python grasp_demo.py --scene scene_flake4.json
python grasp_demo.py --arm-host 192.168.1.20 --no-twin   # 换真机，不启孪生
```

它依次完成：启孪生 → 启环境服务 → 复位场景 → 跑 episode → 刷新常驻回放。
之所以要做这层编排，是因为框架环境服务**一进程一 episode**、实时 monitor 随
episode 生灭、孪生场景由启动参数固定——三件事都不能在一次进程内切换。

| 端口 | 服务 | 生命周期 |
|---|---|---|
| 8899 | 孪生（`/capture` RGB-D、`/snapshot.jpg`、状态面板） | 常驻 |
| 18760 | 框架环境服务 | 每次运行重启 |
| 8891 | 实时控制台（框架 `--monitor`，逐工具图像时间线） | **仅 episode 期间** |
| 8890 | 常驻回放（`monitor --run-dir`，指向最新 run） | 常驻，每次刷新 |

「左对话 + 右实时视频」的右路画面就是 8891 / 8890 的逐工具图像时间线；聚合度
由策略决定：每个 waypoint 一次工具调用即出一帧，把整串塞进一次调用只出末帧。

## 真机时的右侧实时画面（`live_view.py`）

```bash
python pc/twin/server.py --scene pc/twin/scene_goose.json --view-port 8899 --mirror-from <真机IP>
python pc/rua_esp/live_view.py          # http://127.0.0.1:8892
```

`live_view.py` 把三路**持续出帧**的流汇到一页（端口 8892）：孪生总览（代理 8899
的 `/stream.mjpg`）、上帝视角（0401 OpenNI 彩色）、第一人称（鹅头 UVC 彩色，即挂在
`joint_6` 上的那台 Astra）。抓取执行时边跑边看，不靠逐工具截图、不靠事后回放。
真实相机由本进程独占采集（OpenNI/UVC 设备独占），所以**只能有一个 live_view 实例**；
强杀后句柄会滞留，重启前先杀干净并等 2~3 s。OpenNI 运行库目录用 `OPENNI_DIR` 覆盖。

`--mirror-from` 让孪生只当显示器：跟随真机遥测姿态、不夹仿真限位、不收指令、不发
遥测/hello（否则组播里会有两台设备发 `joint_state`，读遥测的一方会拿到矛盾姿态），
并去掉现场并不存在的仿真物体。

## 文件职责

| 文件 | 职责 | 注意 |
|---|---|---|
| `arm_link.py` | UDP 客户端：100 ms 续发、遥测、等到位 | 真机额外听遥测组播并按来源 IP 过滤（固件只在收到 `joint_goal` 后才记对端，只发 `enable` 收不到单播遥测）；`move_to(settle_s=)` 给开环舵机留静置 |
| `backend.py` | 框架 `EnvironmentBackend` 适配：状态、校验、单步执行、回执、观测、结单 | `task_success` 恒 `None`，理由见下 |
| `camera.py` | 相机源：孪生 HTTP RGB-D 与真机 Astra 同一返回结构 | 相机名必须进 URL，否则静默换相机 |
| `serve.py` | 启动框架环境服务；`--no-depth` 让后续快照不渲染整帧深度 | 一般由 `grasp_demo.py` 编排，不必手起；近场纯 RGB 会话须带 `--no-depth` |
| `grasp_demo.py` | 唯一入口：进程编排 | 不碰执行逻辑 |
| `trajectory.py` | 抓取轨迹几何 + 夹持点→关节角换算 | 纯运动学，无仿真依赖 |
| `ik_solver.py` | 解析 IK（位置 + roll）与 URDF 回代校验 | 模型从 junction 的正式 xacro 读入 |
| `policies/grasp.py` | 固定策略：18 个 waypoint 走 `move_joints` | 每点一次工具调用，为出帧 |
| `rua_integrations/esp_robot/` | 框架 integration 注册 + `move_joints`、`look`/`locate` 工具 | 需 `install_integration.py` 装进 site-packages；`observation_tools.py` 需框架依赖齐全才能联调 |
| `observation.py` | 只读观测核心：`ObservationUnit.look/locate`、孪生帧源、回放帧源、会话录制、实时层过期与失效 | 孪生与回放共用一份；字段与拒绝原因见下节 |
| `verify_observation.py` | 只读观测验收（孪生 + 回放，不依赖 `uni_robot_agent`） | 每次在 `.workbuddy/tmp/observation_fp/` 新建唯一目录，不按端口强杀、不删既有输出 |
| `verify_observation_regression.py` | 返工反例与脚本安全回归（选点归属/深度洞、延迟与过期、外参来源、尺寸与哈希、实时取代、端口占用与占位文件） | 需 numpy/cv2/mujoco；内含原验收复跑 |
| `verify_observation_framework.py` | 框架 direct 工具链路验收：`ObservationTools` → `EnvironmentService` → 孪生 HTTP，覆盖默认服务与 `--no-depth` | 需已安装 `uni-robot-agent` 0.2.x，缺依赖退出码 2，不算通过 |
| `install_integration.py` | 把 integration 复制到框架安装目录（幂等，`--check` 只比对） | 框架无 entry-point 扫描，只能放这里 |
| `verify_adapter.py` | 适配层验收：backend 直调 + 框架 `EnvironmentService` 真实链路 | 需孪生在跑（8899） |
| `live_view.py` | 三路实时画面汇聚（8892）：孪生总览 + 上帝视角 0401 + 第一人称鹅头 | 独占真实相机，只能单实例；见上节 |

`runs/` 是运行时产物（episode 目录、日志、策略摘要、验收报告），不入库。

## 验收

```bash
python verify_adapter.py     # 适配层被框架接受：9/9
python grasp_demo.py         # 端到端抓取：18/18 waypoint，物体 80→322 mm
# 只读观测按下方「只读观测复验」先检查脚本安全性
```

`verify_adapter.py` 每条都带判定性，不是自洽性指标：越界关节必须被**拒收**（静默
截断即 FAIL）；`finish` 的 `task_success` 必须是 `None`（敢报 True/False 即 FAIL）；
native 关节通道必须被接受且计入 `native_steps`。

## 只读观测复验

依据 `FACTS.md` 的远近场感知契约和架构第 5.4、6、7、8.1 节。仅用离线数据、回放和隔离孪生，不启用真机。下列数值为测试输入。复验契约与对应脚本：

1. **脚本进程与目录安全。** `verify_observation.py` 不按端口强杀进程、不删除既有输出；显式 `--port` 被占用时报错退出，缺省自动找空闲端口；只收尾自己启动的孪生进程（启动异常也收尾）。占位服务与预置文件不受影响。
2. **点选归属。** 1 m 背景中 3×3 的 0.65 m 前景，点击中心须定位到前景或明确拒绝（`insufficient_valid_depth`）；中心为深度洞时只回二维（`no_valid_depth_roi`）；两者都不报背景距离。保留清晰平面成功对照。
3. **采集延迟与接收后过期。** 预算自采集时刻起算，`capture_latency_s`（采集→到达）与 `post_receipt_s`（到达→定位）分开记录；同一时基注入采集后 2 s 才到达的帧在到达即拒（`stale_frame`，`age_s` 含采集延迟），不用计数器或接收时间替代采集时间；采集时刻超前超过 0.05 s 拒绝为 `capture_time_in_future`。孪生采集时刻用 `host_monotonic`，回放用 `replay_clock`，墙钟时间戳（`host_wall_clock`）仅在到达瞬间比较一次。
4. **外参、标定与证据校验。** 实机来源（`robot`）配 `simulation_assumed` 外参时扣留车身点（`extrinsics_simulation_assumed_not_allowed_for_source`）；回放核对录制时原始 `origin_kind`，保留正确标记的孪生正例。RGB 尺寸减半沿用原内参（`calibration_image_size_mismatch`）与回放清单 `rgb_sha256` 不同实际解码分别为拒绝发布三维点。
5. **框架 direct 链路与深度隔离。** 默认服务（相机 `has_depth=true`）：`look(rgbd)` 返回真实采集时间并发布车身点，`look(rgb)` 因框架 `CaptureRequest` 无按次深度开关在采集前拒绝（不发起相机请求、不产生新快照）。`--no-depth` 服务（`has_depth=false`）：`look(rgbd)` 采集前拒绝且相机未被调用；`look(rgb)` 请求端 `include_depth=false`、快照 `depth_m=None`，`locate` 只回二维 `near_field_rgb_only`，`active_observations` 无三维点。新 `look` 绑定证据帧后，旧帧实时项以 `superseded_by_new_look` 退入 `invalidations` 历史（保留原 `point_3d`）。

验收命令与通过数（2026-12-19，本机隔离环境）：

```bash
python pc/rua_esp/verify_observation.py             # 20/20（孪生 + 回放）
python pc/rua_esp/verify_observation_regression.py  # 16/16（新反例与脚本安全；内含原验收复跑 20/20）
python pc/rua_esp/verify_observation_framework.py   # 6/6（真实框架服务 → 孪生 HTTP，需已安装 uni-robot-agent 0.2.x）
python pc/rua_esp/verify_adapter.py                 # 9/9（需孪生在跑，8899）
python pc/twin/verify_twin.py                       # 15/15
python pc/twin/verify_twin_mobility.py              # 10/10
```

模拟相机的组件用例不能替代框架到孪生的联调，后者以 `verify_observation_framework.py` 为准。`verify_observation_framework.py` 在环境未安装 `uni-robot-agent` 时打印 `MISSING_DEPENDENCY` 并退出码 2，不得据此标记通过。

## 只读观测（`look` / `locate`）

回放与孪生共用 `observation.py`。以下为 `GOOSE_ARCHITECTURE.md` 第 6、8.1 节要求的目标行为，验收状态见第 7 节。

- `look(mode)`：`rgbd` 取当帧 RGB + 深度并绑定证据帧（`frame_id`、`rgb_sha256`、标定诊断、深度有效比例、外参状态、`source.capture_clock` 与 `time.capture_latency_s`）；`rgb` 不取整帧深度，孪生走 `/capture?depth=0`，返回里 `depth` 为空并给出 `depth_status=near_field_rgb_only`。经框架环境服务时单次 `CaptureRequest` 无深度开关：默认带深度服务下 `look(rgb)` 在采集前拒绝，近场纯 RGB 须以 `--no-depth` 启动服务。
- `locate(point | box | text | target_id)`：点选/框选互斥，`box=[x_min,y_min,x_max,y_max]`、`point=[u,v]=[列,行]`，输出一条观测记录（目标 ID、选择方式、证据帧、像素区域、标定版本、可选深度及有效比例、可选三维点及参考系、来源、时间、误差范围、拒绝原因）。
- 有当帧深度且标定匹配时，在 ROI 内按深度连续性聚类并统计离散度，取可见表面代表像素反投：`P=((u-cx)Z/fx,(v-cy)Z/fy,Z)`；外参可用再乘以 `T_base_from_optical` 发布 `base_link` 点。点选取包含点击像素深度的连续簇（点击像素自身须有效，深度洞即拒绝；不要求该簇是 ROI 最大簇），框选要求有效占比足够且多显著簇按歧义拒绝。
- 只回二维及原因的情形：近场无当帧深度（`near_field_rgb_only`）、标定 ID/内参/画面尺寸不匹配（`calibration_mismatch`，含 `calibration_id_mismatch`、`calibration_intrinsics_mismatch`、`calibration_image_size_mismatch`）、深度洞（`no_valid_depth_roi`）、有效像素不足（`insufficient_valid_depth`）、多簇无法分离（`depth_clusters_ambiguous`）、深度离散过大（`depth_too_spread`）；过期帧（预算 300 ms，自采集时刻起算）为 `rejected/stale_frame`，采集时刻缺失、时基不符或超前分别为 `capture_time_missing`、`capture_clock_incompatible`、`capture_time_in_future`。绝不填零点。
- 实机外参未经核验时扣留车身点，只保留有效光学系点并写 `base_frame_withheld_reason`（`extrinsics_missing`/`extrinsics_invalid`/`extrinsics_unverified`）。`simulation_assumed` 仅对来源为孪生的帧可用，实机来源沿用即扣留（`extrinsics_simulation_assumed_not_allowed_for_source`）。
- 实时层：`located_3d`/`2d_only` 登记，过期（按采集时刻起算）或显式失效写入 `invalidations` 并退出实时层；新的 `look` 证据帧绑定后，旧帧实时项以 `superseded_by_new_look` 退入历史（保留原三维点），不再作为当前有效点；标定代次变化时清除旧叠加层。
- 回放：`ReplayFrameSource` 只读会话目录（`record_replay_session` 产出 `manifest.json` + PNG + float32 npy），关深度时拒绝读取深度文件；清单 `rgb_sha256` 与实际解码 RGB 不符即拒绝该帧；采集时刻用回放时钟（`clock_kind=replay_clock`），来源保留录制时的 `origin_kind`。

`observation_tools.py` 把同一核心接成框架工具，经 `bind_tools`/`Episode.invoke` 暴露 `direct` 调用；按相机声明 `CameraDescription.has_depth` 在采集前拒绝不支持的 `look` 组合，并核对快照实际深度与请求一致。框架依赖（`uni-robot-agent` 0.2.x）由安装环境提供，验收脚本 `verify_observation_framework.py` 走真实 `EnvironmentService` 到孪生 HTTP，不依赖任何工作区临时副本。

## 能力边界（不是缺陷，是契约）

- **本臂不能独立指定朝向。** J1–J3 定位置，J4 只绕臂轴滚转，位置一确定朝向就
  只剩一个自由度。所以位姿接口 `move(x,y,z,roll)` 总带着残余夹角，回执里写
  `orientation_residual_deg`，由框架的 `orientation_tolerance_rad` 判定是否接受。
  出处：`FACTS.md`「物理与机械契约」。
- **夹爪没有开度反馈。** PCA9685 只发脉冲，`gripper` 报 `fixed`，框架自带的
  `grasp` 工具（开度语义）在本臂上不成立，抓取必须走关节角序列。
- **不结单。** `finish()` 的 `task_success` 恒为 `None`：环境侧没有物体位姿真值、
  没有力/力矩传感，「关节到位」不等于「东西抓起来了」。声称成功就是编造，是否
  成功由人看 monitor 画面判定。
- **抓取靠纯摩擦。** 孪生里没有舵机堵转电流；`NO_WELD` 下靠接触摩擦保持，
  抬升量随物体形状与摩擦系数变化。

## 换真机

同一套代码，两处换源：

1. `--arm-host <真机 IP>`：`ArmLink` 改发往真机 8888，协议不变（紧凑 JSON、
   `enable` + `100 ms` 续发 `joint_goal`、未使能拒收）。
2. 相机：真机走 `tools/astra`，返回结构（rgb / depth_m / intrinsic_K /
   T_world_from_optical）与孪生 `/capture` 一致。

孪生独有的部分只有 `--no-twin` 跳过的那一步和 `/reset`；真机没有「复位到干净场景」，
起始位姿由人和固件决定。

## 已知未收口

- 相机安装位在场景里是 assumed（非手眼标定），见 `pc/twin/scene_goose.json` 的 `note`。
- 抬升终点按「相对抓取点的固定位移」算（`trajectory.LIFT_DELTA`），抓取高度变化时
  抬升量不变，但超出可达壳会在 `build()` 直接报错，不会给出一条跑不完的轨迹。
