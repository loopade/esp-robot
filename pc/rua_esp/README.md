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

## 模型只读回放（任务 I）

按 `GOOSE_ARCHITECTURE.md` 第 5.2 节做首轮对照。以下是已有接口和判读方法，抓取演示不参与回放。

1. 已有观测会话可用 `observation.py` 的 `ReplayFrameSource` 读取，近场使用 `depth_enabled=False` 和 `look('rgb')`。单张照片可单独核对指认，缺少工具回执时不得记为工具调用成功。
2. 同帧比较 `locate(text=原话)` 与模型自行选择的 `locate(point=...)` 或 `locate(box=...)`。按原图核对选中的实例、歧义和缺失目标，分别记录模型选择与工具返回。`2d_only` 仍可核对指认，不能据此下发动作。
3. 从模型调用记录核对收到新证据后的决定。`scripted_agent.py` 的固定策略不能代替模型。`evaluate_r.py:judge` 对三维定位成功要求真值、观测点和容差，二维指认另按图证逐例复核，开发样本不写入正式留出集 `eval_set.json`。

### 模型查新

按架构第 3.4 节执行。以下 PowerShell 只查 [Hub 目录 API](https://huggingface.co/docs/hub/api)，不下载权重、不上传图片。先列近期视觉模型，再按项目要求查看原版和实际部署仓库。发布方为检索起点，可增补。单页和任务标签会漏掉新模型，须另查官方发布页及未标注条目。

```powershell
nvidia-smi --query-gpu=name,memory.total,memory.free --format=csv
llama-server --version
foreach ($publisher in 'Qwen','openbmb','LiquidAI','google') {
    $models = Invoke-RestMethod "https://huggingface.co/api/models?author=$publisher&sort=createdAt&limit=200"
    $models | Where-Object { $_.pipeline_tag -eq 'image-text-to-text' -or $_.id -match 'MiniCPM-V|Vision|-VL-' } |
        Select-Object -First 10 id,createdAt,pipeline_tag
}
$repo = 'openbmb/MiniCPM-V-4.7-1B-gguf'
$meta = Invoke-RestMethod "https://huggingface.co/api/models/${repo}?blobs=true"
$meta.sha
$meta.siblings | Where-Object { $_.rfilename -match 'mmproj|Q4_K_M' } | Select-Object rfilename,size
```

把 `$repo` 改为本轮查到的具体仓库逐个核对。交接时每个候选写一行「查询日期、官方链接、版本与文件、任务适配理由、限制、已测结果、未证项、下一步」，保存到本批 I2 产物。模型目录的下载量、发布日期和文件大小不能替代 I4 对照。

### I0–I3 单帧检查与交接

依据架构第 7 节并行执行单、`observation.py` 的 `ReplayFrameSource`、`ObservationUnit._resolve_selection` 和 `verify_observation.py` 的 `_far_locate`。从仓库根目录运行 PowerShell。以下路径是本机开发缓存示例，缺失时用第一条命令找其他观测会话，按清单替换目录和帧号。只选来源清楚且图像可打开的开发样本，排除故意破坏标定或摘要的回归副本。

```powershell
Get-ChildItem .workbuddy/tmp,pc/rua_esp/runs -Filter manifest.json -File -Recurse | Select-String 'esp_observation_session_v1' | Select-Object -ExpandProperty Path
$session = '.workbuddy/tmp/observation_fp/verify/recorded_session'
$frame = 'twin-000002'
& "$env:USERPROFILE\.local\bin\uv.exe" run --python 3.12 --with opencv-python python -B -X utf8 -c "import sys, json; sys.path.insert(0,'pc/rua_esp'); import observation as o
s = o.ReplayFrameSource(sys.argv[1], depth_enabled=False)
s.seek(frame_id=sys.argv[2])
u = o.ObservationUnit(s)
view = u.look('rgb')
assert view.get('frame_id') == sys.argv[2], view
print(view['frame_id'], json.dumps(u.locate(text=sys.argv[3]), ensure_ascii=False))" $session $frame '红色方块'
```

预期打印指定帧号和回执。示例问法仅检查接口。若回执为 `calibration_mismatch`，保留拒绝原因，不改标定绕过检查。`2d_only` 仍须对原图验明目标。无会话时可先做静态图指认，不能伪造会话、深度或工具结果。按架构第 5.2 节和第 7 节交接以下数据，优先沿用已有记录。

- **输入**　每例写明用例号、来源会话、按时间排序的帧号与图像路径、图像摘要、原话、回执来源。另存评分表，模型不可见答案、文件名提示和未来事件。旧报告只能用于定位原始材料，先核对请求、回复与原图。
- **同帧调用**　两分支各自读取同一帧。I2 可用 `vlm_judge.py:ask` 发图，保留原始输出。按实际缩放与裁剪还原原图像素后调用 `u.locate(point=[u_px,v_px])` 或 `u.locate(box=[x0,y0,x1,y1])`。格式不明、越界或拒答须原样记录，不代填正确点。用例号、帧号、图像摘要及原话一致才配对。
- **反馈**　I3 每轮先保存模型决定，再用 `seek(frame_id=...)` 和 `look` 读下一帧或提供对应回执。只记录运动意图。若录制的回执对应另一动作，标为不匹配，不能据此推断当前决定的执行结果。

## 一条命令运行固定策略抓取演示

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
| `trajectory.py` | 抓取轨迹几何 + 夹持点→关节角换算；`nearest_tool_point` 最近可达夹持点与偏差 | 纯运动学，无仿真依赖 |
| `ik_solver.py` | 解析 IK（位置 + roll）、`solve_pose_report` 最近可达解与三维偏差、URDF 回代校验 | 模型从 junction 的正式 xacro 读入；无解不截断 |
| `reachability.py` | 可达性/路径干涉/停靠站位规划（Q + P + T 共享核心） | 纯几何，无仿真依赖；碰撞检查由调用方注入，未注入只报 `path_unverified`；预抓点高度固定 0.300 m 与 `trajectory.build` 共用几何 |
| `grounding.py` | 任务 G 中文指物核心：确定性中文属性词表解析、RGB 颜色连通域候选、左右选择、追问载荷、轻量关联与 base_link 点重投影 | 纯图像/几何，无模型依赖；不支持的类别词或缺失颜色返回 `None`（`text_unparsed`）；阈值是场景调色板初始试验值 |
| `policies/grasp.py` | 固定策略：18 个 waypoint 走 `move_joints` | 每点一次工具调用，为出帧 |
| `rua_integrations/esp_robot/` | 框架 integration 注册 + `move_joints`、`look`/`locate` 工具 | 需 `install_integration.py` 装进 site-packages；`observation_tools.py` 的 `look` 返回 `tracking` 摘要、`locate` 返回 `clarification`/`tracking`/`active_observations`，需框架依赖齐全才能联调 |
| `observation.py` | 只读观测核心：`ObservationUnit.look/locate`（点选/框选/中文指物）、轻量跟踪与 history 重投影绑定、孪生帧源、回放帧源、会话录制、实时层过期与失效 | 孪生与回放共用一份；接住文本指物时每帧 `look` 先推进跟踪，显式 `locate(text)` 为一次新指认（新跟踪会话） |
| `verify_observation.py` | 只读观测验收（孪生 + 回放，不依赖 `uni_robot_agent`） | 每次在 `.workbuddy/tmp/observation_fp/` 新建唯一目录，不按端口强杀、不删既有输出 |
| `verify_observation_regression.py` | 返工反例与脚本安全回归（选点归属/深度洞、延迟与过期、外参来源、尺寸与哈希、实时取代、端口占用与占位文件） | 需 numpy/cv2/mujoco；内含原验收复跑 |
| `verify_observation_framework.py` | 框架 direct 工具链路验收：`ObservationTools` → `EnvironmentService` → 孪生 HTTP，覆盖默认服务与 `--no-depth` | 需已安装 `uni-robot-agent` 0.2.x，缺依赖退出码 2，不算通过 |
| `verify_reachability.py` | Q + P + T 软件回归：IK 回代与最近解、路径分层与干涉、观测选站位、收臂停车重测、底盘屏蔽反证 | 仿真真值只用于独立评测，不传给规划器或观测工具 |
| `verify_gp.py` | G + P 软件回归：中文指物候选/歧义追问/左右选定/遮挡与跟踪丢失/近场 2D/逐帧 history 重投影；文本停靠主链路与 8.4 分阶段抓取/持物/交付记录（含预置对齐位对照与能力探测） | 临时派生场景写在系统临时目录（结束删除），不改正式场景；仿真真值仅用于独立评测与阶段记录，报告 `runs/verify_gp_report.json` |
| `install_integration.py` | 把 integration 复制到框架安装目录（幂等，`--check` 只比对） | 框架无 entry-point 扫描，只能放这里 |
| `verify_adapter.py` | 适配层验收：backend 直调 + 框架 `EnvironmentService` 真实链路 | 需孪生在跑（8899） |
| `live_view.py` | 三路实时画面汇聚（8892）：孪生总览 + 上帝视角 0401 + 第一人称鹅头 | 独占真实相机，只能单实例；见上节 |

`runs/` 是运行时产物（episode 目录、日志、策略摘要、验收报告），不入库。

## 车载能力验收

执行 `GOOSE_ARCHITECTURE.md` 第 5.2 节。仓库根目录运行（Python 3.12、numpy、opencv-python-headless、mujoco、scipy，需正式 xacro 和网格）。本机可直接用以下离线命令。

```powershell
& "$env:USERPROFILE\.local\bin\uv.exe" run --offline --isolated --python 3.12 --with numpy --with opencv-python-headless --with mujoco --with scipy python -B -X utf8 pc/rua_esp/verify_fpv.py
```

- 查看 `pc/rua_esp/runs/fpv/<场景名>/report.json`、`start.png` 和五张对照图（左实拍、右孪生）。原图按 `pc/calibration/fpv_reference.json` 每帧 `photo` 字段取本机 `.workbuddy/archive/fpv_reference/<photo>`；2026-12-20 重采为 `cal4_fpv_<tag>.jpg`，旧 `cal3_fpv_*` 与失败样本保留在 `.workbuddy/archive/fpv_failed_20261213/`。摘要和指令见该清单。图像缺失或摘要不符时不得引用旧图。角度回放只用运动学，不接真机。退出 1 表示发现反证，2 表示缺证，0 仅表示两场景通过粗检。
- 2026-12-20 按修正后 xacro（`joint_1_slave` mimic −0.75）与新 IK 重采参考帧后，`verify_fpv.py` 退出码 0：两场景均 `screened`。`j1` 三档在 `(0.22,0,0.14)` 指令 J1 −9/0/+9，仿真质心 x 递增（236<340<443），实拍颚尖 x 192–487 跨 x=320；`ex_00` 低档 `(0.22,0,0.115)`、`ex_01` 高档 `(0.24,0,0.14)`，仿真质心 y 299.5 > 195.1 与实拍（颚尖 y 288/292 对 171/177）一致并跨 y=240；双颚可见、初始红块投影中心可见。原 2026-12-13 失败样本（`motion_or_position_mismatch`，J3 未修复且旧 mimic −1.0）保留在 `.workbuddy/archive/fpv_failed_20261213/`。G0 粗检通过不等于外参合格：近似外参 rms 1.486 px 未达 1.0 px 合格线，仍需由作业容差导出的误差预算与独立留出核验，车载停靠与近场抓取仍未验收。详情见 `FACTS.md`「车载视觉基准」。
- `verify_reachability.py` 与 `verify_gp.py` 默认先检查各自场景。发现反证即停止。粗检符合后运行回归，回归失败退出 1，成功仍退出 2 等待独立能力复验。当前没有自动签发整机通过的入口。
- 显式 `--self-test` 仅复跑软件，成功退出 0。报告标记 `software_only`。按 `stages.main_flow` 与 `main_flow_images` 核对本次主流程，未到达阶段不取旧图。预置对照和失败记录检查不计入主流程成功数。

## 软件回归与演示

```bash
python verify_adapter.py     # 适配层被框架接受：9/9
python verify_reachability.py --self-test  # Q + P + T 软件回归
python verify_gp.py --self-test            # G + P 软件回归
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
5. **框架 direct 链路与深度隔离。** 默认服务（相机 `has_depth=true`）：`look(rgbd)` 返回真实采集时间并发布车身点，`look(rgb)` 因框架 `CaptureRequest` 无按次深度开关在采集前拒绝（不发起相机请求、不产生新快照）；`locate(text)` 经同一链路返回中文指物候选与车身点并登记跟踪。`--no-depth` 服务（`has_depth=false`）：`look(rgbd)` 采集前拒绝且相机未被调用；`look(rgb)` 请求端 `include_depth=false`、快照 `depth_m=None`，`locate`（点选与中文指物）只回二维 `near_field_rgb_only`，`active_observations` 无三维点。新 `look` 绑定证据帧后，旧帧实时项以 `superseded_by_new_look` 退入 `invalidations` 历史（保留原 `point_3d`）；有活动文本跟踪时轻量跟踪先更新并改绑当前帧。

验收命令与通过数（2026-12-19，本机隔离环境）：

```bash
python pc/rua_esp/verify_observation.py             # 21/21（孪生 + 回放；含不支持类别 text_unparsed）
python pc/rua_esp/verify_observation_regression.py  # 16/16（新反例与脚本安全；内含原验收复跑 21/21）
python pc/rua_esp/verify_observation_framework.py   # 8/8（真实框架服务 → 孪生 HTTP，需已安装 uni-robot-agent 0.2.x）
python pc/rua_esp/verify_adapter.py                 # 9/9（需孪生在跑，8899）
python pc/twin/verify_twin.py                       # 15 项；2026-12-20 15/15
python pc/twin/verify_twin_mobility.py              # 10 项；当前 9/10（T0s 1.00 px 边界）
```

模拟相机的组件用例不能替代框架到孪生的联调，后者以 `verify_observation_framework.py` 为准。`verify_observation_framework.py` 在环境未安装 `uni-robot-agent` 时打印 `MISSING_DEPENDENCY` 并退出码 2，不得据此标记通过。

## 可达性、停靠与停车重测（Q + P + T）

依据 `FACTS.md`「移动操作与工具契约」与 `GOOSE_ARCHITECTURE.md` 第 5.2 节第 2 步、第 7 节任务 Q。`reachability.py` 是共享核心，只用当帧车身系观测点、URDF 解析 IK（`ik_solver.py`）与已验证抓取几何（`trajectory.py`），不含仿真真值。

- **判定分层**（`plan_grasp` / `plan_from_observation`）：`insufficient_evidence`（记录非 `located_3d` 或点非 `base_link`，原因沿用观测拒绝原因/`base_frame_withheld_reason`）→ `endpoint_unreachable`（终点夹持点限位内无解，带 `endpoint.nearest_reachable`）→ `path_unreachable`（终点有解但接近 `pre`/`approach_1..7` 或抬升 `lift_1..4` 中间点无解，带 `failed_waypoint`）→ 干涉：无碰撞模型为 `path_unverified`（`no_collision_model`，不冒充 `reachable`），有模型且命中为 `path_interference`（`collision_detected_along_path`，带 `risk_segment` 与采样关节角），通过为 `reachable`。干涉检查由调用方注入，对 `stowed_to_first` 及相邻路点间关节线性插值逐点查询；验收脚本注入孪生接触查询 `TwinCollisionOracle`（仅独立评测）。
- **最近可达解**：`ik_solver.solve_pose_report(xyz, roll, current)` 有解返回 `reached=True` 与关节解；无解在 J1–J3 限位内做 15° 粗网格 + 坐标下降，返回 `reached=False`、`reason='unreachable_within_joint_limits'`、`nearest_xyz`、`deviation_m`、`deviation_xyz_m`，关节始终在限位内、不下发。`trajectory.nearest_tool_point` 对夹持点无解时返回最近可达夹持点与偏差（工具原点可达后改用解析 IK 修正）。`backend.step_pose` 对无解位姿目标返回 `accepted=False`、`execution_outcome='none'`、`reason='pose_unreachable_within_joint_limits'` 与 `nearest_joints_rad`/`nearest_tool_xyz_m`/`nearest_deviation_m`/`nearest_deviation_xyz_m`/`sent=False`，不静默截断。
- **选站位与停车重测**（`propose_stance`）：以 `trajectory.build()` 标称夹持点 XY `(0.240, 0.060)` 为标称工位，Z 保持观测值并由 `plan_grasp` 验证；返回 `forward_m = target.x − 0.240`、`lateral_m = target.y − 0.060`、`yaw_rad=0`。首版只支持直行停靠：横向偏差 >`0.015 m` 返回 `requires_lateral_motion`，标称工位不可达返回 `no_feasible_stance`。行驶用正常 AUT1 指令（`chassis.py`，300 ms 无有效包清零），收臂到 URDF 零位后直行、停车 disarm，再取新帧 `look` + `locate` 重新定位并重规划；新 `look` 使旧观测以 `superseded_by_new_look` 退入 `invalidations`，复核只用最终新帧（有活动文本跟踪时以 `tracked_frame_updated` 退入历史，见下节）。
- **接近路径几何**：预抓点固定高度 `0.300 m`、XY 为观测点加偏移（`pre − 标称夹持点`），与 `trajectory.build` 共用 `NOMINAL_GRASP_XY_M`/`PRE_GRASP_M`；观测点 Z 只作为抓取高度由 IK 验证。低观测点不再把预抓点一起压低，否则接近路径中间点可能跌出可达壳（当前 IK 下预抓点 `[0.195,0.049]` 在 z 0.08–0.20 m 不可达；旧 +0.170 m 偏移在抓取 z=0.040 m 时落到 0.210 m 即无解）。

2026-12-20 软件回归 16/16（Q1–Q4、T1–T7、E1–E5）。因 J1 mimic 改 −0.75 后可达壳变为 x −0.235…0.265、y −0.246…0.243、z 0.016…0.408，Q3 路径不可达用例改用 0.20 m 抓取高度（0.15 m 在新 IK 下变为 `path_unverified`，反例失效）；原失败样本未删。用 `python pc/rua_esp/verify_reachability.py --self-test` 检查 Q1–Q4 运动学、T1–T7 停靠与底盘禁行反例、E1–E5 拒绝条件。见 `runs/verify_reachability_report.json`。停车后用仿真 RGB-D 复核，车载视野、近场 RGB 和台架 10 个实测位姿均另验。

## 中文指物、轻量跟踪与换目标复测（G + P）

依据 `FACTS.md`「移动操作与工具契约」与 `GOOSE_ARCHITECTURE.md` 第 5.2 节第 2 步、第 5.4 节、第 7 节、第 8.1/8.4 节。`grounding.py` 是 G+P 共享核心，`observation.py` 把文本指物接进同一 `look`/`locate` 接口与实时层，停靠与规划沿用 `reachability.py`/`trajectory.py` 同一套工具；仿真真值只用于独立评测与阶段记录，不传给规划器或观测工具。

- **中文属性解析**（`grounding.parse_text`）：确定性词表匹配颜色（红/蓝及变体）、类别（方块/立方体/盒子等方块类）、方位（左/右）；词表外或本模块没有图像分割依据的类别（杯子、袜子等）返回 `None` → `rejected/text_unparsed`，无候选、无追问。
- **候选与追问**（`locate(text)`）：按当帧 RGB 颜色掩码连通域取显著区域（`MIN_REGION_PIXELS=80`），每条候选带 `candidate_id`、`pixel_region`、`sample_uv`、`pixel_count`、`source`（`method=colour_region_connected_component`、`grounding=deterministic_chinese_attributes`、颜色规则与类别）及可选三维点（与点选同一 9×9 ROI 深度口径）。无候选 → `no_grounding_match`；多个同类候选且未指方位 → `ambiguous_candidates`，附 `clarification`（`needed/kind/question` 与左/右候选 `options`），不擅自挑一个、不登记实时点；唯一候选或带左/右方位选定后登记实时层。
- **轻量跟踪**（`look` 返回 `tracking` 摘要，`tracked_observation()` 查看二维/三维视图）：已指认目标在后续 `look` 帧按上一采样像素门限 `24 px` 关联同色候选并更新像素；每帧写入 `tracker.history` 一条，绑定 `frame_id`、该帧 `T_base_from_optical`、`calibration_id/mode`、`depth_available`、采样像素与三维点重投影回采样像素的残差（阈值 `0.05 px`）。同类歧义 → `tracking_ambiguous_same_class`，遮挡/出视场/超门限 → `tracking_lost*`；丢失时撤下实时点（写入 `invalidations`），`tracked_observation()` 只保留二维区域、证据帧与原因；重新 `locate(text)` 恢复并登记新观测（旧观测以 `target_reidentified` 失效）。
- **近场纯 RGB**：`look('rgb')` 不取整帧深度，`locate(text)` 返回 `2d_only/near_field_rgb_only`、候选同样只标 `2d_only`，跟踪 history 保留该帧（`depth_available=false`、无三维点）；再由 `look('rgbd')` 重获三维。
- **观测/停靠交接**：`locate(text)` 成功时以当前观测驱动 `propose_stance`/`plan_from_observation`；行驶停车后用新帧重新定位复核，旧观测按是否存在活动跟踪以 `tracked_frame_updated` 或 `superseded_by_new_look` 退入历史（`target_reidentified` 标记显式重指认替换）。

2026-12-20 软件回归 24/24；G12 出画步数上限按真实光心视场放宽到 80 步（实测第 57 步出画丢失）；P2 的旧 +0.170 m 压低预抓点反例改用 z=0.040 m 低点（新 IK 下 z=0.080 m 时旧预抓点 0.250 m 仍可达，不再构成反例），并增加 `plan_grasp` 接近路径与 `trajectory.build` 逐点一致检查。用 `python pc/rua_esp/verify_gp.py --self-test` 检查 G1–G13 词表、跟踪与拒绝，P1–P4 停靠和 RGB 接口，S1–S7 阶段记录。见 `runs/verify_gp_report.json`。停车后使用 RGB-D 规划，随后 RGB 只测二维返回与旧点撤销。主流程仍执行先前计划，不能据此宣称已用 RGB 复核抓点。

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

- 相机安装位：`scene_goose.json`/`scene_parking.json`/`scene_grounding.json` 挂 `camera_optical_frame`，叠加 `pc/calibration/rgb_optical_extrinsic.json` 的近似外参（status=approximate，rms 未达 1.0 px 合格线，非 G0 独立证据）；`scene.json`/`scene_mobility.json` 仍为 assumed，见各 scene `note`。
- 抬升终点按「相对抓取点的固定位移」算（`trajectory.LIFT_DELTA`），抓取高度变化时
  抬升量不变，但超出可达壳会在 `build()` 直接报错，不会给出一条跑不完的轨迹。
