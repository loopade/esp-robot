# pc/twin 启动与验收

场景和模型入口都在 `pc/twin/`，几何来自 `FACTS.md` 指定的 Fusion 导出 xacro，内参来自 `pc/calibration/astra_pro_plus_060F.json`。

## 场景

- `scene.json`：抓取验收场景（桌面、支撑台、红/蓝块和杯子、外部工位相机 `fixture`），供 `verify_twin.py` 使用。Astra 用 `base_link` 上方 0.45 m、朝物体俯视的**假设安装位**（`camera.mounts.cad.source` 有出处）：导出器修复后 CAD 真值相机在 base 上方 10.9 cm、镜头朝下，比支撑台上的物体还低，看不到它们，故仍保留 assumed 俯视位。不是手眼标定。
- `scene_mobility.json`：任务 T 的整机移动场景。从 `scene.json` 派生，台面移出底盘行程、去掉外部俯视相机，靶标 `landmark_red` 是**世界静止仿真物**。此场景的 Astra 显式固定在原先经 T4 验证的 assumed 车载位姿（挂 `base_link` 世界坐标），不再跟随 CAD 相机 link——导出器修复把该 link 从 base 下方移到上方，跟随会使靶标出视场。不声称是真实手眼外参。带 `track_support` 支撑面（顶面 z=0，与 CAD base_link 底面齐平）：台面移走后底盘曾悬空 0.62 m，静止时相机持续下沉；控制器 `twin.py:_write_chassis` 只写平面 (x,y,yaw)、垂直交给重力与接触，配合支撑面消除漂移。
- `scene_goose.json`：自然语言抓取演示场景。Astra 光心严格取 CAD 真值 `[-0.0001, 0.0564, 0.1093]` m（Astra link 原点，见 `FACTS.md` 第 13 行与 xacro 正解），相对底盘固定；朝向按「相机在鹅头能俯视桌面」设为朝前下方，**手眼外参未标定**，`note` 字段有出处。物体是立在桌面的 40×14×160 mm 块，底面落 z=0，抓上部 z=0.13。由 `pc/rua_esp/grasp_demo.py` 使用。
- `scene_parking.json`：任务 Q + P + T 的可达性与停靠重测场景。从 `scene_goose.json` 派生，保留同一桌面与 assumed 俯视相机安装位（非手眼标定），目标块移到世界 `[0.50, 0.06, 0.08]` 并着红色供确定性点选：初始视角可见但 x=0.50 m 超出臂展 0.269 m，底盘直行靠近后进入标称抓取工位附近。由 `pc/rua_esp/verify_reachability.py` 使用；物体位置是仿真安排，不是实物标定。
- `scene_grounding.json`：任务 G + P 换目标复测场景。从 `scene_parking.json` 派生，保留同一桌面与 assumed 相机安装位，红色目标块从 x=0.50 m 改到世界 `[0.46, 0.06, 0.08]`（改变目标位置，尺寸/质量/摩擦不变）。由 `pc/rua_esp/verify_gp.py` 使用；同类诱饵红块、静态遮挡板和预置对齐位对照场景均由脚本临时派生，不改本文件。物体位置是仿真安排，不是实物标定。

**相机挂在 `joint_6` 上**：xacro 关节链是 `base_link → arm_base_link_1 → astra云台_1_云台底座_1 → joint_6 → astra云台_1_astra支架_1 → astra云台_1_astra_v1_1_Astra_1`（`joint_6` 的子连杆就是相机支架）。所以真机相机随 J6 俯仰（URDF 限位 −28°…0°），不随 J1–J5。云台底座固定在 `arm_base_link_1` 上，臂绕 J1 转的是 `J1中心轴_1` 那条支链，相机不在其中。

**场景里的相机为何都挂 `base_link`**：`mjcf.py` 把相机写在 `camera.mounts.<active>.link` 指定的连杆上，三个场景都填 `base_link`，等价于**把 J6 锁在 0°** 时的相机位姿。这是为了让靶标/物体留在视场内而做的建模取舍，不是真实外参；真机若动了 J6，仿真相机不会跟着俯仰。

## 验收

```bash
python pc/twin/verify_twin.py             # 15 项（含 2 条 DIAG 硬件诊断）
python pc/twin/verify_twin_mobility.py    # 任务 T 的 10 项（含 T0s 静止对照）
```

报告写到 `pc/twin/.build/`（gitignored）。验收脚本自己绑定临时 UDP 端口，不需要先启动服务。

`F` 组判的是**到位后**的稳态跟踪误差（渲染位姿能否代表指令位姿）：F1 各关节 ≤1°（夹爪 5°）、
F2 稳态在 6 s 内建立。瞬态最大滞后记为 DIAG、不计入合格——实测 joint_1 可达 49°，
根因是 joint_1 与 joint_1_slave 各挂一个位置伺服而二者之间没有 gear/equality 约束，
齿轮网格接触互相顶；这是已知建模债，不是验收口径问题。

## 启动孪生服务

```bash
python pc/twin/server.py --scene pc/twin/scene_mobility.json --view-port 8899
```

- 臂指令：UDP `127.0.0.1:8888`，紧凑 JSON，见 `wire.py`；需要 `enable` 后发 `joint_goal`，约 100 ms 续发。
- 底盘指令：UDP `127.0.0.1:4210` 或组播 `239.255.42.99:4210`，11 字节 `AUT1` 包；序号递增、左右 ±1000、armed 位。300 ms 无有效包即停车，语义与 `chassis/src/main.rs` 一致。
- `--disable-chassis` 保留收包但屏蔽执行，用于任务 T 的反证。
- 观测：`http://127.0.0.1:8899/`（实时画面 + 状态面板，可切换总览 / Astra 视角）、`/state`（含 `chassis`、`base_pose`、臂遥测、物体位姿）、`/capture?camera=astra`（RGB-D npz）、`/stream.mjpg`（总览 MJPEG）、`/stream_astra.mjpg`（Astra 机器人视角 MJPEG）。`/capture?camera=astra&depth=0` 不渲染整帧深度，npz 不含 `depth_m`，供近场纯 RGB 契约验收；两种模式都带 `T_base_from_optical`（同一锁内取车身与光心位姿）、`captured_at`、`capture_clock=host_monotonic` 与 `depth_rendered`。`captured_at` 取渲染瞬间的孪生本机单调钟，与 PC 侧观测过期判定同一时基，不是墙钟或帧计数器。
- 复位：`GET http://127.0.0.1:8899/reset` 把物理场景恢复到初始状态，用于演示每轮从同一起点开始。复位在孪生主循环线程内执行，符合 MuJoCo 渲染/物理的线程约束。

发送直行示例：

```python
import socket
import time
from pc.twin.chassis import encode_packet
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
for seq in range(60):
    sock.sendto(encode_packet(seq, 300, 300), ('127.0.0.1', 4210))
    time.sleep(0.02)
```

## 适用范围

`V_MAX=0.078 m/s` 与 `TRACK=0.130 m` 是项目主人 2026-12-06 的实测值；仿真用它们把正常底盘指令换算成差速车速，不含履带打滑。靶标、支架和两个场景的相机安装位都是仿真假设；Fusion 导出器已于 `af4a8c4` 修复嵌套件相机位姿（`transform2` 归一），正式路径 xacro 中 Astra link 在 base 上方 10.9 cm、与支架贴合 3.47 cm，但车载相机的真实外参仍未经手眼标定，不得用仿真画面冒充机器人视角结论。

**限位口径**：`plant.py` 默认限位按 URDF 机械真值收紧（J2 ≥ −45°、J5 ≤ +15°、J6 锁 0°），不照搬固件默认值。固件 `arm/src/arm.rs` 的 `ARM_CONFIG` 是 J2 −90°、J5 +90°、J6 0…+28°，比 URDF 宽松，且 J6 符号与 URDF 的 −28…0° 相反；J6 方向待实物确认，故仿真暂锁 0°。真机固件本次未改。

这里只证明仿真中的移动、随动和车载观测链路，实机结论必须按架构文档第 5.2 节第 4 步另做对照。
