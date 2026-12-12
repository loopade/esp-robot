# pc/twin 启动与验收

场景和模型入口都在 `pc/twin/`，几何来自 `FACTS.md` 指定的 Fusion 导出 xacro，内参来自 `pc/calibration/astra_pro_plus_060F.json`。

## 场景

- `scene.json`：抓取验收场景（桌面、支撑台、红/蓝块和杯子、外部工位相机 `fixture`），供 `verify_twin.py` 使用。Astra 用 `base_link` 上方 0.45 m、朝物体俯视的**假设安装位**（`camera.mounts.cad.source` 有出处）：导出器修复后 CAD 真值相机在 base 上方 10.9 cm、镜头朝下，比支撑台上的物体还低，看不到它们，故仍保留 assumed 俯视位。不是手眼标定。
- `scene_mobility.json`：任务 T 的整机移动场景。从 `scene.json` 派生，台面移出底盘行程、去掉外部俯视相机，靶标 `landmark_red` 是**世界静止仿真物**。此场景的 Astra 显式固定在原先经 T4 验证的 assumed 车载位姿（挂 `base_link` 世界坐标），不再跟随 CAD 相机 link——导出器修复把该 link 从 base 下方移到上方，跟随会使靶标出视场。不声称是真实手眼外参。

**相机相对底盘固定**：Astra 挂在自己的 link 上，世界朝向只随底盘 yaw 变，不随任何臂关节（含 joint_6）转动。joint_6 是臂末端云台，不是相机云台。

## 验收

```bash
python pc/twin/verify_twin.py             # 原 13 项
python pc/twin/verify_twin_mobility.py    # 任务 T 的 9 项
```

报告写到 `pc/twin/.build/`（gitignored）。验收脚本自己绑定临时 UDP 端口，不需要先启动服务。

## 启动孪生服务

```bash
python pc/twin/server.py --scene pc/twin/scene_mobility.json --view-port 8899
```

- 臂指令：UDP `127.0.0.1:8888`，紧凑 JSON，见 `wire.py`；需要 `enable` 后发 `joint_goal`，约 100 ms 续发。
- 底盘指令：UDP `127.0.0.1:4210` 或组播 `239.255.42.99:4210`，11 字节 `AUT1` 包；序号递增、左右 ±1000、armed 位。300 ms 无有效包即停车，语义与 `chassis/src/main.rs` 一致。
- `--disable-chassis` 保留收包但屏蔽执行，用于任务 T 的反证。
- 观测：`http://127.0.0.1:8899/state`（含 `chassis`、`base_pose`、臂遥测）、`/capture?camera=astra`（RGB-D npz）、`/stream.mjpg`（总览）。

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
