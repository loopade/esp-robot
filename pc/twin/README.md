# pc/twin 启动与验收

场景和模型入口都在 `pc/twin/`，几何来自 `FACTS.md` 指定的 Fusion 导出 xacro，内参来自 `pc/calibration/astra_pro_plus_060F.json`。

## 场景

- `scene.json`：原孪生验收场景（含桌面、支撑台、可抓物体和外部工位相机），供 `verify_twin.py` 使用。
- `scene_mobility.json`：任务 T 的整机移动场景。从 `scene.json` 派生，台面移出底盘行程、去掉外部俯视相机，靶标 `landmark_red` 是**世界静止仿真物**。Astra 传感器从自身网格内部移到壳体前端，位置由网格包围盒推出，不是手眼标定。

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

`V_MAX=0.078 m/s` 与 `TRACK=0.130 m` 是项目主人 2026-12-06 的实测值；仿真用它们把正常底盘指令换算成差速车速，不含履带打滑。靶标和它的支架是仿真假设；车载相机的外参未经手眼标定。这里只证明仿真中的移动、随动和车载观测链路，实机结论必须按架构文档第 5.2 节第 4 步另做对照。
