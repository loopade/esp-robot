# 控制基线快照（任务 A）

本文冻结“当前已跑通的网页人工控制”的**源码行为基线**，供后续改动对照。它不是实车验收报告：本次整理没有连接设备，也没有抓到真实报文。凡标 `[源码]` 的内容来自代码，可直接复核；凡标 `[待采集]` 的内容必须由项目主人在台架或实车上补录，不得凭推测填写。

> **2026-12-06 增量（基线之后）**：新增第 6 轴 `joint_6` = 摄像头云台俯仰，接 PCA9685 CH5，方向与脉宽映射同 CH0–CH4（+1 / 偏移 90° / 500–2500 µs）。关节数 5→6，所有 HTTP/UDP 目标、限位、上电姿态、遥测数组都变成 6 元素；网页第 6 轴默认限位 0~28°，保存后由 ESP32 在 `min_angle_deg[5]` / `max_angle_deg[5]` 回读确认。NVS 里旧的 5 元素 blob 会被读出并用配置默认值补齐第 6 轴，不会丢失原限位。下面表格保留 2026-11-27 快照原貌，不按增量改写。

## 1. 基线标识

| 项 | 值 |
|---|---|
| 源码基线 | `f583afe61392354e6e311dcb44c2974c08059a64`（`main`，2026-11-27） |
| 工作区状态 | 快照时 `git status` 干净 |
| 已跑通能力 | 项目主人确认：Web 人工控制底盘和机械臂各舵机 |
| 未确认能力 | ROS 发令、手机接管、相机融合、自动任务；均不在本快照范围内 |
| 实际烧录固件 | 本快照以源码为准；仓库内未找到编译产物。车上固件版本如需单独核对，另行记录，不阻塞本基线 |
| Wi-Fi 配置 | 本机 `chassis/.cargo/config.toml` 未在仓库中，仓库仅有 `config.example.toml`；SSID/密码不入库 |

## 2. 启动入口

| 位置 | 命令 / 入口 | 说明 |
|---|---|---|
| PC 控制台 | `cd pc\control_center` 后 `cargo run --release -- web` | 绑定 `127.0.0.1:8080`，启动时同时拉起控制、遥测、发现三个线程 |
| PC 监视 | `cargo run --release -- monitor` | 打印收到的遥测原始 JSON，用于抓样本 |
| PC 底盘 CLI | `cargo run --release -- drive LEFT RIGHT SECONDS` | 直接发底盘 multicast 包，结束后发 10 个停车包 |
| PC 机械臂 CLI | `cargo run --release -- arm HOST J1 J2 J3 J4 J5` | 参数为角度，发送前转成弧度 |
| ESP32 固件 | `chassis/src/main.rs` 的 `main()` | 启动 Wi-Fi、机械臂 worker 与 `drive_task`；默认 feature 为 `chassis,arm` |
| 固件构建 | `cd chassis` 后 `cargo +esp build --release --target xtensa-esp32-espidf` | 可分别用 `--no-default-features --features chassis` 或 `--features arm` |

`[待采集]` 记录实际烧录时间、烧录命令、芯片标识/局域网 IP、以及当时对应的源码提交。

## 3. 网络与端口

| 用途 | 地址 | 方向 | 来源 |
|---|---|---|---|
| 底盘控制 | `239.255.42.99:4210` | PC → ESP32 | `[源码]` |
| 底盘遥测 | `239.255.42.99:4211` | ESP32 → PC | `[源码]` |
| 机械臂遥测 | `239.255.42.99:4211` | ESP32 → PC | `[源码]` |
| 发现 hello | `239.255.42.99:4209`，机械臂另发一份到 `:4211` | ESP32 → PC | `[源码]` |
| 机械臂目标 | `<ESP32 IP>:8888` 单播 | PC → ESP32 | `[源码]` |
| Web 控制台 | `127.0.0.1:8080` | 浏览器 ↔ PC 控制程序 | `[源码]` |

注意：底盘与机械臂共用 `:4211`，代码里两个非 hello 包可能交替覆盖同一个 payload。这是后续任务 D 要修的现状，不是本快照要改的内容。

### 当前有效端口分配（唯一权威）

上表保留 2026-11-27 快照原貌；下表是当前所有工具的端口分配，新增服务前须先查本表，禁止与已有监听端口复用。出处写源码常量名，便于复核。

设备侧（固件与手机 App 已固化，不随 PC 配置改动）

| 端口 | 地址/协议 | 用途 | 出处 |
|---|---|---|---|
| 8888 | UDP `<ESP32 IP>:8888` | 机械臂关节目标（PC→ESP32） | `shared_protocol/src/lib.rs::ARM_UDP_PORT`、`arm/src/control.rs::UDP_BIND_ADDR` |
| 4220 | UDP `<ESP32 IP>:4220` | OTA 命令（PC→ESP32） | `chassis/src/ota.rs::COMMAND_PORT` |
| 4209 | UDP `239.255.42.99` | 设备发现 hello（ESP32→PC） | `shared_protocol/src/lib.rs::DISCOVERY_PORT` |
| 4210 | UDP `239.255.42.99` | 底盘 AUT1 控制（PC→ESP32） | `shared_protocol/src/lib.rs::CHASSIS_CONTROL_PORT` |
| 4211 | UDP `239.255.42.99` | 底盘/机械臂遥测与臂 hello（ESP32→PC） | `shared_protocol/src/lib.rs::CHASSIS_TELEMETRY_PORT`、`arm/src/control.rs::TELEMETRY_MULTICAST` |
| 4212 | UDP `239.255.42.99` | 任务 B 采集发现 probe/offer（手机↔PC） | `pc/b_capture/receiver.py::DISCOVERY_PORT`、`android_capture/app/src/main/java/com/esprobot/capture/Discovery.java::PORT` |

PC 常驻与会话服务（TCP，除注明外仅绑定 `127.0.0.1`）

| 端口 | 绑定 | 用途 | 出处 |
|---|---|---|---|
| 8080 | `127.0.0.1` | 控制中心 Web 与 `/api/capture/*` 代理 | `pc/control_center/src/main.rs::WEB_BIND` |
| 8081 | `0.0.0.0` | OTA 固件下载，唯一对局域网开放 | `pc/control_center/src/main.rs::FIRMWARE_BIND` |
| 8082 | `127.0.0.1` | 本地 VLM（llama-server OpenAI 兼容端点） | `pc/rua_esp/vlm_judge.py::DEFAULT_ENDPOINT`（可用 `VLM_JUDGE_ENDPOINT` 覆盖） |
| 8890 | `127.0.0.1` | 常驻回放 monitor | `pc/rua_esp/grasp_demo.py::REPLAY_PORT` |
| 8891 | `127.0.0.1` | episode 实时 monitor | `pc/rua_esp/grasp_demo.py::LIVE_PORT` |
| 8892 | `127.0.0.1` | `live_view.py` 三路实时画面 | `pc/rua_esp/live_view.py::PORT` |
| 8897 | `127.0.0.1` | 任务 B 采集预览/控制 HTTP | `pc/b_capture/receiver.py::PREVIEW_PORT`、`pc/control_center/src/main.rs::CAPTURE_BASE` |
| 8898 | `0.0.0.0` | 任务 B 采集 TCP 帧流（手机→PC） | `pc/b_capture/receiver.py::main --port`、`android_capture/.../CaptureActivity.java::DEFAULT_PORT` |
| 8899 | `127.0.0.1` | 孪生 HTTP（`/capture`、`/state`、`/stream.mjpg`） | `pc/twin/server.py::--view-port` |

按需工具与测试临时端口

| 端口 | 用途 | 出处 |
|---|---|---|
| 8889/UDP | ROS 2 机械臂桥本地收包绑定 | `pc/arm_stack/ros2_ws/src/arm_control/arm_control/servo_driver_node.py` 的 `esp32_udp_bind_port` |
| 8765/TCP | `arm/` 独立 HTTP bridge（`127.0.0.1`） | `arm/README.md` |
| 18760/TCP | uni-robot-agent 环境服务（每 episode 重启） | `pc/rua_esp/serve.py::--port` |
| 27182/TCP | Fusion MCP（`127.0.0.1`） | `TWIN_ASSETS.md` |
| 8900–8919/TCP | `verify_observation.py` 临时孪生端口扫描 | `pc/rua_esp/verify_observation.py::PORT_SCAN_RANGE` |
| 19000+/21000+/22000+/24000+ | `verify_receiver.py` 按 PID 选测试端口 | `pc/b_capture/verify_receiver.py` |
| 临时 UDP（bind 0） | `verify_twin*.py` 自测收发 | `pc/twin/verify_twin_mobility.py::udp_socket` |

## 4. 底盘控制包（11 字节）

`[源码]` 布局来自 `pc/control_center/src/main.rs::packet` 与 `chassis/src/main.rs::parse_packet`：

| 偏移 | 长度 | 字段 | 类型 | 说明 |
|---|---:|---|---|---|
| 0 | 4 | 魔数 | ASCII | 固定 `AUT1` |
| 4 | 2 | sequence | u16 小端 | 每次发送递增，回绕；新包判定为差值落在 `1..0x7fff` |
| 6 | 2 | left | i16 小端 | 裁剪到 `-1000..1000` |
| 8 | 2 | right | i16 小端 | 裁剪到 `-1000..1000` |
| 10 | 1 | armed | u8 | 最低位为 1 表示使能 |

`[源码]` 网页把按钮映射成左右轮功率：前进 `[1,1]`、后退 `[-1,-1]`、左转 `[-1,1]`、右转 `[1,-1]`，再乘滑杆值 50–850。这是**差动功率指令，不是 m/s**，不能直接换算车速。

`[源码]` Xbox 手柄走同一条差动通道（`pc/arm_stack/xbox_control.ps1::Send-ChassisDrive`）：`throttle = sThumbLY`、`turn = sThumbLX`，`left = throttle + turn`、`right = throttle - turn`，峰值超 1.0 时按峰值归一。XInput 的左摇杆 Y **上推为正**，而协议里正号就是前进，所以油门轴不能取反。2026-11-29 与底盘极性修正同批改：此前固件把两条履带都当倒车（正相即倒车），脚本又对油门取了一个负号，两次取反互相抵消，手柄方向反而是对的；固件改正后这个负号必须同时去掉，否则手柄会单独反向。反过来也要注意：只改一端就会让网页和手柄指向相反的方向。

`[源码]` 时间行为：网页按住按钮约每 100 ms 续令一次；PC 每 20 ms 发一次底盘包；PC 侧 350 ms 无更新解除使能；ESP32 侧 300 ms 无有效包目标清零并拉低 EN；上电后保持 EN 低电平、占空比为 0，直到收到第一个有效底盘包（5 s 上电自测已于 2026-11-29 删除）。`[待采集]` 实测切断输出时间与车体停稳时间。

`[源码]` GPIO 与极性来自 `chassis/src/main.rs::drive_task`（2026-11-29 按实车接线改过一次，改后对上层语义不变）：

| 信号 | GPIO | 备注 |
|---|---:|---|
| 左前进 | 32 | LEDC channel2；实车左履带 |
| 左后退 | 33 | LEDC channel3 |
| 右前进 | 25 | LEDC channel0；实车右履带 |
| 右后退 | 26 | LEDC channel1 |
| 左 EN | 14 | 低电平关闭；实车左板 |
| 右 EN | 27 | 低电平关闭；实车右板 |
| 左右极性 | `-1 / -1` | 2026-11-29 网页实测：两块驱动器正相都对应倒车，且左右履带与最初端口表相反，故交叉 + 取反；`实际前进方向` 由该实测确认 |
| PWM | 20 kHz、10 bit | 最大占空比限制 85%，每周期斜率 45 |

## 5. 机械臂通道与映射

`[源码]` 来自 `chassis/src/arm.rs` 与 `chassis/src/arm_firmware.rs`（2026-11-29 起这两份已合并为 `arm/src/arm.rs` 与 `arm/src/control.rs`，被两个固件共用）：

| 关节 | PCA9685 通道 | 方向符号 | 角度偏移 | 关节限位 | 舵机范围 | 脉宽 |
|---|---:|---:|---:|---|---|---|
| joint_1 | CH0 | +1 | +90° | -90°..90° | 0°..180° | 500..2500 µs |
| joint_2 | CH1 | +1 | +90° | -90°..90° | 0°..180° | 500..2500 µs |
| joint_3 | CH2 | +1 | +90° | -90°..90° | 0°..180° | 500..2500 µs |
| joint_4 | CH3 | +1 | +90° | -90°..90° | 0°..180° | 500..2500 µs |
| joint_5 | CH4 | +1 | +90° | -90°..90° | 0°..180° | 500..2500 µs |
| 固定输出 | CH12 | — | — | 固定 90° | 0°..180° | 500..2500 µs |

方向符号统一为 `+1`（2026-11-29 项目主人通电实测）：五个关节的 URDF/Fusion 正方向都对应舵机角度增大。初版给 `joint_1`、`joint_2` 写 `-1` 只是初始化项目时的推测、从未实测，实车表现为这两个关节与 Fusion 相反、其余三个一致。翻转只改运动方向，`0°` 仍映射到偏移 `90°`，使能时保持的上电姿态不受影响。

PCA9685 地址 `0x40`，I²C 为 GPIO21/SDA、GPIO22/SCL、100 kHz。`joint_goal.position` 在 JSON/HTTP 里是**弧度**，固件按数组顺序转度，不按 `name` 重排，也不采用来包 `seq`。`speed_scale` 范围 0.1–3.0。`current_deg` 是轨迹估计值，不是轴角传感器读数。

NVS 命名空间 `arm_pose` 保存 `startup`（5 个 f32 度）和 `joint_limits`（5 组 min/max f32 度）。`startup` 既可由 `set_startup_pose` 显式写入，也会在机械臂静止 60 s 后由固件自动写入（见 `STOP_BEHAVIOR.md` 第 3 节）。`[待采集]` 实体零位照片、各轴正方向、线序照片、断电后机械位置。

## 6. HTTP 与遥测样例（来自源码）

用户已确认“代码都在这里，不存在抓包的事”，因此以下样例直接由源码推导，作为基线的正式字段与单位说明。第 7 节只保留为日后核对实物差异时的可选复核步骤，不是当前交付的前置条件。

底盘前进按钮按住时的一次请求 `[源码]`：

```http
POST /api/control HTTP/1.1
Content-Type: application/json

{"left":300,"right":300,"armed":true}
```

响应：

```json
{"ok":true}
```

急停请求与响应：

```http
POST /api/stop HTTP/1.1
Content-Type: application/json

{}
```

```json
{"ok":true}
```

`GET /api/state` 的字段结构 `[源码]`；未收到遥测时 `telemetry`/`peer`/`telemetry_age_ms` 为 `null`：

```json
{
  "command": {"left": 0, "right": 0, "armed": false},
  "telemetry": null,
  "peer": null,
  "telemetry_age_ms": null,
  "online": false,
  "devices": []
}
```

底盘遥测 JSON `[源码]`：

```json
{"v":1,"seq":0,"source":"stop","auto":true,"target_left":0,"target_right":0,"pwm_left":0,"pwm_right":0}
```

`source` 可能为 `boot-test`、`computer`、`stop`。

机械臂目标请求 `[源码]`（`position` 为弧度，`host` 是占位符，实际 IP 待采集）：

```http
POST /api/arm HTTP/1.1
Content-Type: application/json

{"host":"<ESP32-IP>","position":[0,0,0,0,0],"speed_scale":1.0}
```

机械臂遥测 JSON `[源码]`：

```json
{
  "type": "joint_state",
  "seq": 0,
  "current_deg": [0,0,0,0,0],
  "target_deg": [0,0,0,0,0],
  "speed_scale": 1.0,
  "startup_calibrated": false,
  "startup_deg": [0,0,0,0,0],
  "min_angle_deg": [-90,-90,-90,-90,-90],
  "max_angle_deg": [90,90,90,90,90]
}
```

发现包 `[源码]`：

```json
{"type":"hello","device":"arm","name":"arm-esp32","control_port":8888}
```

## 7. 可选现场复核清单（当前不作为基线前置）

用户已明确不做抓包，本节仅保留为日后怀疑实物与源码不一致时的复核路径。需要执行时，底盘架空、机械臂支撑，不让人或物进入运动范围。

1. 启动 Web：`cd pc\control_center` 后 `cargo run --release -- web`。
2. 保存一次真实请求/响应：

   ```powershell
   curl.exe -sS -X POST http://127.0.0.1:8080/api/control -H "Content-Type: application/json" -d '{"left":300,"right":300,"armed":true}' | Out-File -Encoding utf8 baseline_control_response.json
   curl.exe -sS http://127.0.0.1:8080/api/state | Out-File -Encoding utf8 baseline_state_sample.json
   ```

3. 保存 10 秒真实遥测：

   ```powershell
   cargo run --release -- monitor > baseline_telemetry_sample.txt
   ```

   按 Ctrl+C 结束，确认文件中有底盘 `v:1` 包和机械臂 `joint_state` 包。

4. 拍照并记录：接线全景、PCA9685 CH0–CH4/CH12 线序、电机驱动接线、急停/断能方式、ESP32 IP、芯片标识、烧录时的源码提交。
5. 在架空条件测一次：松开按钮后输出归零时间、车体完全停稳时间、拔 Wi-Fi 后停车行为；记录实测值，不写“通过”除非当场看到。
6. 将以上文件与记录归入本仓库或本仓库约定的附件位置；若涉及 IP/MAC 等内部信息，确认是否适合入库。

## 7b. 离线解码验证（2026-11-29，源码级）

用源码里的打包/解包规则对构造样例做离线解码，验证第 4、5 节的字段与单位自洽。这是**源码级验证**，不替代实车验收；网页按钮映射与固件解包逻辑均直接取自代码。

底盘 11 字节包（魔数 `AUT1` + seq u16 LE + left/right i16 LE + armed u8）：

| 动作 | 十六进制字节 | 解出 seq / left / right / armed | 判定 |
|---|---|---|---|
| 前进 | `41 55 54 31 07 00 2c 01 2c 01 01` | 7 / 300 / 300 / 1 | 前进 |
| 后退 | `41 55 54 31 08 00 d4 fe d4 fe 01` | 8 / -300 / -300 / 1 | 后退 |
| 左转 | `41 55 54 31 09 00 d4 fe 2c 01 01` | 9 / -300 / 300 / 1 | 左转 |
| 右转 | `41 55 54 31 0a 00 2c 01 d4 fe 01` | 10 / 300 / -300 / 1 | 右转 |
| 停车 | `41 55 54 31 0b 00 00 00 00 00 00` | 11 / 0 / 0 / 0 | 停止 |

判定依据网页 `vec`：`forward=[1,1]`、`reverse=[-1,-1]`、`left=[-1,1]`、`right=[1,-1]`，乘滑杆值 300；与固件 `parse_packet` 的小端、裁剪、`armed=data[10]&1` 一致。

机械臂单位：网页按 `x.value*π/180` 发弧度，固件 `f32::to_degrees` 转回度。样例 `position=[0, π/2, -π/4, π/6, -π/3]` 解出 `[0, 90, -45, 30, -60]`，落在各轴 `-90..90` 限位内；第 6 节的零位样例解出五个 0°。**确认 JSON 里是弧度、固件内部是度**，两者不能混用。

## 8. 当前已知风险（不是本快照要修的）

- PC 空闲时也每 20 ms 发停车包。2026-12-03 决定不做运行期控制权竞争：控制权由续发本身表达（底盘 300 ms、臂 400 ms 各自过期），PC→手机接管只在停车状态做，单操作员场景一次只开一个控制台。
- 页面“急停”只清底盘指令，不停机械臂在途轨迹。
- `/api/arm` 忽略 UDP 发送错误，HTTP 200 不代表 ESP32 已收到。
- ROS 桥发 `positions_deg`，合并固件期望 `position` 弧度；Web 已跑通不能证明 ROS 发令已通。
- 上电自测会让底盘前进约 5 s；未架空前不要给驱动上电。

> 2026-11-29 任务 C 已处理其中三条：急停改为整机停止、`/api/arm` 发送失败返回 502、删除上电自动前进。新的停止语义与台架验收表见 `STOP_BEHAVIOR.md`。本节其余条目保持基线原样，作为改动前的对照。
