# 任务 B · 机器人视角真实环境采集（S22+ + Astra Pro Plus + PC）

本目录是无线采集链路的 PC 端与操作入口。优先级 P0（项目主人 2026-12-26 调整，见 `GOOSE_ARCHITECTURE.md` 第 7 节）。
目标：把 S22+ 连接的 Astra Pro Plus 画面录成 `observation.py` 可直接回放的会话，供任务 I 模型评测、F 三维定位、J 建图复用。
第一版仅采集与无线发送；不做手机模型推理、自动导航与运动控制。

## 已确认的契约（出处）

| 契约 | 出处 |
|---|---|
| Astra Pro Plus：VID `0x2BC5`，深度 PID `0x060F`、独立 UVC 彩色 PID `0x050F`；深度 640×480@30、0.6–8 m、±3 mm@1 m、约 2.5 W/峰值 500 mA；彩色 UVC 最高 1920×1080@30 | `ASTRA_CAMERA.md` 第一、二节；Orbbec Astra Pro Plus 产品规格书 V1.2 |
| 640×480 出厂内参 `calibration_id=astra_pro_plus_060F`，`astra_color` 模式含彩色畸变；1080p 内参未标定，不得用 fx×3 | `pc/calibration/astra_pro_plus_060F.json`、`ASTRA_CAMERA.md` 第三节 |
| PC 与 Android 上深度相对彩色均水平镜像，必须翻回（`depth_mirror=horizontal`）；深度与彩色无硬件帧同步，按同一时钟域最近邻配对（默认 0.02 s） | `ASTRA_CAMERA.md` 第四节、`tools/astra/record_sequence.py`；S22+ 同场景 RGB/深度对照图与 `.workbuddy/tmp/b_sessions/b-20261226-153311`、`b-20261226-153420` |
| Android 侧已有 OpenNI 2.3.0.85 SDK（含 `openni2.3.jar`、`libuvc2-release.aar`、arm64-v8a/armeabi-v7a 原生库）；S22+ Android 16 曾运行修补版官方 demo，深度/IR/UVC 彩色可分别显示，但双流同时配对、转米、恢复与帧率未验证 | `ASTRA_CAMERA.md` 第五节、`.workbuddy/memory/archive_ASTRA_CAMERA_20261212.md` 第三/六节 |
| OTG 直连已由项目主人确认在旧 demo 取流中可用（2026-12-26）；单口 Host、相机供电、手机充电并发仍须分别实测 | 项目主人确认；`GOOSE_ARCHITECTURE.md` 第 4 节第 5 步 |
| 回放会话 `esp_observation_session_v1`：`manifest.json` + `frames/*.jpg`（手机原始 JPEG，不重编码）+ `frames/*.npy`（float32 米），逐帧 `rgb_sha256` 按解码 RGB 数组计算，`T_base_from_optical=null` 时拒绝发布车身三维点 | `pc/rua_esp/observation.py` 的 `ReplayFrameSource`、`record_replay_session`、`_validate_extrinsics` |
| 无安装外参独立验证前，不得发布实机车身三维点；观测时效自采集时刻起算，设备时钟与手机单调时钟不能直接相减 | `FACTS.md`「只读观测」、`GOOSE_ARCHITECTURE.md` 第 6 节 |
| Android 16 实机兼容：`TextureView` 不可设 `android:background`；广播注册须声明 `RECEIVER_NOT_EXPORTED`，故 UVC 采用 `org.uvccamera:lib:0.0.13` 而非 Orbbec 自带旧 AAR，深度侧自行实现 USB 权限广播而不使用厂商 `OpenNIHelper`；`android:extractNativeLibs="true"` 使 OpenNI 在 `/data/data/<pkg>/files` 找到驱动 so；UVC 设备须授予 `CAMERA` 运行时权限与 USB Host 授权 | S22+ 真机 logcat 核验；Maven Central `org.uvccamera:lib:0.0.13` 源码；OpenNI 2.3.0.85 `OpenNIHelper` 字节码与 `libOpenNI2.so` 驱动路径字符串 |

## 协议 esp_bcapture_v1

TCP 单连接（手机为客户端，PC 为服务端，默认端口 **8898**；全项目端口分配见 `CONTROL_BASELINE.md` 第 3 节）。每条消息：

```
magic(4B "ESPB") | header_len(u32 BE) | header(UTF-8 JSON) | payload | crc32(u32 BE, 覆盖 header+payload)
```

header 必备字段：`schema`、`kind`(hello/rgb/depth/telemetry/bye)、`session_id`、`generation`（USB 代次）、`seq`、`captured_at_ns`（`SystemClock.elapsedRealtimeNanos()`，RGB/深度同域）、`wall_clock_ms`、`payload_len`。
RGB 帧：`encoding=jpeg`，640×480，附 `calibration_id`、`width/height/stride`、`depth_mirror`。
深度帧：`encoding=u16le_zlib`，640×480 uint16 毫米经 zlib level 1 无损压缩，附 `depth_units=mm`、`device_clock_ns`（仅记录，不用于配对）、`depth_mirror`。
`hello` payload 含手机型号、Android 版本、ABI、采集模式、`remote_control`、`capture_active`；`telemetry` 每秒上报电量、温度、两路帧率、丢弃数与代次。

手机发现 PC 后即建立并维持 TCP 长连接、自动开始 RGB-D 双流采集，并自动重连（不等待出帧，无界面参数，见下节）。PC→手机命令在同一连接上以一行紧凑 JSON 发送：`{"cmd":"start"}` / `{"cmd":"stop"}`，与二进制 `ESPB` 帧互不混淆；手机收到后启停相机并回 `hello` 更新 `capture_active`。

PC 接收端另开**仅绑定 127.0.0.1:8897** 的本地预览/控制 HTTP（8899 归孪生服务；端口分配见 `CONTROL_BASELINE.md` 第 3 节）：`GET /api/status`、`GET /api/preview.jpg`（直接转发手机最新 JPEG，不重编码，超过 3 s 返回 204）、`POST /api/control {"action":"start"|"stop"}`。控制中心 `127.0.0.1:8080` 通过固定同源代理 `/api/capture/*` 访问它，不接受网页传入 host，不向局域网开放写接口。采集链路只读，不发送任何底盘/机械臂控制包，控制权仍由现有 Web 控制台独占（架构第 3.3 节）。

PC 按 `captured_at_ns` 最近邻有界配对（`--pair-tolerance` 默认 0.02 s）；超时未配对的 RGB 仍落盘并标 `pair_timeout`，不填背景或零点深度。深度落盘为 float32 米 `.npy`，uint16 毫米值精确无损；RGB 直接落手机原始 JPEG，不解码重编码 PNG；可选 `--tum` 以同卷硬链接导出 RTAB-Map 彩色图，不再重复占用磁盘。接收端默认受磁盘预算保护：单会话落盘上限 `--max-gb 10`、目标盘剩余下限 `--min-free-gb 5`，任一触发即正常收尾并写 `manifest.json`，避免无人值守录满磁盘；压测需要更长录制时显式调大上限，且不要依赖无上限录制。

### 自动发现（手机 App 自报，无需手填 IP 或 adb 取运行地址）

复用项目既有的 IPv4 多播组 `239.255.42.99`（出处：`chassis/README.md` 第 6 节），使用独立 UDP 端口 **4212**，与 4210 自动驾驶指令、4211 底盘/臂遥测发现隔离，不污染控制台设备列表：

1. 手机 App 启动后每 1 s 向 `239.255.42.99:4212` 发 `{"type":"bcapture_probe","schema":"esp_bcapture_v1","app":...,"phone":...,"android":...}`。
2. PC 接收端监听该多播组，按来源地址用同网段本机 IP 单播回 `{"type":"bcapture_offer","schema":"esp_bcapture_v1","host":"<PC局域网IP>","port":8898}`（回到 probe 来源端口）。
3. 手机自动建立 TCP 8898 长连接、发 `hello` 自报型号/Android 版本/ABI，并立即启动 RGB-D 双流采集；TCP 断线后自动重连并继续采集。手机界面不暴露任何参数或按钮，采集模式、`depth_mirror=horizontal`、UV 顺序按上表实测契约固定，PC 网页直接显示实时画面。

Android 侧持有 `WifiManager.MulticastLock`（`CHANGE_WIFI_MULTICAST_STATE` 权限）以接收多播应答；PC 侧可用 `--discovery-port` 改端口或 `--no-discovery` 关闭。

## 构建与一键启动

### 1. 构建工具链（优先复用本机 `A:\Android\SDK`）

需要 JDK 17、Android SDK platform 35 + build-tools、Gradle 8.13。源码在 `android_capture/`。
本机已有 `A:\Android\SDK`（含 `platforms\android-35`、`build-tools\35.0.1`、`platform-tools\adb.exe` 35.0.2），`platform-tools` 已加入用户 PATH；**不要重复下载 Android SDK**。JDK 17 与 Gradle 8.13 在 `.workbuddy/tmp/b-prep/toolchain`。
Orbbec 厂商库不入库，构建前复制一次；UVC 彩色流由 Gradle 从 Maven Central 解析 `org.uvccamera:lib:0.0.13`（不复制旧 `libuvc2-release.aar`）：

```bash
cd android_capture
ORBBEC_ANDROID_SDK="<OpenNI_2.3.0.85_android 解压目录>" bash scripts/setup_vendor.sh
# 使用本机已有 SDK：
export JAVA_HOME="A:/Develop/esp-robot/.workbuddy/tmp/b-prep/toolchain/jdk-17.0.2"
export ANDROID_HOME="A:/Android/SDK"
./gradlew assembleDebug
# 产物 android_capture/app/build/outputs/apk/debug/app-debug.apk
```

### 2. 安装 APK（仅安装阶段需要 adb）

```bash
pc/b_capture/install_apk.bat [手机IP:5555]
```
Android 无法让 App 自己安装自己，无线 adb 也须先有一次 USB 授权；省略参数时按 PATH → `A:\Android\SDK\platform-tools` 的顺序找 adb，并读取 `adb devices` 当前设备。安装完成后的采集运行期**不依赖 adb**，地址由手机 App 多播自报发现。

### 3. 一键启动 PC 接收

```bash
pc/b_capture/start_capture.bat
```
脚本启动接收端、自动发现与本机 8897 预览服务，会话落在 `.workbuddy/tmp/b_sessions/b-<时间>/`。

**零参数操作**（控制与观测都在 PC，符合架构第 3.3 节「手机屏幕不可见」）：

1. 启动 PC 接收端 `pc/b_capture/start_capture.bat`；
2. 启动控制中心 `A:\ct\x86_64-pc-windows-msvc\release\robot-control-center.exe web`（或 `cd pc/control_center && cargo run --release -- web`），浏览器打开 `http://127.0.0.1:8080`；
3. 打开手机 Goose Capture 并授予相机权限——此后无需任何点击或配置：App 自动发现 PC、自动 RGB-D 双流采集、自动推流，网页「机器人视角与采集」卡片直接显示实时画面；用同页底盘按钮或 Xbox 手柄控制移动，急停只停设备、不中断采集记录。
4. PC 接收端按 Ctrl+C 收尾写 `manifest.json`；会话落在 `.workbuddy/tmp/b_sessions/b-<时间>/`，可直接供任务 I 开发/留出评测。

PC 接收端 `auto` 模式按手机上报的 `depth_mirror=horizontal` 翻转深度（与 PC 直连一致，已同场景对照确认，见上表出处），无需手填。

软件自测（合成帧，不替代真机）：`python pc/b_capture/verify_receiver.py`。

## 真实设备验证清单（未实测项留空，禁止代填）

### 前置：硬件与供电记录（架构第 4 节第 1 步）
- [ ] 相机铭牌、固件 `RD2510`、VID/PID `0x2BC5:0x060F / 0x050F`、uid 实测记录
- [x] S22+ 型号、Android 版本、ABI、adb 连接方式与地址：SM-S9060 / Android 16 / arm64-v8a / USB adb `RFCT20EFN7D` / Wi-Fi `192.168.0.98`（PC `192.168.0.100`）（真机 adb 核验）
- [ ] 线材、OTG/HUB 型号、供电拓扑（单口 Host、相机供电、手机充电分别实测）

### B1：RGB 采集、无线传输、PC 录制回放
- [x] 先启 PC 接收端再开手机 App，手机自动发现 PC 并连接；PC 打印「手机自报」（真机核验）
- [x] TCP 8898 连接、`hello` 设备信息解析、telemetry 与正常 `bye` 收尾写 `manifest.json` / `telemetry.jsonl`（真机核验，无相机帧）
- [x] 控制中心网页「机器人视角与采集」自动显示实时预览，采集链路只读不占用底盘控制权（真机核验；底盘按钮与急停同页联调另列）
- [ ] 采集期间底盘按钮与急停同页实操正常
- [x] 手机前台枚举 PID_050F 并授权，640×480 彩色出帧；实看预览图确认红蓝色正常（`.workbuddy/tmp/b_sessions/b-20261226-152538`）
- [x] PC 收到 RGB 帧并落盘 `manifest.json` + `frames/*.png`，`rgb_sha256` 按 `observation.py` 口径（解码 RGB 数组）校验 41/41 通过（`.workbuddy/tmp/b_sessions/b-20261226-153420`）
- [x] `ReplayFrameSource` 打开该会话，`ObservationUnit.look('rgb')` 与 `locate(point)` 返回 `2d_only`，不报三维点（`.workbuddy/tmp/b_sessions/b-20261226-152538`）
- [ ] 实测成对（此处为 RGB）帧率、端到端延迟 P50/P95、丢帧数、Wi-Fi 续令间隔（记录，不预设达标；已记 15.48 s / 260 帧 ≈ 16.7 fps、丢弃 0，延迟待测）

### B2：RGB-D 同时采集、时间关联、无损深度
- [x] 两路同时打开并出帧；`generation` 与 `seq` 递增正常（`.workbuddy/tmp/b_sessions/b-20261226-153420`：RGB 41、深度 107、配对 28，`rgb_seq` 1–41 递增）
- [ ] 深度转米核对：尺量两个不同距离平面（0.7 m、1.2 m）并按出厂内参反投，误差与 PC 直连对照（见 `ASTRA_CAMERA.md` 第四节）
- [x] 移动前景时 RGB 与深度边缘对应；确认 Android 深度水平镜像（同场景对照图 `b-20261226-153311` 与 `b-20261226-153420`，已固定 `depth_mirror=horizontal`）
- [x] 配对误差分布、有效深度比例、无效值（0）比例；`pair_timeout` 计数（`.workbuddy/tmp/b_sessions/b-20261226-153311`：153 对，中位 9.06 ms、P90 17.36 ms、最大 19.82 ms；有效深度 48.3%；87 次 `pair_timeout` 未填零点深度）
- [x] 深度文件为 uint16 毫米→float32 米的精确无损转换（抽样 1043 mm → 1.043 m；float32 可精确表示全部 uint16 毫米值）

### B3：连续运行、USB 恢复、供电与遥测关联
- [x] PC 接收端重启后手机自动重连并恢复 RGB-D 双流采集，无需重启手机 App（`.workbuddy/tmp/b_sessions/b-20261226-155700`）
- [ ] 先插后开、先开后插、拒绝授权、拔出再插、旋屏、退后台各至少一次；拔出释放两路句柄且 `generation` 递增
- [ ] 前台连续运行 30 分钟、5 次重插；记录配对帧率、端点延迟 P50/P95、过期丢帧、温度、耗电、Wi-Fi 续令间隔。30 分钟连续运行实测已做（`b-20261226-164000`，1800 s，26520 RGB / 26479 配对 99.85% / 41 次超时 / 0 拒绝，`generation` 恒 7、电量 35→12%、温度 27.2→29.6 °C、A 盘 44.66→9.71 GB），但 **未通过**：运行约 18 分钟后 `dropped_frames` 从 504 升至 10911，预览延迟 17/60 个采样点超过 300 ms（最大 1429 ms）。根因指向每 10 帧重写整份缩进 `manifest.json`（收尾时 22.6 MB）与整份 `telemetry.jsonl` 的磁盘 I/O；已改为采集期紧凑清单 + 遥测增量追加（提交 `ad3d93e`）。复核跑 10 分钟（`C:/Users/ming8/.workbuddy/tmp/esp-robot-b-sessions/b-20261226-171800`，10080 RGB / 10077 配对 99.97% / 3 次超时 / 0 拒绝）显示渐进退化已消除（21 个采样点中仅第 120 s 出现一次 17.3 s 尖峰，其余均 ≤300 ms），但手机电量从 9% 掉到 1% 无法继续，故未构成有效 30 分钟复核；须给手机充电后重跑，同时完成单 USB-C 口 Host / 相机供电 / 手机充电并发实测，5 次重插仍待实测
- [ ] 电机停止与运行时各测一次是否掉 USB；单 USB-C 口 Host / 相机供电 / 手机充电三项分别实测
- [x] `telemetry.jsonl` 与帧时间轴关联核对：`python pc/b_capture/verify_telemetry.py <session_dir>` 校验 manifest 帧与遥测的 `generation` 对应、单调时钟与帧计数（按 App 重启分段）、`rgb_callback_fps` 与 `rgb_fps` 一致；随车会话中位 RGB 17 fps / 深度 30 fps、电量 54→44%、温度 24.5→27.4 °C、12 次 USB 重枚举未断流。底盘/臂网关遥测关联仍待同时录制

### 安全边界（首轮采用随车移动采集，项目主人 2026-12-26 确认）
- [ ] 手机端不启用模型推理、自动导航与运动控制；机器人移动由既有人工/控制台链路按 `CONTROL_BASELINE.md`、`STOP_BEHAVIOR.md` 与 `GOOSE_ARCHITECTURE.md` 第 3.3 节执行，保留人工急停与断能方式
- [ ] 随车移动时确认相机支架与 USB 线固定、不缠绕履带/机械臂；采集前先验证 OTG 直连在静止与电机运行两种状态下是否掉 USB
- [ ] 移动状态下的时间关联：本版仅记录 `wall_clock_ms` 与手机遥测，车身位姿/关节遥测与帧的精确关联待 B3 接入；在独立外参验证前不发布实机车身三维点
- [ ] 大录像与厂商库不入库；会话放 `.workbuddy/tmp/b_sessions/`，按架构第 6 节另管长期留存
