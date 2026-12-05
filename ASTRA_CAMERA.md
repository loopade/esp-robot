# Astra 相机调研与部署记录（2026-11-22）

手头两台 Orbbec 相机已完成驱动安装、RGB 实拍验证和 Android demo 部署，结论汇总如下。

## 一、设备识别

| | Astra Pro | Astra Pro Plus |
|---|---|---|
| USB 识别 | VID_2BC5 & **PID_0401**（深度+麦克风） | **PID_060F**（深度+麦克风）+ **PID_050F**（UVC 彩色） |
| RGB 通道 | OpenNI 私有通道（不暴露 UVC，设备管理器里看不到摄像头） | 独立 UVC"USB 2.0 Camera"，免驱，可当普通网络摄像头 |
| RGB 分辨率 | 640×480@30 | 最高 1920×1080@30（可调 720p/480p） |

深度部分完全相同：结构光 850nm、640×480@30、FOV H58.4°/V45.5°、0.6–8m、精度 ±3mm @ 1m、USB 2.0、功耗 ~2.5W。**唯一差距是 RGB 摄像头**。

实测验证：Astra Pro 的 RGB **硬件层存在且可用**——用 OpenNI COLOR 流（RGB888 640×480@30）成功取帧，实拍蓝色手册颜色还原正常。Pro 的彩色流必须走 OpenNI，成不了系统摄像头。

### Astra Plus 与 Astra Pro Plus：VID/PID 相同，只能靠固件版本区分（2026-12-04 项目主人提供）

这两款的芯片 ID 完全一样，都是 `0x2bc50601`，**用 VID/PID 分不出 Plus 和 Pro Plus**。唯一区别是固件修订号：

| 型号 | Firmware | Chip | 其余字段（两者完全相同） |
|---|---|---|---|
| Astra **Plus** | `V5.8.22-RD2403` | `0x2bc50601` | SDK `Standard 2.3.0 (Build 86-beta6)`；FPGA `0xffff`；System `0xc`；FWBaseLine `V5.8`；Board `Unknown`；ChipType `MX6000` |
| Astra **Pro Plus** | `V5.8.22-RD2510` | `0x2bc50601` | 同上 |

**判定方法**：`PS1080Console.exe` 输出里的 `Firmware:` 行，看 `-RDxxxx` 后缀 —— **RD2403 = Plus，RD2510 = Pro Plus**。FPGA / System / FWBaseLine / ChipType 这四项两机一致，不能拿来区分。

本机 `060F` 的型号已确认：2026-12-04 用 OrbbecSDK v1.10.37 打开该设备后，日志读到固件修订号 `RD2510`，对应 Astra Pro Plus。`PS1080Console` 之前只显示 `FW=5.8.22 (14)`，未显示 RD 后缀。

## 二、PC 端（Windows）

- 深度驱动：Orbbec 官方 `SensorDriver_V4.3.0.22`（obdrv4），安装后设备显示 "ORBBEC Depth Sensor"，状态 OK。
- **OrbbecSDK v2 不支持这台 Astra Pro Plus**。项目目标是直接用 OrbbecSDK v1 取流。下文保留 NiViewer 和 OpenNI2 的历史验证记录。
- 依赖：VC++ 2013 x64 运行库（MSVCR120.dll），已安装。
- RGB 抓帧脚本：`capture.py`（Python ctypes 直调 OpenNI2.dll），可直接复用到机器人项目。

关键路径：
- **OpenNI SDK 已在本机，不要再下载**：`A:\工具\astra\OpenNI_2.3.0.86_202210111950_4c8f5aa4_beta6_windows\Win64-Release\`
  - 运行时用的那份（含驱动）：`tools\NiViewer\`（`OpenNI2.dll` + `OpenNI.ini` + `OpenNI2\Drivers\orbbec.dll`）
  - 该目录的 `orbbec.ini` 已调好：`UsbInterface=2`（BULK）、`[Depth] Resolution=1`（VGA 640×480）、深度输出格式默认 `100`（1 mm 整数）
  - Python 用法：`os.add_dll_directory(NiViewer目录)` + `ctypes.WinDLL(OpenNI2.dll)`，`oniInitialize(NiViewer目录)`
  - 2026-12-03 我又重复下了一份 114 MB 到工作区，已删；找东西先看这里
- OpenNI SDK（Android）：`astra-android` 文件夹
- 工作区原始下载若已清理，官方直链：
  - 驱动 `https://dl.orbbec3d.com/dist/drivers/win32/astra-win32-driver-4.3.0.22.zip`
  - OpenNI Win `https://dl.orbbec3d.com/dist/openni2/v2.3.0.86-beta6/Orbbec_OpenNI_v2.3.0.86-beta6_windows_release.zip`（注意是**套壳 zip**，里面还有一层）
  - OpenNI Android `https://dl.orbbec3d.com/dist/openni2/v2.3.0.85/Orbbec_OpenNI_v2.3.0.85_android_release.zip`

**这份 SDK 是经典 OpenNI 2.x API，符号名与网上常见的 2.2+ 教程不同（2026-12-03 踩过）**：
- 取帧用 `oniStreamReadFrame(stream, OniFrame**)` + `oniFrameRelease(frame)`，**没有** `oniStreamGetFrame`
- 建流用 `oniDeviceCreateStream(dev, sensorType, OniStreamHandle*)`，**没有** `oniSensorInfoGetStream`
- 设模式用 `oniStreamSetProperty(stream, 3 /*VIDEO_MODE*/, &mode, sizeof(mode))`，**没有** `oniStreamSetVideoMode`
- `OniSensorType` 是 **IR=1 / COLOR=2 / DEPTH=3**；传 1 会拿到 IR 帧（像素格式 203 GRAY16），数值像亮度、FOV 读成 0
- `ONI_STREAM_PROPERTY_HORIZONTAL_FOV=1`、`VERTICAL_FOV=2`、`VIDEO_MODE=3`（不是 4/5）
- 驱动默认开 VERBOSE 日志会刷屏，`oniInitialize` 后调 `oniSetLogMinSeverity(3)` 静音

**实测内参（2026-12-03，640×480，1 mm 深度）**：`HFOV=57.95°`、`VFOV=45.11°`、`fx=577.90`、`fy=577.94`、`cx=319.5`、`cy=239.5`（按 `f=(w/2)/tan(fov/2)`，回投误差 0.0000 px）。彩色是独立 UVC，OpenCV `VideoCapture(0, CAP_DSHOW)` 直接可取，两者不同源、有基线，要做 RGB-D 融合必须另标外参。

### OrbbecSDK v1.10.37 深度取帧：已打通（2026-12-04）

**结论：驱动保持官方 `obdrv4` 4.3.0.22 不动，不换 WinUSB、不装 Zadig。** SDK v1 自带 OpenNI USB 后端（`ob_usb.dll` 里导出 `libusb_get_interface_path` / `libusb_get_windows_path`），它本来就是通过私有接口访问 `obdrv4` 设备的；真正的问题是**路径解析**，与驱动归属无关。

现象：原版 `HelloOrbbec.exe` 报 0 台，日志 `Found a usb port without interface url! drop it!`。根因有两处：

1. **枚举阶段**：SDK 拿到 060F 复合设备的父节点后，用 `libusb_get_interface_path()` 取子接口路径，对 `obdrv4` 的 `MI_00` 返回 NULL，于是该端口被判为“没有 interface url”丢弃。
2. **打开阶段**：补齐路径后能枚举到 1 台，但 `ob_device_list_get_device()` 仍报 `Open device by path failed, ret-1`。原因是 SDK 拿**父设备路径**（`...PID_060F#6&21F3052F&0&1#{A5DCBF10-…}`）和**MI_00 接口路径**（`...&MI_00#7&351a732&0&0000#{c3b5f022-…}`）做字符串比较，两者永远不等。

最小修复（只在测试进程内生效，不改驱动/注册表/系统文件）：

| 拦截点 | 处理 |
|---|---|
| `libusb_get_interface_path`（`OrbbecSDK.dll` 的 IAT） | 原函数返回 NULL 且设备为 `PID_060F` 时，返回 SetupAPI 查到的真实 `MI_00` 路径 |
| `libusb_get_windows_path`（同上） | 同一台 060F 的**父设备**路径，也返回上面那条 `MI_00` 路径 |

第二处是关键：**让父路径和子接口路径报成同一条**，SDK 内部的父子比较自然成立，因此**不需要去 hook `strcmp`/`_stricmp`**（试过，容易在 SDK 高频调用时崩 0xc000001d）。

实测结果（`fix_enum.py` / `read_depth.py`，复用 `.workbuddy/tmp/obsdk-v1/`）：

- 设备枚举 1 台，`Astra Pro Plus, PID=0x060F`，`uid=7351a73200000`，打开成功，固件 `RD2510`；
- Pipeline 深度流 `OB_SENSOR_DEPTH=3`、640×480@30、请求 `OB_FORMAT_Y11`，实际下发 **`OB_FORMAT_Y16`（format=8）**，每帧 `614400` 字节 = 640×480×2，单位 mm；
- 30 帧用 1.10 s（27.2 fps），30 帧全非零、30 个时间戳互不相同；同一场景中心 5×5 ≈ 694–709 mm，与 OpenNI 读数一致。

**出厂标定（SDK 直接读出，640×480）**

| | fx | fy | cx | cy |
|---|---|---|---|---|
| 深度 | 577.902 | 577.902 | 316.67 | 237.08 |
| 彩色 | 544.305 | 544.305 | 313.96 | 235.45 |

- 深度畸变：`k1=-0.08015 k2=0.23432 p1=-0.00089 p2=0.00118 k3=-0.18855`
- 彩色畸变：`k1=0.10348 k2=-0.13637 p1=-0.00065 p2=0.00180 k3=-0.07949`
- D2C 平移（mm）：`-25.298, -0.254, -0.982`

深度 fx/fy 与第二节按 FOV 反推的 577.90 完全吻合，可以互为交叉验证；cx/cy 以出厂值（316.67 / 237.08）为准，之前用图像中心 319.5 / 239.5 是近似的。**有了出厂标定就不再需要棋盘格标内参**，只剩手眼外参要标。

⚠️ 该修复尚未落到“能双击运行的成品”：`fix_enum.py` / `read_depth.py` 是 Python + ctypes 的验证程序，两处拦截靠进程内 IAT patch 实现。要做成 C++ 集成，等价做法是在 SDK 枚举与打开路径处把 `obdrv4` 的 `MI_00` 接口与父设备关联成同一路径，其余交给原版 SDK。

### 本机插着两台 Orbbec，必须按 PID 选（2026-12-04 踩过）

`oniGetDeviceList` 返回 **2 台**：

| 索引 | 型号 | PID | 说明 |
|---|---|---|---|
| [0] | Astra（经典款） | `0x0401` | 只有深度+音频，**没有** 可用的彩色 |
| [1] | Astra Pro Plus | `0x060F` | 彩色 UVC 是 `0x050F`（"USB Camera"），深度+音频在 060F |

**坑**：脚本原来写 `oniDeviceOpen(infos[0].uri)`，一直开的是经典 Astra，而彩色抓的是 Pro Plus 的 UVC —— 两台不同相机，深度和 RGB 拍的根本不是同一个场景（曾出现「深度中位 2427 mm、RGB 里纸看着像 68 cm」这种自相矛盾）。**必须按 PID 选**，`capture_pair.pick_device()` 已改成 `DEVICE_PID=0x060F`。

**连带影响**：2026-12-03 晚 60 cm / 100 cm 那两组偏差数据（608.7 / 1004.0）是**经典 Astra（0401）**测的，不能代表 Pro Plus。要用于 Pro Plus 必须重测。

### 量程与近距盲区（2026-12-03 实测，影响任务 F 的相机安装位置）

- 官方量程 **0.6–8 m**，精度 ±1–3 mm @ 1 m（规格书 V1.2 与官网一致）。
- **30 cm 处整帧 0 有效像素**：连续 20 帧一个点都取不到；同一面墙挪到 60 cm 就有 60.9% 有效。相机本身正常（IR 帧可出图、设备枚举 `PID=0x060F` 正常），是结构光在近距解不出图案。
- 因此**不能把相机装在机械臂末端做近距离测量** —— 臂要抓的工件多在 0.3–0.5 m，正好落在盲区。相机应固定在侧面或斜上方、离目标 ≥0.6 m；或在测量前把臂伸出去，让目标进入量程。

### 偏差实测（2026-12-03，两点，真值靠目测）

| 真值（目测，从前壳算） | 30 帧中位 | 跨帧 σ | 偏差 |
|---|---|---|---|
| 600 mm | 608.7 mm | 0.44 mm | +8.7 mm（+1.46%） |
| 1000 mm | 1004.0 mm | 0.00 mm | +4.0 mm（+0.40%） |

**这两个点证明不了精度，只证明重复性。** 跨帧 σ 是 0.00–0.44 mm，同一位置极其稳定，这是真的。但**真值是我凭目测报的整数**，两点拟合出来的 `read = 0.9883·true + 15.8`（比例 −1.18%、等效偏移 +15.8 mm）在两点上残差恒为 0，没有任何验证意义。

更关键的是：**偏差不随距离变大而变大**（600 处 +8.7，1000 处只有 +4.0），纯固定偏移（两端偏差应相等）和纯比例误差（应达 +14.6）都不成立。而"目测 60 cm 实际 60.9 cm、目测 100 cm 实际 100.4 cm"是完全可以有的读数误差（1.4% / 0.4%），这比"传感器有 −1.18% 比例误差"更容易解释这两组数。

**结论：这组数据与"传感器完全准确 + 目测距离有 ±1.5% 误差"无法区分。不要再拿它推导精度。**

要拿到真精度，得换成不依赖"距离真值"的测法：**用已知尺寸的平面靶标**（A4 纸 210×297 mm 就够），在约 70 cm 处用深度 + 内参算出它的宽高，直接比尺寸误差 —— 这正是任务 F 真正要的"能不能用它量工件尺寸"，且不需要知道相机离它多远。

### 两个观察坑

- **伪彩图会骗人**：按 p5–p95 拉伸时，平墙的 604–613 mm 会被铺满整条彩虹，看着像"中间有大块近物"。判断结构要看固定量程灰度图或直接看有效值分位，别信默认拉伸的伪彩。
- **手持数据不能进误差表**：1 cm 手抖在 0.6 m 处就是 1.7% 误差。2026-12-03 手持录制时同"位置"读数从 469 跳到 609 mm，全是位移，不是传感器噪声（同位置跨帧 σ 只有 0.44 mm）。标定必须用固定支架。

### 标定参数已落位，并收成可复用的采集入口（2026-12-04 晚）

出厂标定不再只躺在临时脚本的输出里：

| 位置 | 内容 |
|---|---|
| `pc/calibration/astra_pro_plus_060F.json` | 标定参数本体，`calibration_id = astra_pro_plus_060F`，带固件 `RD2510`、uid、读出日期与顺序声明。F/G/N 的误差表都要引用这个 ID |
| `tools/astra/camera.py` | 打开设备（含两处 IAT patch）、读标定、连续取深度帧、`depth_to_xyz` 反投 |
| `tools/astra/capture.py` | 命令行采集：`python tools/astra/capture.py --frames 30 --out x.npz [--png x.png] [--rgb]` |
| `tools/astra/size_check.py` | 靶标尺寸精度验证（任务 F 第一层），自动找靶标、逐行逐列求亚像素边界 |
| `tools/astra/align_check.py` | 深度投影到彩色，检查 D2C 外参与彩色内参 |
| SDK 精简包 | 已从 `.workbuddy/tmp` 复制到 `A:/工具/astra/OrbbecSDK_v1.10.37_min`（13 MB，厂商二进制不入 git，可用 `ORBBEC_SDK_DIR` 覆盖） |

实测（2026-12-04 23:26）：15 帧 32.1 fps、帧号步长全为 1、中位 713 mm、有效像素 79.7%。

⚠️ **畸变参数的顺序是个坑**：SDK 给的是 8 元组 `[k1,k2,k3,k4,k5,k6,p1,p2]`，OpenCV 收的是 `[k1,k2,p1,p2,k3]`。直接按原顺序塞给 `cv2.undistort` 会把 `k3=-0.1885` 当成 `p1`，畸变反而被改坏。转换统一走 `camera.py:opencv_distortion()`。

⚠️ **patch 是进程级的**：同一个进程只能服务一种 PID。若同时插着 `0401` 和 `060F`（060F 才是本项目的 Pro Plus），跨 PID 复用会拿到错的接口路径，`camera.py` 直接报错而不是悄悄跑。

### 任务 F 第一层：A4 靶标实测通过（2026-12-04 23:40，2026-12-05 换算法后复算）

纸（210×297）立在墙边、约 658 mm、相机固定。`size_check.py` 自动找出靶标后**逐行/逐列独立求亚像素边界**（抛物线拟合梯度峰），每行/列用**该行边界各自内侧的深度**折算，不假设整张纸共面：

| | 测得 | 真值 | 误差 | 逐行/列 10–90% 分位 |
|---|---|---|---|---|
| 宽 | 210.6 mm | 210 | **+0.6 mm（+0.29%）** | 208.6–212.6（242 行） |
| 高 | 295.7 mm | 297 | **−1.3 mm（−0.44%）** | 292.8–297.9（166 列） |

左上位置（纸中心在画面左侧 x 40–230、上半部，714 mm，相对相机偏航约 18°）：

| | 测得 | 真值 | 误差 | 逐行/列 10–90% 分位 |
|---|---|---|---|---|
| 宽 | 209.6 mm | 210 | **−0.4 mm（−0.21%）** | 207.3–211.9（228 行） |
| 高 | 296.0 mm | 297 | **−1.0 mm（−0.32%）** | 293.7–298.1（166 列） |

**结论：出厂内参 + 深度在 0.66–0.72 m 处量 A4，两个位置、两个方向都在 0.5% 以内（≤1.3 mm），且两个位置互相印证。** 分位区间 ±2 mm 来自纸边本身不平（纸立着靠墙，边有翘曲），不是传感器噪声。高度两帧都偏 −1 mm，是个稳定的小系统偏差。

> 2026-12-05 连改两处公式，原因都是「靶标不可能正对相机」：
> 1. 原来用「整行中位深度 × 像素宽 / fx」→ 改成**左右边界各自取内侧 3 px 的深度**。
> 2. 原来量 `ΔX` → 改成**三维距离 `sqrt(ΔX²+ΔZ²)`**（宽度方向是水平的）。纸偏航 18° 时 `ΔX` 已缩水 cos(18°)，左上那帧按 `ΔX` 读到 197.8（−5.8%），按三维距离是 209.6（−0.21%）。高度同理用 `sqrt(ΔY²+ΔZ²)`。

四条方法学结论，别走回头路：

1. **深度流出图相对彩色是水平镜像的**（2026-12-05 实测）。判据：把深度边缘投影到彩色，比「原样 / 水平镜像 / 垂直翻转 / 旋转180」× 「SDK 正身 / 反向」八个组合的彩色梯度加权得分，两帧独立采集都是**水平镜像 + SDK 正身**最高（0.044~0.048，其余 0.027~0.040，随机错位约 0.02）。镜像不只是看着反了：等价于把主点换成 `(W-1)−cx`，不翻回来整片点云左右偏 5.7 px，越靠边越偏。`capture.py` 落盘前就翻，npz 里 `depth_in_color_frame=true`；旧数据（2026-12-05 之前）是镜像的，离线分析要手动 `[:, ::-1]`。
2. **D2C 方向是 SDK 定义**（`P_color = R·P_depth + t`），前提是深度已翻回彩色坐标系。这条是上面八组合里「正身优于反向」得出的，`align_check.py` 现在用同一个得分当判据。
3. **不要用「彩色覆盖率」判方向**：正反两个方向覆盖率 49.4% / 50.8%，几乎一样，按覆盖率选会选错。
4. **不要用彩色图定边界**：深度图里纸与墙的台阶（658 vs 763）非常干净。此前「彩色里的纸比深度投影宽 5%」的结论是在**镜像对**上量的，**已作废**，不要再引用。

**测尺寸的摆位要求（不是可选项）**：纸要**放在比背景明显更远的支撑上，离墙 30~50 cm**（书堆、椅背、纸箱都行）。只垫起 3~5 mm 不够——纸自己斜着放就能吃掉 100 mm 的落差，四条边里总会有一条跟背景同深度。`size_check.py` 每次都会打印「四边深度台阶」，某边 <40 mm 时边界不可信，一条有效边都没有时会直接报错而不是给个看似合理的数。

`find_target` 是两步：先按「比背景近 40 mm」取种子，再用种子拟合平面把「到平面 <5 mm」的像素收进来。少了第二步，斜放的纸会被深度阈值从中间截断（实测 200 px 宽的纸只认出 56 px）。生长若碰到 ROI 边界就判为「连成背景了」，退回上一步。

**待做（按依赖顺序）**：

1. **换位置与距离重测**：同一张纸挪到视场左上/右上/左下/右下各测一次（检查是否需补畸变），再按近/中/远三档（约 0.7 / 1.2 / 2.0 m）各测一次。`size_check.py` 换 `--label` 区分。**已完成：中心（0.66 m）、左上（0.72 m）。还缺右上/左下/右下与 1.2/2.0 m。**
2. **手眼外参**：等相机固定到车身（当前状态：**未装机**），用独立实物点标 `T_base_camera`。
3. **彩色 1080p 内参（G 之前才需要）**：出厂彩色内参只对 640×480 有效。1920×1080 是 16:9，640×480 是 4:3，两者不是简单缩放关系（纵向要么裁切要么改 FOV），**不能把 fx×3 直接用**。要用就在 1080p 下拿 A4 靶标实测一次（已知尺寸 + 已知距离验证像素宽），验过再写进标定文件。当前测尺寸环节不需要彩色精度，先不做。

## 三、Android 端

- 手机（Android 16）通过无线 adb（`192.168.0.98`，adb 在 `astra-android\platform-tools`）部署了 Orbbec 官方 OpenNI demo。
- **官方 demo 的 DepthReaderPoll 一开就崩**，根因：APK 内 `assets/openni/orbbec.ini` 配置了 `OutputFormat=102`（u9.2 Shift 原始格式）+ `Resolution=17`（640×400），demo 的 OpenNIView 渲染器不认识。
- 已修补重签：ini 改为 `OutputFormat=100`（1mm 深度）+ `Resolution=1`（VGA 640×480），`uber-apk-signer` 重签后安装成功。
- 修补版 APK：`astra-android\Samples_patched-aligned-debugSigned.apk`（调试签名，**不能被官方包覆盖安装**，以后更新都用它）。
- IR 流、UVC 彩色流（ColorReaderUVC）正常。

## 四、机器人选型结论

- **机器人相机：Astra Pro Plus**——深度与 Pro 完全相同，RGB 最高 1080p 是 6.75 倍像素量优势，抓袜子类语义分割任务（YOLO/SAM 输入也就 320~640）受益明显；算力不足时切 480p，此时画质仍 ≥ Pro（binning 信噪比更高）。
- **Astra Pro 已改作电脑摄像头用途**，不参与机器人项目。
- 已知坑：黑色织物吸红外，深度图大洞；结构光怕阳光直射。
- RGB-D 融合需标定 RGB 与深度外参（OpenNI 可读出厂内置标定）。

## 五、Windows Hello：不可行

- 两台均无 Hello 认证（无 face-auth DDI 驱动，WHQL 认证不可绕过），社区无任何"驱动级破解"成功案例。
- 唯一官方认证过的外接深度相机是 Intel RealSense F200/SR300（官方 DCM 驱动，二手 ¥50–100，Win11 兼容性需实测）。
- 替代方案：FaceWinUnlock 类 2D 人脸解锁（安全性低）、或直接买 Hello 认证 USB IR 模组（¥50–150）。

## 六、S22+ 双流验证与任务 B 的差距（2026-11-27）

项目主人确认：在三星 S22+ 上运行过奥比中光官方 Android demo，随后整理出本文；所用相机为 Astra Pro Plus，安装包已按第三节修补并重签。

这与 `GOOSE_ARCHITECTURE.md` 任务 B 的“双流”验收**不等同**。现有证据只证明：

- OpenNI 深度流可由 demo 显示（修补 `orbbec.ini` 为 `OutputFormat=100`、`Resolution=1` 后 `DepthReaderPoll` 不再崩溃）；
- IR 流和 UVC 彩色流可分别显示；
- 彩色通道是独立 UVC 设备，枚举为 `PID_050F`。

尚缺任务 B 通过所需的记录：

1. 同一时间轴上的 RGB + 深度成对帧，而不是分别打开两路 demo；
2. 深度数值可按比例转米，且移动前景时 RGB 与深度边缘对应；
3. 成对帧率、时间戳来源、分辨率、像素格式和 stride 的实测值；
4. 拔出再插后两路恢复与采集代次处理；
5. 手机前台连续运行时长与掉帧情况。

结论：任务 B 记为**部分完成，待补验收**。在补齐上述记录前，实机三维融合不启动；定位算法可先用 PC 录制数据继续开发。
