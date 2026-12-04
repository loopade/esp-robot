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

## 二、PC 端（Windows）

- 深度驱动：Orbbec 官方 `SensorDriver_V4.3.0.22`（obdrv4），安装后设备显示 "ORBBEC Depth Sensor"，状态 OK。
- **新版 OrbbecViewer（OrbbecSDK v2）不支持 Astra 系列**，必须用 OpenNI SDK 的 NiViewer。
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
