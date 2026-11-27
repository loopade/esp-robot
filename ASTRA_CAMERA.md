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
- OpenNI SDK（Win64）：`astra-test` 文件夹内的 `OpenNI_2.3.0.86.../Win64-Release`（NiViewer 在 `tools/NiViewer`）
- OpenNI SDK（Android）：`astra-android` 文件夹
- 工作区原始下载若已清理，官方直链：
  - 驱动 `https://dl.orbbec3d.com/dist/drivers/win32/astra-win32-driver-4.3.0.22.zip`
  - OpenNI Win `https://dl.orbbec3d.com/dist/openni2/v2.3.0.86-beta6/Orbbec_OpenNI_v2.3.0.86-beta6_windows_release.zip`
  - OpenNI Android `https://dl.orbbec3d.com/dist/openni2/v2.3.0.85/Orbbec_OpenNI_v2.3.0.85_android_release.zip`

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
