# Astra Pro Plus 相机：配置与测量口径（当前有效）

本文只记录**当前有效的结论与操作口径**，每条带出处。试错过程、已推翻的结论、逐次修正的时间线不写这里，见 `.workbuddy/memory/archive_ASTRA_CAMERA_20261212.md`（迁移前全文底稿）及 `2026-12-03/04/05.md` 日志。

## 一、设备识别与选型

| | Astra Pro | Astra Pro Plus |
|---|---|---|
| USB 识别 | VID_2BC5 & PID_0401（深度+麦克风） | PID_060F（深度+麦克风）+ PID_050F（UVC 彩色） |
| RGB 通道 | OpenNI 私有通道，不暴露 UVC | 独立 UVC「USB 2.0 Camera」，免驱 |
| RGB 分辨率 | 640×480@30 | 最高 1920×1080@30 |

深度部分两者完全相同：结构光 850 nm、640×480@30、FOV H58.4°/V45.5°、0.6–8 m、±3 mm @1 m、USB 2.0、~2.5 W。**唯一差距是 RGB 摄像头。**

- **机器人相机选 Astra Pro Plus**，1080p 对语义分割（YOLO/SAM 输入 320~640）有像素量优势，算力不足可切 480p；Astra Pro 已改作电脑摄像头，不参与机器人项目。（出处：本文原第四节）
- **Plus 与 Pro Plus 靠固件区分，VID/PID 相同**（芯片 ID 都 `0x2bc50601`）：看 `PS1080Console.exe` 的 `Firmware:` 后缀——`RD2403` = Plus，`RD2510` = Pro Plus。本机 `060F` 为 Pro Plus（RD2510）。（出处：项目主人提供，2026-12-04）
- 已知限制：黑色织物吸红外致深度大洞；结构光怕阳光直射。（出处：本文原第四节）

## 二、PC 端驱动与 SDK

- 深度驱动保持官方 **obdrv4 4.3.0.22**，不换 WinUSB、不用 Zadig。（出处：2026-12-04 实测）
- **OrbbecSDK v2 不支持本机 Astra Pro Plus**；取流用 **OrbbecSDK v1.10.37**。（出处：2026-12-04）
- OrbbecSDK v1 自带 OpenNI USB 后端，通过私有接口访问 obdrv4；枚举失败的真正原因是路径解析，不是驱动归属。

**路径解析修复**（最小、只在测试进程内生效，不改驱动/注册表/系统文件）：patch `OrbbecSDK.dll` 的两个 IAT 槽——

| 拦截点 | 处理 |
|---|---|
| `libusb_get_interface_path` | 原函数返回 NULL 且设备为 PID_060F 时，返回 SetupAPI 查到的真实 `MI_00` 路径 |
| `libusb_get_windows_path` | 同一台 060F 的父设备路径也返回上面那条 `MI_00` 路径，使父子比较成立 |

不要 hook `strcmp`/`_stricmp`（高频调用会崩 0xc000001d）。复用脚本 `.workbuddy/tmp/obsdk-v1/{fix_enum,read_depth}.py`。（出处：2026-12-04）

**关键路径**（本机已有，不要重复下载）：
- OpenNI SDK：`A:\工具\astra\OpenNI_2.3.0.86_202210111950_4c8f5aa4_beta6_windows\Win64-Release\`
- 运行时那份（含驱动）：`tools\NiViewer\`（`OpenNI2.dll` + `OpenNI.ini` + `OpenNI2\Drivers\orbbec.dll`），`orbbec.ini` 已配 `UsbInterface=2`、`Resolution=1`、深度默认 `100`
- 精简 SDK 包：`A:/工具/astra/OrbbecSDK_v1.10.37_min`（13 MB，厂商二进制不入 git，可用 `ORBBEC_SDK_DIR` 覆盖）

**OpenNI 2.x 经典 API 符号差异**（与常见 2.2+ 教程不同）：取帧 `oniStreamReadFrame`/`oniFrameRelease`（无 `oniStreamGetFrame`）；建流 `oniDeviceCreateStream`（无 `oniSensorInfoGetStream`）；设模式 `oniStreamSetProperty(...,3 /*VIDEO_MODE*/,...)`（无 `oniStreamSetVideoMode`）；`OniSensorType` 为 IR=1/COLOR=2/DEPTH=3；FOV=1/2、VIDEO_MODE=3；初始化后 `oniSetLogMinSeverity(3)` 静音。（出处：2026-12-03）

## 三、标定参数与采集入口（当前有效）

标定本体在 `pc/calibration/astra_pro_plus_060F.json`，`calibration_id = astra_pro_plus_060F`（带固件 RD2510、uid、读出日期）。F/G/N 的误差表都引用这个 ID。（出处：2026-12-04，commit a9380cb）

**出厂内参**（640×480，1 mm 深度；FOV 反推的 fx/fy 与出厂值吻合，主点以出厂值为准）：
- 深度：`fx=fy=577.902`、`cx=316.67`、`cy=237.08`；畸变 `[k1,k2,p1,p2,k3]=[-0.08015, 0.23432, -0.00089, 0.00118, -0.18855]`
- 彩色：`fx=fy=544.305`、`cx=313.96`、`cy=235.45`；畸变 `[0.10348, -0.13637, 0.00180, -0.00065, -0.07949]`
- D2C 按 SDK 定义 `P_color = R·P_depth + t`（R/t 见标定文件），前提是深度已翻回彩色坐标系。

**采集工具**（`tools/astra/`，口径以此为准）：`camera.py`（开设备+两处 patch+读标定+`depth_to_xyz` 反投，默认去畸变）、`capture.py`（存 npz，落盘前把镜像深度翻转，`depth_in_color_frame=true`）、`spacing_check.py`（双凸台当前口径）、`measure_table.py`（逐帧剔除坏帧汇总）、`align_check.py`（D2C 与彩色内参）、`fov_scan.py`、`fixture/make_target.py`。`size_check.py`（A4）降为历史对照，不进误差表。

**相机外参标定工具**：`tools/astra/extrinsic_calib.py`，求彩色口真实光心/光轴相对 URDF `camera_optical_frame` 的刚体变换。实拍发现云台指令角与实际俯仰角不一致：每次先回零再切目标、图像纯旋转测得指令 −4/−8/−12/−16/−20/−24° 对应约 1.0/3.1/7.2/9.6/13.0/16.6°（小角度粘滞）；项目主人 2026-12-20 未安排量角，接受近似值。脚本默认读 manifest 的 `q6_deg`；加 `--pitch-from-zero` 时每帧用同次回零帧与目标帧角点射线的纯旋转角替代（忽略平移视差，近似）。输入 manifest 可按 `board` 字段分多个平放摆位、`split=holdout` 留出仰角只报残差；`--board-mode free` 下相机外参只有 4/6 DOF 可辨识（绕/沿相机 X 轴方向与板位姿不可分），`flat`（板平放、法向=base +Z）下 5/6 DOF 可辨识（仅沿相机 X 轴平移不可辨）；J6 整体零位偏移落在不可辨识方向里，无法由图像发现。多摆位可改善平移弱方向（合成 3 摆位）。6mm 对角桥会拉偏默认 5x5 `cornerSubPix`，脚本用 11x11 窗口，合成偏差回落到约 0.4 px。合成闭环 `--self-test` 6/6（含板倾斜却按 flat 解必失败、误用深度口内参时解出的外参明显偏离真值）。**实测近似外参**存 `pc/calibration/rgb_optical_extrinsic.json`（`status=approximate`）：12 帧立放单摆位 free、`--pitch-from-zero`，`T_optical_frame_rgb` 平移 (−12.19, −3.98, −3.97) mm、旋转角 2.80°，rms 1.486 px（max 4.37 px，未达 1.0 px 合格线），无独立留出；平移 y/z 与俯仰角尺度弱可辨（换参考/噪声可移动约 20 mm）。仿真 `pc/twin/mjcf.py:_optical_cam_pose` 读该文件；此近似值不是 G0 独立证据。出处：`tools/astra/extrinsic_calib.py`、`pc/calibration/rgb_optical_extrinsic.json`、`.workbuddy/memory/2026-12-20.md`。

两个必须遵守的坑：
1. **SDK 畸变是 8 元组** `[k1,k2,k3,k4,k5,k6,p1,p2]`，OpenCV 收 `[k1,k2,p1,p2,k3]`；直接塞原顺序会把 k3 当 p1、把畸变改坏。转换统一走 `camera.py:opencv_distortion()`。
2. **patch 是进程级的**，同一进程只能服务一种 PID；同时插 0401 与 060F 时跨 PID 复用会拿到错路径，`camera.py` 直接报错。

**近距盲区**：结构光在 30 cm 解不出图案（60 cm 有 60.9% 有效像素），相机不能装在机械臂末端测 0.3~0.5 m 工件；要固定在侧面/斜上方、离目标 ≥0.6 m。（出处：2026-12-03 实测）

## 四、尺寸测量口径（任务 F 第一层，当前有效）

**靶标：`dual_post.stl` 双凸台**（`fixture/make_target.py` 生成：底板 140×45×4 + 两个 Ø30×12 凸台、中心距 100 mm，平躺打印、圆柱朝上、无支撑，顶层层数 ≥4）。量两个凸台顶面质心的三维间距。

- **A4 纸靶标已降级为历史对照**：ISO 216 对 210×297 档裁切公差 ±2.0 mm（±0.95% 不确定度），只能证明「误差 <1%」，不能证明 0.3%；且纸每次形状随支撑/湿度变，不满足「同一物理靶标」前提。不进误差表。（出处：2026-12-05）
- **卡尺真值取 `c2=(L_out+L_in)/2`**：几何恒等式，与两凸台是否等径无关；`c1=L_out−D` 仅在 D 等于平均直径时成立，降为交叉校验（差 >0.2 mm 说明量错或不等径）。打印后必须卡尺实测，不能信 STL 名义值——实测直线方向只缩 0.05%，圆弧特征（凸台外径）缩 0.53%。（出处：2026-12-05，PLA 0.2 层高，`L_out=129.84`/`L_in=70.06`/`D=29.84`，真值 99.95 mm）
- **定位方式**：沿深度 3 mm 步长全量程（300~3000 mm）扫描，用卡尺直径反推的面积上限排除大平面、二阶矩长短轴比排除长条；不能用「画面里最近的像素」（凸台在 0.7 m 只占 0.33% 像素，2% 分位就落到底板）。自检：等效直径应≈卡尺值（差 >2 mm 告警），圆度应≈1（>1.6 判不圆）。（出处：2026-12-05）
- **反投四口径**：① 深度相对彩色水平镜像，主点换成 `(W−1)−cx`，不翻回点云左右偏 5.7 px，`capture.py` 落盘前已翻（旧数据离线需 `[:,::-1]`）；② D2C 方向按 SDK `P_color=R·P_depth+t`；③ 不用彩色覆盖率判方向（正反 49.4%/50.8% 几乎一样）；④ 不用彩色图定边界，用深度台阶。（出处：2026-12-05 八组合实测）
- **必须去畸变**：反投用纯针孔公式会让视场边缘（u≈74/151）偏 −2~−3%，主点附近畸变≈0 才碰巧准；`camera.py:depth_to_xyz()` 默认用 `undistortPoints`，`undistort=False` 仅作历史对照。（出处：2026-12-05 实测，同帧 97.55→98.89 mm）
- **质心算法用 `refine_top_centroid` 加权质心**，不用 `core` 像素平均（1.2 m 处被深度量化黏连撑偏，D_moment 42 vs 卡尺 29.84）；质心的 (u,v) 用加权，深度用扫描得到的原始顶面 `z_med`（加权 z 会把 z 拉浅 1~5 mm 污染反投）。（出处：2026-12-05，commit `5ac8b2a`）
- **摆位是硬前提**：靶标放在比背景明显更远（30~50 cm）的支撑上，某边深度台阶 <40 mm 时边界不可信；`size_check.py` 打印四边深度台阶。两凸台顶面深度差 >3 mm 判未摆平，数据不进误差表——多采消不掉姿态偏差，必须重摆。（出处：2026-12-05，commit `6c4b7c2`）
- **两类坏帧自检**（`spacing_check.py` 告警 / `measure_table.py` 逐帧剔除）：① 质心偏移 `|refined−raw| > 0.2×顶面半径`（权重窗口抓偏；1.2 m 阈值放宽到 30%）；② 深度差 >3 mm。（出处：2026-12-05）
- **ROI 锚点**只用于锁定已知位置，先用全图原始帧确认靶标真实位置再固定，不能用来挑好看的数。（出处：2026-12-05，commit `2858619`）
- `find_target` 两步：先按「比背景近 40 mm」取种子，再用种子拟合平面收「到平面 <5 mm」的像素；少了第二步斜放的靶标会被深度阈值从中间截断。（出处：2026-12-05）

**误差表**（`measure_table.py` 汇总，每格 ≥3 帧取均值，真值 99.95 mm）：

| 距离 | 位置 | 结果 | 误差 |
|---|---|---|---|
| 0.7 m | center（竖放，量 Y 轴） | 99.35±0.62 mm | −0.60% |
| 0.7 m | left-top（横放） | 98.66±0.23 mm | −1.29% |
| 0.7 m | right-top（横放） | 99.09±0.29 mm | −0.86% |
| 0.7 m | left-bottom（横放） | 99.73±1.15 mm | −0.22% |
| 0.7 m | right-bottom（横放） | 100.25±0.51 mm | +0.30% |
| 1.2 m | center（横放） | 100.15±0.30 mm | +0.20% |

**状态：部分完成，不是通过。** 缺测（如实保留）：1.2 m 的 right-top / left-bottom / right-bottom 三点、2.0 m 全档、第二层手眼外参 `T_base_camera`。0.7 m 横向误差全在 dx（|dz|<3 mm），与 center 竖放的 Y 轴不是同一条轴，不能说「中心最准」。2.0 m 档光学分辨率下限约 1%，测完也不改变决策。（出处：2026-12-05 晚收口）

**待做（按依赖顺序）**：
1. 手眼外参按 `GOOSE_ARCHITECTURE.md` 第 5 节核验。已有装机实拍及其适用范围见 `FACTS.md`「车载视觉基准」。
2. 补测仅在有新精度诉求时做：1.2 m 剩余三点、2.0 m 档。
3. 彩色 1080p 内参：出厂值只对 640×480 有效，16:9 与 4:3 不是缩放关系，`fx×3` 不能用；要用须在 1080p 下拿 A4 实测。当前测尺寸环节不需要，先不做。

## 五、Android 端

手机（Android 16）经无线 adb（`192.168.0.98`）部署 Orbbec 官方 OpenNI demo。官方 demo 的 DepthReaderPoll 崩溃，因 APK 内 `orbbec.ini` 为 `OutputFormat=102`/`Resolution=17`；修补重签包 `astra-android\Samples_patched-aligned-debugSigned.apk`（调试签名，不能被官方包覆盖）实际仅改到 `OutputFormat=100`，`[Depth] Resolution=17`（640×400）因 CRLF 未替换。IR 流与 UVC 彩色流正常。（出处：2026-11-27 部署记录；2026-12-26 解包核验旧目录 `C:/Users/ming8/WorkBuddy/2026-11-22-12-19-03/astra-android/`）

任务 B 的最小采集 APK 见 `android_capture/`（OpenNI 2.3.0.85 Android SDK + `libuvc2-release.aar`，显式选择 640×480 `DEPTH_1_MM`，`assets/openni/orbbec.ini` 已修补为 `OutputFormat=100`/`Resolution=1`）；构建、回放接口与真机验收清单见 `pc/b_capture/README.md`。

任务 B「双流」当前只证明：深度流可显示、IR 与 UVC 彩色可分别显示、彩色枚举为 PID_050F。**尚缺**同一时间轴成对帧、深度转米与边缘对应、帧率/时间戳/格式实测、插拔恢复、前台连续运行——补齐前任务 B 记「部分完成」，实机三维融合不启动，定位算法可先用 PC 录制数据开发。
