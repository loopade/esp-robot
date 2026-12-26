# ESP Robot

仓库包含 ESP32 固件、电脑端控制程序和机械臂模型：

```text
chassis/                 底盘与机械臂合并固件
arm/                     机械臂源码（arm/control/pca9685/protocol 为两个固件共用的唯一一份）
pc/
  control_center/         底盘和机械臂统一控制/Web 控制台（Rust）
  arm_stack/              机械臂 ROS 2、Podman 和 Xbox 控制
  twin/                   MuJoCo 数字孪生（场景、物理、UDP 服务）
  rua_esp/                桌面臂的 RUA 框架适配层与抓取执行链
```

## ESP32 固件

固件统一从 `chassis/` 构建，默认同时启用底盘和机械臂。两个 feature 可分别启用：

```powershell
cd chassis
cargo +esp build --release --target xtensa-esp32-espidf
cargo +esp build --release --target xtensa-esp32-espidf --no-default-features --features chassis
cargo +esp build --release --target xtensa-esp32-espidf --no-default-features --features arm
```

Wi-Fi 是公共功能，两个模块共用一次连接。ESP-IDF 工具链和本机 Wi-Fi 配置按 `chassis/.cargo/config.toml` 设置。

机械臂接线（ESP32 与 PCA9685 共地）：

- ESP32 GPIO21 接 PCA9685 SDA，GPIO22 接 SCL；PCA9685 的 VCC 接 ESP32 逻辑电源。
- PCA9685 舵机电源端使用匹配舵机规格的独立电源，并与 ESP32/PCA9685 共地；不要从 ESP32 的 3.3V 引脚给舵机供电。
- 五个 180° 机械臂舵机依次接 PCA9685 的 CH0–CH4；摄像头云台俯仰舵机（SG90）接 CH5；固定姿态舵机接 CH12。按模块标注对齐信号、V+ 和 GND。

## 电脑端控制台

启动底盘和机械臂统一控制台（Web）：

```powershell
cd pc\control_center
cargo run --release -- web
```

机械臂 ROS 2 / Xbox 控制环境：

```powershell
cd pc\arm_stack
.\podman_up.ps1 -Launch
```
Xbox 手柄控制：在 Windows 连接手柄后，另开一个 PowerShell 运行：

```powershell
cd pc\arm_stack
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\xbox_control.ps1
```

按键：左摇杆上下/左右控制底盘前进和转向；方向键左右控制机械臂底座，方向键上下控制肩关节；右摇杆控制肘关节和腕俯仰；LB/RB 控制腕旋转，LT/RT 控制夹爪。X 切换精细模式，Y 重置速度。松开左摇杆即停车，Ctrl+C 退出时会发送停车指令。

## 自然语言抓取演示

左对话右画面的抓取演示由 `pc/rua_esp/grasp_demo.py` 一条命令跑完（启孪生 → 启环境服务 → 复位 → 执行 → 刷新回放）：

```powershell
cd pc\rua_esp
python grasp_demo.py
```

画面在 `http://127.0.0.1:8890`（常驻回放）与 `http://127.0.0.1:8891`（episode 期间实时）。链路、端口、能力边界与换真机方式见 `pc/rua_esp/README.md`。

## 固件升级（Wi-Fi OTA）

设备和电脑在同一局域网时不必插 USB。构建产物统一落在 `A:/ct`（三个 crate 的 `target-dir` 都写死在这里）：

```powershell
cd chassis
cargo +esp build --release
espflash save-image --chip esp32 --flash-size 4mb `
  A:/ct/xtensa-esp32-espidf/release/tracked-chassis A:/ct/tracked-chassis.bin
```

然后在控制台网页的「固件升级」卡片点「升级固件」（等价于 `POST /api/ota {"host":"192.168.0.175"}`）。设备会从 `http://<电脑局域网地址>:8081/firmware/latest.bin` 拉镜像，写进**另一个** OTA 槽再重启，约 15 秒完成。

- 8081 是唯一对局域网开放的端口，只发固件；控制面仍然只听 `127.0.0.1:8080`。全项目端口分配见 `CONTROL_BASELINE.md` 第 3 节「当前有效端口分配」。
- 分区表是双槽（`chassis/partitions.csv`，各 `0x1F0000`）。固件在 Wi-Fi 与 UDP 就绪后才 `mark_app_valid`，新版本起不来或连不上网会自动退回旧槽。
- **改分区表只能靠串口**，OTA 改不了它。串口救砖：

```powershell
espflash flash --chip esp32 --port COM3 `
  --bootloader A:/ct/xtensa-esp32-espidf/release/bootloader.bin `
  --partition-table A:/Develop/esp-robot/chassis/partitions.csv `
  --erase-parts otadata --target-app-partition ota_0 `
  A:/ct/xtensa-esp32-espidf/release/tracked-chassis
```

如果设备升级时卡在下载阶段，先查 Windows 防火墙是否放行了 `robot-control-center.exe` 在私有网络上的入站 8081。