# 工程事实源（单一权威）

本文只记录**当前为真的工程契约与已经拍板的技术路线**。每条必须带出处。过程、试错、已推翻的结论不写这里，见 `.workbuddy/memory/`。

其他文档引用本文，不复制事实。发现事实冲突时，先更新本文并解决冲突，再改引用处。

## 物理与机械契约

| 契约 | 出处 |
|---|---|
| 整机是履带移动机器人；`base_link` = 底盘本体（不是固定基座），有 x/y/yaw 自由度 | `chassis/README.md`、`TWIN_ASSETS.md`、`GOOSE_ARCHITECTURE.md` 第 1 节 |
| 机械臂不是五轴：J1/J2/J3 定位置，J4 滚转，J5 夹爪（mimic），J6 云台俯仰；笛卡尔接口只能 `move(x,y,z,roll)` | `GOOSE_ARCHITECTURE.md` 第 2 节（CH0–5/CH5=joint_6）、第 8.1 节（`look` 转云台）、`arm/src/` |
| 整机 URDF = **24 link / 23 joint / 24 STL**，根 `base_link`；2026-12-12 新增 `astra云台_1_*` 四 link、joint_6 与两个刚性关节。旧「21 link / 20 joint」是 11-29 导出快照，已作废，其他地方一律引用本条 | 实测 `D:/OneDrive/Design/3D/机械臂/ros2/arm_description/urdf/机械臂.xacro`（grep `<link`/`<joint` 得 24/23）、`verify_twin.py` 13/13、`.workbuddy/memory/2026-12-12.md` |
| 零位 = 大臂竖直朝上，**不加偏置**；`joint_2=+90°` 才是水平 | 项目主人实物通电确认，`.workbuddy/memory/2026-11-29.md` 第 45 行 |
| mimic：`joint_1_slave←joint_1×−1`、`joint_5_slave←joint_5×−1`；真正带动臂的是从动轴 | URDF、IK 实测 |
| 三份 `.cargo/config.toml` 的 `target-dir` 固定 `A:/ct`，不许另建 | 三份 config，产物路径契约 |

## 技术路线（已拍板，非取代关系）

两条线并存、用途不同，谁都没有取代谁：

| 路线 | 用途 | 权威文档 | 状态 |
|---|---|---|---|
| RViz2 + ROS 2 观测线 | 产品运行时的三维观测：真实遥测/定位驱动模型显示 | `GOOSE_ARCHITECTURE.md` 第 5.1 节、`DIGITAL_TWIN_NEXT_STEPS.md` | 正式路线，2026-11-29 定调「只用 ROS 2 官方栈、观测端固定在 PC」 |
| MuJoCo 物理仿真线 | 算法开发与验证（运动学、抓取、推）；独立模式、独立数据源 | `GOOSE_ARCHITECTURE.md` 第 190 行「动力学模拟以后用独立模式和独立数据源接入」、`pc/twin/` | `pc/twin/` 源码已入库（2026-12-12，commit `3d9a6fb`），运行时产物 `.build/` 忽略 |

`DIGITAL_TWIN_NEXT_STEPS.md` 是 RViz2 观测线的实施清单，有效，不是过时文档。

最终目标：M1 人工控制与三维观测 → M2 无标记导航 → M3 中文巡检 → M4 抓取交付；决策走 RUA（策略模型 + 工具层 + 本体），端点三档可换。出处 `GOOSE_ARCHITECTURE.md` 第 1 节。

## 待拍板（未定，不得当事实）

- 作业面高度（0.28 m 支撑台 vs 改安装）、「旁边」判据（73 mm 中心距）、夹爪是否标定。出处：2026-12-12 工作日志。
- 台架实测数据只能由项目主人填写，`STOP_BEHAVIOR.md` 第 6 节留空。
