# DEXMART 四足機器狗 · Quadruped Robot Dog

[繁體中文](#繁體中文) · [English](#english)

![ROS 2](https://img.shields.io/badge/ROS%202-Lyrical%20%7C%20Humble-blue) ![joints](https://img.shields.io/badge/joints-12-blue) ![protocol](https://img.shields.io/badge/motor-CiA%20402%20%7C%20MIT-lightgrey) ![license](https://img.shields.io/badge/license-MIT-green)

工研院（ITRI）四足機器狗的 ROS 2 控制軟體：12 關節 Dexmart PJI106／OMS2 馬達、HI14 IMU、雙語 GUI。
ROS 2 control software for the ITRI quadruped robot dog: 12 Dexmart PJI106 / OMS2 joint motors, an HI14 IMU and a bilingual GUI.

---

## 繁體中文

### 功能

| | |
|---|---|
| **馬達驅動** | 12 個關節 slot，每條匯流排一個 CAN 擁有者（`motor_can_interfaces`，例如 `FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12`），可設定每條匯流排的故障策略 |
| **控制協定** | `motor_protocol:=cia402`（預設，SDO 上的 Profile Position，驅動器 `01-11`＝5）或 `mit`（Raw MIT，`01-11`＝6） |
| **IMU** | HI14（Node 8）TPDO1–4，只收不送，發布 `sensor_msgs/Imu` 與 Euler 角 |
| **GUI** | PySide6，英文／繁中：馬達、校準、姿態、IMU、診斷頁。GUI 只走 ROS 2，不直接開 CAN |
| **USB2CAN** | SOULDE／DingLAB USB2CAN 經橋接程式接到 `vcan`；也支援 SocketCAN、gs_usb |
| **安裝包** | AAEON IPC 與 PC 的 `.run` 安裝包（`deploy/`），開機自動啟動服務 |

### 架構

```text
PySide6 GUI／使用者的 ROS 2 程式
        │ topics / services
        ▼
Motor Driver Node ──────── HI14 IMU Node
        │                        │
安全檢查與命令仲裁            TPDO 解碼
        │                        │
CiA 402 runtime／MIT 排程     CAN 只收
        │                        │
每條匯流排一個 CAN socket      IMU CAN 介面
        │
USB2CAN 橋接 → PJI106／OMS2 × 12
```

### 快速開始（mock，不需硬體）

```bash
cd ros2_ws
source /opt/ros/lyrical/setup.bash      # IPC 上是 humble
colcon build --symlink-install
source install/setup.bash
cd ..
ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true
```

預設值：`backend=mock`、`motor_tx_policy=RX_ONLY`、CAN 介面空白。launch 不會設定 Linux CAN 介面，介面名稱要在目標機器上確認後才填。

離線測試：`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests -q`（假的 transport，不碰 CAN）。

### ROS 介面

| 名稱 | 型別 | 用途 |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | 已指派且在線的馬達回授 |
| `/motor_status` | `dexmart_msgs/MotorStatusArray` | 12 個 slot 的狀態、故障、限位、匯流排健康 |
| `/motor_commands` | `dexmart_msgs/MotorCommandArray` | 目標命令，全部經 driver 安全檢查 |
| `/imu/data`、`/imu/euler` | `sensor_msgs/Imu`、`geometry_msgs/Vector3Stamped` | HI14 加速度、角速度、四元數、Euler 角 |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | CAN 與 IMU 頻率、新鮮度、故障 |

服務：`/motor/enable`、`/motor/set_command`、`/motor/e_stop`、`/motor/discover`、`/motor/safe_feedback_poll`、`/motor/set_mapping`。不開放 Set Zero。

### 安全

- 送訊模式 `motor_tx_policy`：`RX_ONLY`（預設，完全不送）、`FD_ONLY`（只送停止與讀取）、`MOTION`（可出力，必須明確設定）。
- Enable 需要 `mapping_confirmed`、六個限位與驅動器範圍都齊全。未知的方向、零點、限位一律是 null／`UNKNOWN`，程式不會自己補。
- 軟體 E-stop **不是實體急停**：馬達可能出力時，隨時要能切斷馬達電源。
- 命令逾時預設保持最後位置（`command_timeout_action=hold`）：斷線時關節仍會出力。

### 文件

| 文件 | 內容 |
|---|---|
| [使用說明書](docs/manual/USER_MANUAL_zh-TW.md) | 安裝、啟動、GUI 操作、直接用 ROS 2 控制 |
| [環境說明](docs/manual/ENVIRONMENT_zh-TW.md) | IPC、網路、CAN 介面設定 |
| [右前腿 4–6 號安裝與校準](docs/manual/MOTOR_5_6_SETUP_zh-TW.md) | 接線、ID、三點校準 |
| [交接指南](docs/HANDOVER_GUIDE_zh-TW.md) | 交付內容與未完成項目 |
| [目前狀態](docs/HANDOFF.md) | 每顆馬達狀態、阻塞、已驗證與未驗證項目 |
| [專案計畫](docs/PROJECT_PLAN.md) | 架構、Gate、馬達設定欄位 |

### 驗證範圍

硬體狀態不寫在這裡，以 [`docs/HANDOFF.md`](docs/HANDOFF.md) 與 [`docs/evidence/`](docs/evidence/) 為準。`tests/` 與 mock 的結果不是實機驗證。LiDAR、D435f 相機尚未整合。

---

## English

### Features

| | |
|---|---|
| **Motor driver** | 12 joint slots, one CAN owner per bus (`motor_can_interfaces`, e.g. `FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12`), per-bus fault policy |
| **Protocol** | `motor_protocol:=cia402` (default, Profile Position over SDO, drive `01-11` = 5) or `mit` (Raw MIT, `01-11` = 6) |
| **IMU** | HI14 (node 8) TPDO1–4, receive only; publishes `sensor_msgs/Imu` and Euler angles |
| **GUI** | PySide6, English / Traditional Chinese: motors, calibration, poses, IMU, diagnostics. The GUI talks to ROS 2 only and never opens CAN |
| **USB2CAN** | SOULDE / DingLAB USB2CAN through a bridge to `vcan`; SocketCAN and gs_usb are also supported |
| **Installers** | `.run` installers for the AAEON IPC and a PC (`deploy/`); services start at boot |

### Architecture

```text
PySide6 GUI / your ROS 2 program
        │ topics / services
        ▼
Motor Driver Node ──────── HI14 IMU Node
        │                        │
safety checks, arbitration   TPDO decoder
        │                        │
CiA 402 runtime / MIT loop   CAN receive only
        │                        │
one CAN socket per bus       IMU CAN interface
        │
USB2CAN bridge → PJI106 / OMS2 × 12
```

### Quick start (mock, no hardware)

```bash
cd ros2_ws
source /opt/ros/lyrical/setup.bash      # humble on the IPC
colcon build --symlink-install
source install/setup.bash
cd ..
ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true
```

Defaults: `backend=mock`, `motor_tx_policy=RX_ONLY`, blank CAN interfaces. The launch never configures Linux CAN interfaces. Fill in interface names only after you confirm them on the target machine.

Offline tests: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests -q` (fake transports, no CAN).

### ROS interfaces

| Name | Type | Purpose |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | Feedback from assigned, online motors |
| `/motor_status` | `dexmart_msgs/MotorStatusArray` | State, faults, limits and bus health of the 12 slots |
| `/motor_commands` | `dexmart_msgs/MotorCommandArray` | Target commands; all pass the driver's safety checks |
| `/imu/data`, `/imu/euler` | `sensor_msgs/Imu`, `geometry_msgs/Vector3Stamped` | HI14 acceleration, angular rate, quaternion, Euler angles |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | CAN and IMU rates, freshness, faults |

Services: `/motor/enable`, `/motor/set_command`, `/motor/e_stop`, `/motor/discover`, `/motor/safe_feedback_poll`, `/motor/set_mapping`. Set Zero is not exposed.

### Safety

- Transmit policy `motor_tx_policy`: `RX_ONLY` (default, sends nothing), `FD_ONLY` (stop and read requests only), `MOTION` (can produce torque; must be set explicitly).
- Enable requires `mapping_confirmed`, all six limits and the drive ranges. Unknown direction, zero offset and limits stay null / `UNKNOWN`; the software never fills them in.
- The software E-stop is **not a physical emergency stop**. Keep a way to cut motor power whenever the motors can move.
- On a command timeout the driver holds the last position by default (`command_timeout_action=hold`): joints keep their torque if the link drops.

### Documentation

The manuals are in Traditional Chinese.

| Document | Content |
|---|---|
| [User manual](docs/manual/USER_MANUAL_zh-TW.md) | Install, start, GUI, direct ROS 2 control |
| [Environment](docs/manual/ENVIRONMENT_zh-TW.md) | IPC, network, CAN interface setup |
| [Front-right leg motors 4–6](docs/manual/MOTOR_5_6_SETUP_zh-TW.md) | Wiring, IDs, three-point calibration |
| [Handover guide](docs/HANDOVER_GUIDE_zh-TW.md) | Delivered items and open work |
| [Current status](docs/HANDOFF.md) | Per-motor state, blockers, verified and unverified items |
| [Project plan](docs/PROJECT_PLAN.md) | Architecture, gates, motor configuration fields |

### Verification scope

Hardware status is not kept in this file; see [`docs/HANDOFF.md`](docs/HANDOFF.md) and [`docs/evidence/`](docs/evidence/). Results from `tests/` and the mock backend are not hardware verification. LiDAR and the D435f cameras are not integrated yet.

---

## 專案結構 · Repository layout

```text
can_control/          MIT / CiA 402 / CAN / HI14 / USB2CAN bridge, ROS nodes, GUI
config/motors.json    12 joint slots (fields: docs/PROJECT_PLAN.md)
ros2_ws/src/          dexmart_msgs, dexmart_bringup, can_control (symlink)
deploy/               IPC and PC installers
tests/                offline tests (fake transports, no CAN)
docs/                 manuals, plan, handoff, evidence, reviews
```

License: [MIT](LICENSE) · © 2026 Dexmart Co., Ltd.
