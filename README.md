# Dual CubeMars AKE90-8 + Magnetic Brake Control (Arduino Portenta H7 + Jetson Orin ROS 2)

Reference firmware, ROS 2 bridge, Web UI, and hardware documentation for controlling **two CubeMars AKE90-8 KV35 actuators** and **two power-off magnetic brakes** using an **Arduino Portenta H7** mounted on a **Portenta Hat Carrier (`ASX00049`)**.

Supports three operating modes:
1. **Jetson Orin ROS 2 / Raw UART Bridge** (`TX2`/`RX2` @ `115200` baud) — publish `20 Hz` joint states/angles/brake telemetry and subscribe to angle, brake, speed, accel, and E-stop commands.
2. **Standalone Wi-Fi AP Web Control** (`http://192.168.3.1/`) — mobile/browser control interface hosted directly on the Portenta H7.
3. **Diagnostic Serial Sketches** (`115200` USB Monitor) — UART RX probing, hardware loopbacks (`Serial1`, `Serial3`, `Serial2Hat`), Jetson relay testing, brake toggles, and safe unloaded test moves.

---

## Repository Structure

```text
.
├── ake90_ros2_2motor/
│   └── ake90_ros2_2motor.ino     # Portenta H7 firmware for Jetson Orin ROS 2 / ASCII UART bridge
├── jetson_ros2_bridge/
│   └── ake90_ros2_node.py        # ROS 2 (rclpy) Python node running on Jetson Orin
├── ake90_wifi_2motor/
│   └── ake90_wifi_2motor.ino     # Standalone Wi-Fi AP web controller (SSID: AKE90-Robot1)
├── test_motor1_uart/
│   └── test_motor1_uart.ino      # Motor 1/2 RX probe, loopback (M1/M2/TX2-RX2), Jetson relay & test move
├── test_motor2_uart/
│   └── test_motor2_uart.ino      # Dedicated Motor 2 (Serial3) + Brake 2 test & zero origin tool
├── docs/
│   ├── SOP_WEB_SERVER.md         # Illustrated SOP guide for the Wi-Fi web controller (Malay)
│   └── webserver_ui_sop.png      # Annotated screenshot for the web server SOP
├── diagram.pdf                   # System wiring / MOSFET brake driver schematic
└── LICENSE                       # MIT License & Copyright notice
```

---

## Build Environment & Dependencies

* **Arduino Target:** Install **`Arduino Mbed OS Portenta Boards`** (tested with **`v4.6.0`**) and select **`Arduino Portenta H7`** (M7 core, FQBN `arduino:mbed_portenta:envie_m7`).
  * Uses only built-in core libraries (`Arduino.h`, `WiFi.h`) — no third-party Arduino libraries required.
  * **DFU Upload Tip:** If flashing fails with `dfu-util: No DFU capable USB device available (exit status 74)`, **double-press the Portenta RESET button** (slowly breathing green LED) before uploading.
* **Jetson Orin Dependencies (ROS 2 mode):**
  * ROS 2 packages: `rclpy`, `sensor_msgs`, `std_msgs`
  * Python serial package: `pip install pyserial`
  * Linux UART device: **`/dev/ttyTHS1`** on JetPack 6.x (L4T R36+) or **`/dev/ttyTHS0`** on JetPack 5.x (L4T R35).
* **Vendor Calibration Software (Not Hosted in Repo):**
  * `CubeMarsTool` (`V3.x`, excluded from GitHub due to `>100 MB` file limit) + **R-Link** USB-UART adapter (download from CubeMars official resources).

---

## Hardware, Power & Pinout (`ASX00049` + Jetson Orin)

* **Motor Power Rail:** `48V` nominal DC supply for CubeMars AKE90-8 actuators (driver working range `18V – 52V`; bench observed `~43.5V–49.8V`).
* **Brake Power & Driver (`diagram.pdf`):** `24V` DC rail switched via N-channel MOSFET drivers (e.g., `IRF520`) for power-off magnetic brakes (`HIGH` = energized / brake released, `LOW` = engaged / locked). Fit a **`10 kΩ` gate pulldown resistor** so brakes remain physically locked during Portenta boot or reset.
* **Logic & Grounding:** All UART lines are **3.3V TTL** with **TX/RX crossed** and **common GND** tied cleanly across the Portenta Hat Carrier, MOSFET brake drivers, motor UART GND, and Jetson Orin.

| Subsystem | Portenta Hat Carrier Pin | MCU / Core Interface | Connection & Baud Rate |
| :--- | :--- | :--- | :--- |
| **Motor 1 UART** | `J5` Pin 32 (`TX1`), Pin 29 (`RX1`) | `Serial1` (`PA_9` / `PA_10`) | `TX1 → M1 RX`, `RX1 ← M1 TX` (`921600` baud) |
| **Motor 2 UART** | `J5` Pin 8 (`TX3`), Pin 10 (`RX3`) | `Serial3` (`PJ_8` / `PJ_9`) | `TX3 → M2 RX`, `RX3 ← M2 TX` (`921600` baud) |
| **Brake 1** | `J5` Pin 11 (`GPIO2`) | `PD_4` | `HIGH` = release, `LOW` = engage/lock (starts `LOW`) |
| **Brake 2** | `J5` Pin 13 (`GPIO6`) | `PG_10` | `HIGH` = release, `LOW` = engage/lock (starts `LOW`) |
| **Jetson Orin UART** | `J6` Pin 14 (`TX2`), Pin 16 (`RX2`), Pin 15 (`GND`) | `UART Serial2Hat(PG_14, PG_9, NC, NC)` | `J6 TX2 → Jetson Pin 10 (RXD)`, `J6 RX2 ← Jetson Pin 8 (TXD)`, `J6 GND ↔ Pin 6/9 (GND)` (`115200` baud) |

> **Critical Portenta H7 Core Note:** On `ArduinoCore-mbed` (`4.6.0`), built-in `Serial2` maps to `PA_15` / `PF_6` — **not** Hat Carrier `J6` `TX2`/`RX2`. Firmware explicitly constructs `UART Serial2Hat(PG_14, PG_9, NC, NC)` to route `USART6` to `J6` Pin 14/16.

---

## Manufacturer Specifications & Unit Conversions (`CubeMars AKE90-8 KV35`)

| Parameter | Manufacturer Rating | Notes / Relation to Firmware |
| :--- | :--- | :--- |
| **Rated Voltage (Working Range)** | `48 V` (`18 V – 52 V`) | Use a PSU capable of peak surge current |
| **KV / Torque Constant ($K_t$)** | `35 RPM/V` / `0.272 N·m/A` | Used with FOC control |
| **Gear Ratio / Backlash / Poles** | `8:1` planetary / `9 arcmin` / `21` pole pairs | `GEAR_RATIO = 8.0f`, `POLE_PAIRS = 21` |
| **Rated / Peak Torque** | `55 N·m` continuous / `170 N·m` peak | Rated current `21 ADC` / peak `72 ADC` (transient only) |
| **Rated / No-Load Output Speed** | `120 RPM` (`720 °/s`) / `~210 RPM` (`@ 48V`) | Firmware cap `10000 ERPM` = `59.52 RPM` (`357.1 °/s`) |
| **Encoders** | `21-bit` motor shaft / `15-bit` output shaft | Single-turn absolute encoders |
| **Operating Temp / Mass / Size** | Ambient `-20..+50 °C` (Driver `-20..+65 °C`) / `1.4 kg` / `Ø107.5 × 43.5 mm` | Avoid sustained stall without thermal monitoring |

### Unit Conversion Formulas (Implemented in Firmware & ROS 2 Node)
$$\text{Output RPM} = \frac{\text{ERPM}}{\text{POLE\_PAIRS} \times \text{GEAR\_RATIO}} = \frac{\text{ERPM}}{21 \times 8} = \frac{\text{ERPM}}{168}$$

* **Degrees/sec:** $\text{deg/s} = \text{Output RPM} \times 6$
* **Radians/sec (`ake90_ros2_node.py`):** $\text{rad/s} = \text{Output RPM} \times \frac{2\pi}{60}$
* **Examples:** `200 ERPM = 1.19 RPM (7.1 °/s)`, default **`1200 ERPM = 7.14 RPM (42.9 °/s)`**, max **`10000 ERPM = 59.52 RPM (357.1 °/s)`**.

---

## Verified CubeMars AKE90-8 V3 UART Protocol (`921600` Baud)

If building custom firmware on another MCU or direct PC controller, all multi-byte values use **big-endian** byte order:

* **Frame Structure:** `[0xAA] [len] [payload[0 .. len-1]] [CRC16_Hi] [CRC16_Lo] [0xBB]`
* **CRC16-CCITT (`crc16()`):** Polynomial **`0x1021`**, initial value **`0x0000`**, computed over `payload[0 .. len-1]`.

| Command ID | Name | Payload Format | Description |
| :--- | :--- | :--- | :--- |
| `0x00` (`0`) | `COMM_FW_VERSION` | `[0x00]` (`len = 1`) | Query drive firmware version (`test_motor1_uart.ino`) |
| `0x3C` (`60`) | `COMM_SET_POS_SPD` | `[0x3C] [pos: int32] [spd: int32] [acc: int32]` (`len = 13`) | `pos = output_deg * 1000`, `spd = ERPM`, `acc = ERPM/s` |
| `0x40` (`64`) | `COMM_SET_POS_ORIGIN` | `[0x40] [0x01]` (`len = 2`) | Save current shaft position as permanent zero (`0.00°`) |
| `0x45` (`69`) | `COMM_GET_VALUES` | `[0x45]` (`len = 1`) | Request live telemetry frame |
| `0x47` (`71`) | `COMM_SET_CURRENT` | `[0x47] [current: int32]` (`len = 5`) | Set current (`0` sent twice after brake locks to de-energize coils) |

### Telemetry Reply Byte Offsets (`0x45 COMM_GET_VALUES`, `rxBuf[0] == 0x45`, `rxLen >= 58`)
* `payload[1..2]` (`int16 / 10.0`): Bus Voltage (`V`)
* `payload[5..8]` (`int32 / 100.0`): Motor Current (`A`)
* `payload[23..26]` (`int32`): Electrical Speed (`ERPM`)
* `payload[54..57]` (`IEEE-754 float`): Output Shaft Angle (`deg`)

---

## Motion Control State Machine & Timing

Both `ake90_ros2_2motor.ino` and `ake90_wifi_2motor.ino` protect power-off brakes using the same 4-state sequence (`IDLE → RELEASING → MOVING → ENGAGING → IDLE`):

1. **Release Brake:** Asserts brake GPIO `HIGH` and waits **`120 ms`** (`BRAKE_RELEASE_MS`; `ake90_ros2_2motor.ino` uses `10 ms` if the brake is already released via `B1`/`B2`) before sending motion commands.
2. **Closed-Loop Move (`MOVING`):** Sends `0x3C COMM_SET_POS_SPD` every **`50 ms`** (`CMD_PERIOD_MS`, `20 Hz`) and polls `0x45` every `100 ms` (ROS 2) / `150 ms` (Wi-Fi).
3. **Arrival & Brake Lock:** Completes when `|lastDeg - targetDeg| < 0.6°` AND `|erpm| < 35` (after `> 350 ms` move & fresh telemetry), or on timeout (`moveTimeMs() + 1.5s`). Drives brake GPIO **`LOW`**, waits **`120 ms`** (`BRAKE_ENGAGE_MS`), then sends `0x47` **zero current (`0 A`)** twice.

---

## Mode 1: Jetson Orin ROS 2 & Raw UART Bridge

### 1. Prepare Jetson Orin UART (First-Time Setup)
```bash
pip install pyserial
sudo usermod -aG dialout $USER                  # log out & back in after adding group
sudo systemctl disable --now nvgetty            # free UART from login console if needed
# If 40-pin UART is not enabled in device tree:
sudo /opt/nvidia/jetson-io/jetson-io.py
```

### 2. Run the ROS 2 Node
1. Flash [`ake90_ros2_2motor/ake90_ros2_2motor.ino`](ake90_ros2_2motor/ake90_ros2_2motor.ino) to Portenta H7 (M7 core).
2. Wire Hat Carrier `J6` Pins `14`/`16`/`15` to Jetson 40-pin header Pins `10`/`8`/`GND`.
3. Launch the bridge (`JetPack 6` uses `/dev/ttyTHS1`; `JetPack 5` uses `/dev/ttyTHS0`):
   ```bash
   source /opt/ros/$ROS_DISTRO/setup.bash
   python3 jetson_ros2_bridge/ake90_ros2_node.py --ros-args -p port:=/dev/ttyTHS1 -p baud:=115200
   ```

### ROS 2 Topics
| Direction | Topic | Message Type | Description |
| :--- | :--- | :--- | :--- |
| **Publish** (`20 Hz`) | `/ake90/joint_states` | `sensor_msgs/JointState` | `motor1`, `motor2` angle (`rad`), velocity (`rad/s`), current (`A`) |
| **Publish** (`20 Hz`) | `/ake90/motor1/angle_deg` | `std_msgs/Float32` | Motor 1 output angle (`deg`) |
| **Publish** (`20 Hz`) | `/ake90/motor2/angle_deg` | `std_msgs/Float32` | Motor 2 output angle (`deg`) |
| **Publish** (`20 Hz`) | `/ake90/motor1/brake_state` | `std_msgs/Bool` | `true` = locked/engaged, `false` = released |
| **Publish** (`20 Hz`) | `/ake90/motor2/brake_state` | `std_msgs/Bool` | `true` = locked/engaged, `false` = released |
| **Publish** (`20 Hz`) | `/ake90/status` | `std_msgs/String` | Raw JSON telemetry line |
| **Subscribe** | `/ake90/motor1/target_deg` | `std_msgs/Float32` | Move Motor 1 to angle (clamped `[-180°, +180°]`) |
| **Subscribe** | `/ake90/motor2/target_deg` | `std_msgs/Float32` | Move Motor 2 to angle (clamped `[-180°, +180°]`) |
| **Subscribe** | `/ake90/cmd_deg` | `std_msgs/Float32MultiArray` | `[deg1, deg2]` move both motors (clamped `[-180°, +180°]`) |
| **Subscribe** | `/ake90/motor1/brake` | `std_msgs/Bool` | Direct brake control (`true` = engage/lock, `false` = release) |
| **Subscribe** | `/ake90/motor2/brake` | `std_msgs/Bool` | Direct brake control (`true` = engage/lock, `false` = release) |
| **Subscribe** | `/ake90/speed_erpm` | `std_msgs/Int32` | Speed limit (`200..10000` ERPM) |
| **Subscribe** | `/ake90/accel_erpms` | `std_msgs/Int32` | Acceleration limit (`200..20000` ERPM/s) |
| **Subscribe** | `/ake90/set_zero` | `std_msgs/Int32` | Set permanent zero (`0` = both, `1` = M1, `2` = M2) |
| **Subscribe** | `/ake90/stop` | `std_msgs/Bool` | `true` = Emergency STOP ALL (engage brakes + zero current) |

### Non-ROS 2 Direct UART2 / USB ASCII Protocol (`115200` baud, `\n` or `\r` terminated)
Custom host applications (C++, Python, MATLAB, Raspberry Pi) can talk directly to `ake90_ros2_2motor.ino` over `Serial2Hat` or USB `Serial`:

* **Telemetry Stream (`20 Hz` JSON):**
  ```json
  {"m1":{"deg":0.00,"erpm":0,"v":49.2,"i":0.00,"brk":1,"st":0,"on":1},"m2":{"deg":0.00,"erpm":0,"v":49.2,"i":0.00,"brk":1,"st":0,"on":1}}
  ```
  *(Fields: `brk`: `1=locked, 0=released`; `st`: `0=IDLE, 1=RELEASING, 2=MOVING, 3=ENGAGING`; `on`: `1=online, 0=offline`)*
* **Host Commands:** `M1 <deg>`, `M2 <deg>`, `BOTH <d1> <d2>`, `R1 <delta>`, `R2 <delta>`, `B1 <0|1>`, `B2 <0|1>`, `V <erpm>`, `A <erpms>`, `Z0` / `Z1` / `Z2`, `S` / `S1` / `S2` (STOP), `PING` (`{"pong":1}`), `STATUS` (immediate JSON reply), `MON` (USB `1 Hz` telemetry toggle), `LOOP` (`J6 Pin 14<->16` loopback check).

### Example ROS 2 Commands
```bash
ros2 topic echo /ake90/status
ros2 topic pub --once /ake90/motor1/target_deg std_msgs/msg/Float32 "{data: 15.0}"
ros2 topic pub --once /ake90/motor2/brake std_msgs/msg/Bool "{data: false}"
ros2 topic pub --once /ake90/stop std_msgs/msg/Bool "{data: true}"
```

---

## Mode 2: Standalone Wi-Fi Web Control

1. Upload [`ake90_wifi_2motor/ake90_wifi_2motor.ino`](ake90_wifi_2motor/ake90_wifi_2motor.ino) to the **Portenta H7 (M7 core)**.
2. Connect to Wi-Fi SSID **`AKE90-Robot1`** (password: **`robot1234`** — change `AP_SSID`/`AP_PASS` before production deployment).
3. Open **`http://192.168.3.1/`** in a browser (also printed in Serial Monitor at `115200` baud; `±180°` angle limit, `Go to`, relative jog, `Set Zero`, `Speed`, `Accel`, and `STOP ALL`).
4. For step-by-step illustrated instructions, see [Web Server SOP (`docs/SOP_WEB_SERVER.md`)](docs/SOP_WEB_SERVER.md).

---

## Mode 3: Diagnostic Serial Sketches (`115200` USB Serial Monitor)

Use these unloaded first when verifying new wiring or troubleshooting hardware:

* **[`test_motor1_uart/test_motor1_uart.ino`](test_motor1_uart/test_motor1_uart.ino)** (M1 + M2 + Jetson UART2 test menu):
  * `1` / `3` / `9`: Probe M1 (`Serial1`), M2 (`Serial3`), or both at `921600`/`115200` (prints raw hex RX + parsed telemetry)
  * `2` / `4` / `t`: Hardware TX↔RX loopback checks for `Serial1` (`J5 Pin 32<->29`), `Serial3` (`J5 Pin 8<->10`), and `Serial2Hat` (`J6 Pin 14<->16`)
  * `j`: 10-second `Jetson <-> Portenta` `Serial2Hat` relay test (`Hello from UART2` @ `115200`)
  * `5`..`8`: Slow unloaded `+15°` / `0°` test moves on M1/M2; `b`/`c`: toggle Brakes 1/2; `s`: `STOP ALL`
* **[`test_motor2_uart/test_motor2_uart.ino`](test_motor2_uart/test_motor2_uart.ino)** (Dedicated Motor 2 tool):
  * `1` probe M2 (`Serial3`), `2` loopback `Serial3`, `3`/`4`/`5` move `+15°` / `0°` / `-15°`, `z` save permanent zero (`0x40`), `b` toggle Brake 2 (`PG_10`), `s` STOP M2.

---

## Software Motion & Angle Limitations

| Firmware / Node | Output Angle Limit | Out-of-Range Behavior | Speed Limit (Default) | Accel Limit (Default) | Motion Guards |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`ake90_ros2_2motor.ino`** + `ake90_ros2_node.py` | **`-180.0°` to `+180.0°`** (±0.5 turn) | **Clamped** to `[-180°, +180°]` (ROS node warns + firmware `startMove()`) | `200..10000` ERPM (`1200`) | `200..20000` ERPM/s (`2000`) | Requires `IDLE` state; `R1`/`R2` requires valid position (`posValid`) |
| **`ake90_wifi_2motor.ino`** | **`-180.0°` to `+180.0°`** (±0.5 turn) | **Rejected** (`"angle out of range"`, no motion) | `200..10000` ERPM (`1200`) | `200..20000` ERPM/s (`2000`) | Requires `IDLE` state; relative jog requires `posValid` |
| **`test_motor1_uart.ino`** / **`test_motor2_uart.ino`** | Fixed **`-15°`**, **`0°`**, **`+15°`** | Unloaded test presets only | `1200` ERPM fixed | `2000` ERPM/s fixed | Single-axis diagnostic testing |

* **Zero Origin Reference:** Software angle limits are evaluated relative to the saved permanent zero (`0x40`). Adjust `ANGLE_MIN_DEG` / `ANGLE_MAX_DEG` before flashing to match mechanical joint stops.

---

## Motor Calibration Procedure & Troubleshooting

### R-Link + CubeMarsTool V3 Calibration (`921600` Baud)
1. **Safety Pre-Check:** Disconnect mechanical load and **release or detach magnetic brakes** so the rotor spins freely. Do not cut `48V` motor power mid-calibration.
2. **Connect:** PC USB → **R-Link** → motor UART cable (`TX↔RX` crossed, `GND` connected). Open `CubeMarsTool`, select the R-Link COM port at **`921600` baud**, and click **Connect**.
3. **Encoder & Electrical Calibration** *(needed after firmware update, driver swap, or phase wire change)*:
   * **Servo Mode:** Switch to **Servo Mode** → System/Motor Settings → run **Measure R/L** → **Measure Lambda** → **Start Calibration** → click **Write / Update Parameters**.
   * **MIT Mode:** Switch to **MIT Mode** → **Debug** input → send `calibrate`, wait ~`30 s` for alignment & reboot (`Encoder Electrical Offset (rad)` printed).
4. **Save Zero (`0.00°`) & Test:** Position shaft at desired `0°` → click **Set Origin Here** (or trigger `0x40` via Web `Set Zero`, ROS `Z0/Z1/Z2`, or `test_motor2_uart.ino` key `z`). Verify resting current near `0 A` and test unloaded `+15° → 0°` before mounting load and brake.

### Common Troubleshooting
| Symptom | Root Cause | Resolution |
| :--- | :--- | :--- |
| `dfu-util exit status 74` on upload | Portenta not in bootloader DFU mode | **Double-tap RESET** on Portenta H7 (slow green LED pulse), select port, re-upload |
| Motor `offline` / `0 bytes` RX | Swapped TX/RX, wrong baud, or unpowered 48V rail | Run `test_motor1_uart.ino` loopback (`2`/`4`); swap TX/RX; verify `921600` baud & common GND |
| Jetson UART `TX2`/`RX2` silent | Using built-in `Serial2`, wrong `/dev/ttyTHS*`, or `nvgetty` active | Ensure `Serial2Hat(PG_14, PG_9, NC, NC)` is used; check `loopback` (`t`), `dialout` group & `nvgetty` disabled |
| Brake never releases | `LOW` boot state, missing `24V`, or missing pulldown | Verify `24V` coil supply, `IRF520` `10 kΩ` gate pulldown, and toggle with key `b`/`c` in `test_motor1_uart.ino` |

---

## Credit & Author

* **Author:** Mohd Fadli
* **Email:** `paliezas@gmail.com`
* **GitHub:** [zackpuse/AKE90-8-cubemars](https://github.com/zackpuse/AKE90-8-cubemars)

## License & Copyright

Copyright (c) 2026 **Mohd Fadli** (`paliezas@gmail.com`).  
This project is licensed under the [MIT License](LICENSE).
