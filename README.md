# True Presence Smart Lighting System (EMBDSYS - Group 6)

A dual-microcontroller embedded and IoT zone lighting controller designed to prevent false shutoffs during stationary human occupancy while maintaining deterministic real-time local autonomy.

## Group 6 Members & Roles
* **Duran, Vian Gavrylle** – Gateway Firmware Lead
* **Galido, Franz Aldine** – Sensing & Hardware Lead
* **Jarin, Gabriel Jerrod** – IoT & Integration Lead
* **Prieto, Mark Gerald** – Node Firmware & Local Interface Lead

---

## System Overview & Architecture
The system separates deterministic real-time sensing/actuation from non-blocking network telemetry across two microcontrollers:

1. **Edge Real-Time Controller (`uno_fsm.ino` on Arduino Uno R3):**
   * **Deterministic Sampling (`R4`):** Hardware `Timer1` CTC interrupt (`OCR1A = 12499`, prescaler `64`) triggers sensor acquisition at an exact **`20 Hz` (`50,000 µs`)** rate with live microsecond jitter tracking (`DT_US`, `JIT_US`).
   * **Multi-Modal Sensing & Conditioning (`R2`, `R3`):** Reads analog ambient light (`LDR` on `A0`), analog zone temperature (`A1`), digital door (`D10`) and hardware fault (`D11`) switches, and active $\text{I}^2\text{C}$ bus status (`PCF8574` @ `0x27`). Applies an 8-sample moving-average filter (`FILTER_WIN = 8`) and ADC rail checks.
   * **Closed-Loop Hysteresis & 4-State FSM (`R6`, `R8`):** Operates across `IDLE`, `OCCUPIED`, `OVERRIDE`, and `FAULT` states. Drives an active-LOW `5 V` opto-isolated relay (`D12`) for low-voltage `12 V` DC lighting using a `1.0 °C` thermal deadband, `45% / 50%` ambient light hysteresis, and a `3.0 s` exit grace timer.
   * **Local HMI (`R7`):** `16x2` $\text{I}^2\text{C}$ LCD (`250 ms` refresh) and `4x4` matrix keypad for local threshold editing (`24–36 °C`), manual override, and fault testing.

2. **IoT Gateway (`esp32_gateway.ino` on ESP32-S3 DevKit):**
   * **FreeRTOS Concurrency (`R5`):** Runs three pinned FreeRTOS tasks (`taskUartRx`, `taskControlDispatch` on Core 1; `taskMqttComms` on Core 0) synchronized via `dataMutex` (`SemaphoreHandle_t`) and `cmdQueue` (`8 × 32` bytes).
   * **MQTT & Node-RED Dashboard (`R9`, `R10`, `R12`):** Publishes JSON telemetry every `2,000 ms` (`vTaskDelayUntil`) to an authenticated Aedes MQTT broker (`group6/lighting/telemetry`) and subscribes to range-checked dashboard setpoint commands (`group6/lighting/setpoint`).

> **Integration & Fail-Safe Note (`R11`):** While the Arduino Uno edge controller, ESP32-S3 MQTT broker pipeline, and Node-RED dashboard UI were individually verified, cross-board breadboard UART propagation between `A2/A3` (`5 V`) and `GPIO 18/8` (`3.3 V` via `1kΩ/2kΩ` divider) experienced physical signal attenuation during integration. Per Requirement `R11` (Graceful Degradation), the Arduino Uno continues executing full autonomous `20 Hz` closed-loop control and local HMI operation offline.

---

## Hardware Pin Mapping

| Board | Pin / Bus | Connected Component | Signal / Notes |
| :--- | :--- | :--- | :--- |
| **Arduino Uno** | `A0` | LDR Light Sensor Module | Analog Input (`0–1000 lux`, `0–100%`) |
| **Arduino Uno** | `A1` | Analog Temperature Sensor | Analog Input (`15.0–45.0 °C`) |
| **Arduino Uno** | `A2` | ESP32-S3 `GPIO 8` (`TX`) | `SoftwareSerial` RX (`9600` baud) |
| **Arduino Uno** | `A3` | `1kΩ / 2kΩ` Divider $\rightarrow$ `GPIO 18` | `SoftwareSerial` TX (`5 V` $\rightarrow$ `3.3 V` stepped down) |
| **Arduino Uno** | `D2–D5` | 4x4 Matrix Keypad Columns | Digital Input (`INPUT_PULLUP`) |
| **Arduino Uno** | `D6–D9` | 4x4 Matrix Keypad Rows | Digital Output |
| **Arduino Uno** | `D10` | Door Reed / Toggle Switch (`SW1`) | Digital Input (`HIGH` = Door Open) |
| **Arduino Uno** | `D11` | Hardware Fault Switch (`SW2`) | Digital Input (`HIGH` = Trigger `SNS_SW` Fault) |
| **Arduino Uno** | `D12` | `5 V` Opto-Isolated Relay (`IN`) | Digital Output (Active-LOW, switches `12 V` DC LED load) |
| **Arduino Uno** | `D13` | Status / Fault LED | Blinks at `150 ms` interval in `STATE_FAULT` |
| **Arduino Uno** | `A4` / `A5` | `16x2` LCD (`PCF8574` @ `0x27`) | $\text{I}^2\text{C}$ `SDA` / `SCL` (`100 kHz`) |
| **ESP32-S3** | `GPIO 18` | `1kΩ / 2kΩ` Divider Midpoint | `Serial1` RX (`3.3 V` logic) |
| **ESP32-S3** | `GPIO 8` | Arduino Uno `A2` | `Serial1` TX (`3.3 V` logic) |
| **ESP32-S3** | Internal | On-Chip Temperature Sensor | Read via `temperatureRead()` (`gw_temp_c`) |

---

## Local Keypad & Serial Controls

* **`*` (Asterisk):** Enter Temperature Threshold Edit Mode (`24–36 °C`). Type two digits (`0–9`), then press **`A`** to save or **`C`** to cancel.
* **`#` (Pound):** Toggle Manual Lighting Override (`IDLE` $\leftrightarrow$ `OVERRIDE`).
* **`B`:** Toggle simulated actuator fault (`ACT_RLY`) for fail-safe testing (`R11`).
* **`C`:** Clear active simulated actuator fault and return to `IDLE`.

---

## UART & MQTT Protocol Reference

### UART Frame Format (`9600` Baud)
* **Uno $\rightarrow$ ESP32-S3 Telemetry:**
  ```text
  STATE:IDLE,TEMP:29.2,LUX:715,LPCT:72,TH:28.0,DOOR:0,RLY:0,DT_US:50000,JIT_US:0,FLT:NONE
  ```
* **ESP32-S3 $\rightarrow$ Uno Commands:**
  `SET_T:<24.0..36.0>`, `OVR_ON`, `OVR_OFF`, `ACT_FAULT`, `CLR_FAULT`

### MQTT Topic Table

| Topic | Direction | Interval / Trigger | Payload Format |
| :--- | :--- | :--- | :--- |
| `group6/lighting/telemetry` | Gateway $\rightarrow$ Broker | Periodic (`2,000 ms`) | JSON (`state`, `temp_c`, `lux`, `light_pct`, `threshold_c`, `door`, `relay`, `gw_temp_c`, `period_us`, `jitter_us`, `fault`) |
| `group6/lighting/alert` | Gateway $\rightarrow$ Broker | Event (`FAULT` or over-temp) | Fault code string (`SNS_SW`, `I2C_BUS`, `ADC_RNG`, `ACT_RLY`, `ACT_PIN`) |
| `group6/lighting/setpoint` | Dashboard $\rightarrow$ Gateway | On slider change | Float string (`24.0`–`36.0`) |
| `group6/lighting/cmd` | Dashboard $\rightarrow$ Gateway | On button click | `OVR_ON`, `OVR_OFF`, `ACT_FAULT`, `CLR_FAULT` |

---

## Setup & Security Instructions (`R12`)

1. **Credentials Protection:** Copy `secrets.example.h` to `secrets.h` inside the `esp32_gateway/` folder and enter your local Wi-Fi and MQTT broker credentials. `secrets.h` is listed in `.gitignore` so credentials are never committed to version control.
2. **Arduino Uno Firmware:** Open `uno_fsm/uno_fsm.ino` in Arduino IDE (`v2.3.11+`), install `LiquidCrystal_I2C` and `Keypad` libraries, select **Arduino Uno**, and upload (`115200` baud Serial Monitor).
3. **ESP32-S3 Gateway Firmware:** Open `esp32_gateway/esp32_gateway.ino`, install `PubSubClient`, select **ESP32S3 Dev Module**, and upload (`115200` baud Serial Monitor).
4. **Node-RED Dashboard:** Import `nodered/flows.json` into Node-RED (`http://127.0.0.1:1880`), configure the Aedes MQTT broker credentials, deploy, and open `http://127.0.0.1:1880/ui`.