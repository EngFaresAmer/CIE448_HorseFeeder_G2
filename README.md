# Automated Horse-Feeding Edge Node (`feeder_01`) — CIE 448 Milestone G2

A closed-loop automated horse-feeding prototype built on an **STM32F401CCU6 (Black Pill)** edge node with a **10 kg strain-gauge load cell (HX711)**, **MG996R servo feed gate**, **hardware E-Stop interrupt**, and a bidirectional **Node-RED** operator dashboard.

---

## Repository Contents
* `main.c` — STM32F401 HAL firmware (HX711 driver, `200.0 g` portion cutoff, `EXTI0` safety latch, and `115200 baud` JSON/command UART handler).
* `flows.json` — Exported Node-RED flow providing live telemetry gauges/readouts and remote control buttons (`F`, `S`, `T`, `R`).

---

## Hardware Wiring & Pinout

| Subsystem | Component | STM32F401 Pin | Configuration / Notes |
| :--- | :--- | :--- | :--- |
| **Weight Sensor** | HX711 `DT` / `SCK` (10 kg Load Cell) | `PB12` / `PB13` | `PB12` input with pull-up; `calibration_factor = 210.0f` |
| **Feed Gate** | MG996R Servo Signal | `PA6` (`TIM3_CH1`) | 50 Hz PWM (`1000 µs` = CLOSED, `1500 µs` = OPEN) |
| **Safety Interlock** | Hardware E-Stop Button | `PB0` (`EXTI0`) | Hardware external interrupt; locks gate immediately |
| **USB-UART Bridge** | CP2102 `RXD` / `TXD` | `PA9` (TX) / `PB7` (RX) | `115200 baud, 8N1` (`USART1_RX` remapped to `PB7`) |

---

## Setup & Run Instructions

### 1. STM32 Firmware (`main.c`)
1. Open **STM32CubeIDE** and create or open an STM32F401CCU6 project configured at an **84 MHz** system clock.
2. Configure `TIM3_CH1` (`PA6`), `USART1` (`PA9` TX, `PB7` RX at `115200 baud`), `PB0` (`GPIO_EXTI0`), `PB12` (Input Pull-Up), and `PB13` (Output).
3. Replace `Core/Src/main.c` with the `main.c` file from this repository, build the project, and flash it via ST-Link.

### 2. Node-RED Dashboard (`flows.json`)
1. Close PuTTY or any other serial terminal so the CP2102 `COM` port is available.
2. Start Node-RED (`node-red`) and open `http://127.0.0.1:1880` in your browser.
3. Install `node-red-node-serialport` and `node-red-dashboard` via **Menu (`≡`) -> Manage palette**.
4. Import `flows.json` via **Menu (`≡`) -> Import**, confirm the serial node matches your CP2102 `COM` port (`115200 baud`), and click **Deploy**.
5. Open the live operator dashboard at **`http://127.0.0.1:1880/ui`**.

---

## Interface & Data Contract

* **Uplink (`feeder_01` -> Node-RED, every `250 ms` + event triggers):**
  ```json
  {"device_id":"feeder_01","uptime_ms":2574464,"weight_g":201.4,"target_g":200,"gate":"CLOSED","estop":0,"trigger":"TARGET_REACHED"}
