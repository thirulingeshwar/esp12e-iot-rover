# ESP-12E 2WD IoT Rover

Internet-connected 2-wheel differential-drive rover powered by an **ESP-12E (NodeMCU)** and **one L293D motor driver**, controlled in real time from a **GitHub Pages** website via **MQTT over Secure WebSockets**.

- **Live Control Website (GitHub Pages):** https://thirulingeshwar.github.io/esp12e-iot-rover/
- **ESP-12E Firmware (v2.0.0):** [`esp12e_rover/esp12e_rover.ino`](esp12e_rover/esp12e_rover.ino)

> All **input commands** (forward, reverse, spin L/R, diagonal turns, E-Stop, individual motor tests, calibration config) and **output telemetry** (live wheel directions, `D8–D5` pin HIGH/LOW states, analog `A0` input, Wi-Fi RSSI, IP, SSID, uptime, free heap, RTT latency, logs) are shared in real time through the website.

---

## Components

- 1x ESP-12E / NodeMCU v2 or v3 (ESP8266)
- 1x L293D Dual H-Bridge Motor Driver IC / module
- 2x DC Gear Motors (Left & Right) + 1x free-spinning caster wheel
- External motor battery pack (6V–9V / 2S Li-ion recommended)
- Jumper wires

---

## Exact Pin Connections (Single L293D)

| L293D Pin | NodeMCU Pin | ESP8266 GPIO | Motor Role | Note |
| :--- | :--- | :--- | :--- | :--- |
| IN1 | **D8** | GPIO15 | Left Motor (+) | Must stay **LOW** at boot (built-in pull-down) |
| IN2 | **D7** | GPIO13 | Left Motor (−) | Safe GPIO |
| IN3 | **D6** | GPIO12 | Right Motor (+) | Safe GPIO |
| IN4 | **D5** | GPIO14 | Right Motor (−) | Safe GPIO |

> **Bonus of 2WD:** `D3 (GPIO0)`, `D2 (GPIO4)`, `D1 (GPIO5)`, `D0 (GPIO16)`, and `D4 (GPIO2)` are now **completely free** for ultrasonic/IR sensors or a servo — and uploading code is much smoother because `D3` is no longer wired to a motor driver!

### Power & Enable Wiring

- **EN1,2 (pin 1)** and **EN3,4 (pin 9)** → connect to **5V** (always enabled).
- **VCC1 (pin 16)** → connect to **5V** logic supply.
- **VCC2 (pin 8)** → connect to **external motor battery (+) (6V–9V)**. Do *not* power DC motors from ESP-12E 3.3V/USB.
- **GND (pins 4, 5, 12, 13)** → connect **all GNDs together** (Battery `−`, L293D GND, and ESP-12E `GND`).

---

## Arduino IDE Setup & Upload

1. Open [`esp12e_rover/esp12e_rover.ino`](esp12e_rover/esp12e_rover.ino) in Arduino IDE.
2. Install the ESP8266 board package (if not already installed):
   - *File → Preferences → Additional Boards Manager URLs:* `https://arduino.esp8266.com/stable/package_esp8266com_index.json`
   - *Tools → Board → Boards Manager →* install **esp8266 by ESP8266 Community**.
3. Install the **one** required library:
   - *Sketch → Include Library → Manage Libraries →* install **PubSubClient** by Nick O'Leary.
4. Set your 2.4 GHz Wi-Fi credentials in either:
   - `esp12e_rover/secrets.h` *(recommended — gitignored so your password stays private)*:
     ```cpp
     #pragma once
     #define WIFI_SSID_SECRET     "YOUR_WIFI_NAME"
     #define WIFI_PASSWORD_SECRET "YOUR_WIFI_PASSWORD"
     ```
   - Or directly in `esp12e_rover/esp12e_rover.ino` if not using `secrets.h`.
5. Select **Tools → Board → NodeMCU 1.0 (ESP-12E Module)** and upload at `115200`.
6. Open **Serial Monitor (`115200 baud`)** to see Wi-Fi status, nearby 2.4 GHz scan (if needed), and MQTT connection status.
   - Offline Serial motor test commands: `f`, `b`, `l`, `r`, `fl`, `fr`, `bl`, `br`, `s`, `estop`, `clear_estop`, `status`.

---

## MQTT Topic Reference

Both the ESP-12E (`broker.emqx.io:1883` TCP) and the GitHub Pages site (`wss://broker.emqx.io:8084/mqtt` Secure WebSockets) communicate using the same `ROVER_ID`:

| Topic | Direction | Purpose |
| :--- | :--- | :--- |
| `iot-rover/<ROVER_ID>/cmd` | Website → ESP-12E | Drive commands (`forward`, `backward`, `left`, `right`, `forward_left`, `forward_right`, `backward_left`, `backward_right`, `stop`, `estop`, `clear_estop`, `test_l_*`, `test_r_*`, `ping`, `status`) |
| `iot-rover/<ROVER_ID>/config` | Website → ESP-12E | Live motor polarity invert flags (`invert_l`, `invert_r`), failsafe timeout, telemetry interval, remote reboot |
| `iot-rover/<ROVER_ID>/telemetry` | ESP-12E → Website | Full JSON state: `wheels: 2`, motors (`l`, `r`), pins (`D8–D5`), `A0` ADC, RSSI, IP, SSID, heap, uptime, sequence echo for RTT |
| `iot-rover/<ROVER_ID>/status` | ESP-12E → Website | Retained online/offline presence via MQTT Last Will & Testament (LWT) |
| `iot-rover/<ROVER_ID>/event` | ESP-12E → Website | Timestamped firmware event logs |

> **Tip:** Open the **Motor Test & Calibration** tab on the website to test **Left** and **Right** motors for 1 second and flip their polarity switches live if either wheel spins backward on Forward.
