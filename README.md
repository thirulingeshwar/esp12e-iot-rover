# ESP-12E 4WD IoT Rover

Internet-connected 4WD rover powered by an **ESP-12E (NodeMCU)** and **two L293D motor drivers**, controlled in real time from a **GitHub Pages** website via **MQTT over Secure WebSockets**.

- **Live Control Website (GitHub Pages):** https://thirulingeshwar.github.io/esp12e-iot-rover/
- **ESP-12E Firmware:** [`esp12e_rover/esp12e_rover.ino`](esp12e_rover/esp12e_rover.ino)

> All **input commands** (directions, curves, spin, mecanum strafe, E-Stop, motor tests, calibration config) and **output telemetry** (live wheel directions, all 8 pin HIGH/LOW states, analog `A0` input, Wi-Fi RSSI, IP, SSID, uptime, free heap, RTT latency, logs) are shared in real time through the website.

---

## Components

- 1x ESP-12E / NodeMCU v2 or v3 (ESP8266)
- 2x L293D Dual H-Bridge Motor Driver IC / module
- 4x DC Gear Motors (chassis + wheels)
- External motor battery pack (6V–9V / 2S Li-ion recommended)
- Jumper wires

---

## Exact Pin Connections

| Driver | L293D Pin | NodeMCU Pin | ESP8266 GPIO | Motor Role | Boot / Hardware Note |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **L293D (Front)** | IN1 | **D8** | GPIO15 | Front-Left (+) | Must stay **LOW** at boot (built-in pull-down) |
| **L293D (Front)** | IN2 | **D7** | GPIO13 | Front-Left (−) | Safe GPIO |
| **L293D (Front)** | IN3 | **D6** | GPIO12 | Front-Right (+) | Safe GPIO |
| **L293D (Front)** | IN4 | **D5** | GPIO14 | Front-Right (−) | Safe GPIO |
| **L293D (Back)** | IN1 | **D3** | GPIO0 | Rear-Left (+) | Boot/FLASH pin — must stay **HIGH** at boot |
| **L293D (Back)** | IN2 | **D2** | GPIO4 | Rear-Left (−) | Safe GPIO |
| **L293D (Back)** | IN3 | **D1** | GPIO5 | Rear-Right (+) | Safe GPIO |
| **L293D (Back)** | IN4 | **D0** | GPIO16 | Rear-Right (−) | No PWM (`digitalWrite` HIGH/LOW only) |

### Power & Enable Wiring (BOTH L293D Chips)

- **EN1,2 (pin 1)** and **EN3,4 (pin 9)** → connect to **5V** (always enabled).
- **VCC1 (pin 16)** → connect to **5V** logic supply.
- **VCC2 (pin 8)** → connect to **external motor battery (+) (6V–9V)**. Do *not* power 4 DC motors from ESP-12E 3.3V/USB.
- **GND (pins 4, 5, 12, 13)** → connect **all GNDs together** (Battery `−`, both L293D GNDs, and ESP-12E `GND`).

### Important Boot-Pin Tips

1. If Arduino IDE fails to upload or the ESP-12E won't boot after power-on, temporarily unplug the **D3 (GPIO0)** jumper wire while uploading, then reconnect it.
2. Never add an external pull-up resistor to **D8 (GPIO15)**.
3. The firmware uses pure `digitalWrite()` (no PWM), so **D0 (GPIO16)** works cleanly.

---

## Arduino IDE Setup & Upload

1. Open [`esp12e_rover/esp12e_rover.ino`](esp12e_rover/esp12e_rover.ino) in Arduino IDE.
2. Install the ESP8266 board package (if not already installed):
   - *File → Preferences → Additional Boards Manager URLs:* `https://arduino.esp8266.com/stable/package_esp8266com_index.json`
   - *Tools → Board → Boards Manager →* install **esp8266 by ESP8266 Community**.
3. Install the **one** required library:
   - *Sketch → Include Library → Manage Libraries →* install **PubSubClient** by Nick O'Leary.
   - *(No `ArduinoJson` library needed!)*
4. Edit lines at the top of `esp12e_rover.ino`:
   ```cpp
   const char* WIFI_SSID     = "YOUR_WIFI_NAME";      // 2.4 GHz only
   const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
   const char* ROVER_ID      = "rover-7e4a9b2c";      // Change to your own ID for privacy
   ```
5. Select **Tools → Board → NodeMCU 1.0 (ESP-12E Module)** and upload at `115200`.
6. Open **Serial Monitor (`115200 baud`)** to verify Wi-Fi + MQTT connection!
   - You can also test motors over USB Serial even without Wi-Fi by typing `f`, `b`, `l`, `r`, `fl`, `fr`, `bl`, `br`, `sl`, `sr`, `s`, or `status`.

---

## MQTT Topic Reference

Both the ESP-12E (`broker.emqx.io:1883` TCP) and the GitHub Pages site (`wss://broker.emqx.io:8084/mqtt` Secure WebSockets) communicate using the same `ROVER_ID`:

| Topic | Direction | Purpose |
| :--- | :--- | :--- |
| `iot-rover/<ROVER_ID>/cmd` | Website → ESP-12E | Drive commands (`forward`, `backward`, `left`, `right`, `forward_left`, `forward_right`, `backward_left`, `backward_right`, `strafe_left`, `strafe_right`, `stop`, `estop`, `clear_estop`, `test_*`, `ping`, `status`) |
| `iot-rover/<ROVER_ID>/config` | Website → ESP-12E | Live motor polarity invert flags, failsafe timeout, telemetry interval, remote reboot |
| `iot-rover/<ROVER_ID>/telemetry` | ESP-12E → Website | Full JSON state: motors, all 8 pin levels, `A0` ADC, RSSI, IP, SSID, heap, uptime, sequence echo for RTT |
| `iot-rover/<ROVER_ID>/status` | ESP-12E → Website | Retained online/offline presence via MQTT Last Will & Testament (LWT) |
| `iot-rover/<ROVER_ID>/event` | ESP-12E → Website | Timestamped firmware event logs |

> **Tip:** If you change `ROVER_ID` in the firmware, click the **⚙ Settings** button on the website and enter the exact same ID (or open `https://thirulingeshwar.github.io/esp12e-iot-rover/?id=YOUR_ID`).

---

## Dashboard Features

- **All-Direction Drive Pad:** Forward, Reverse, Spin Left/Right, 4 diagonal curves, Strafe Left/Right (for mecanum wheels), Stop, and Emergency Stop (**E-STOP**).
- **Touch + Keyboard Support:** Hold buttons on mobile, or drive with `W/A/S/D`, Arrow keys, `Q/E` (strafe), and `Space` (stop).
- **Hold vs. Latch Modes:** *Hold* automatically stops the rover on release or if connection drops (dead-man failsafe); *Latch* stays driving until stopped.
- **Timed Pulse Mode:** Safe `0.5s`, `1s`, or `2s` steps for indoor testing.
- **Live Calibration (No Re-flash):** Test each wheel individually (`FL`, `FR`, `RL`, `RR`) and flip polarity switches live if any wheel spins backward.
- **Live Data Sharing & Logs:** Raw JSON command sender, live telemetry viewer, and filterable packet log with CSV/JSON export.
- **Demo Mode:** Try the full dashboard immediately before powering up your hardware.

---

## Troubleshooting

- **One wheel spins backward:** Open the **Motor Test & Calibration** tab, flip that wheel's *Invert* switch, and click **Apply Config to Rover**.
- **Rover shows Offline:** Check Serial Monitor at `115200` baud. Confirm 2.4 GHz Wi-Fi credentials and that `ROVER_ID` matches on both the `.ino` and the website.
- **ESP-12E resets when motors start:** Use a separate 6V–9V battery for `VCC2` with a shared `GND` instead of powering motors from the ESP-12E USB port.
