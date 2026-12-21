# GPS Tracker — ESP32-WROOM-32 + SIM800C + NEO-6M (T03 v26)

Vehicle GPS tracker built on the **ESP32-WROOM-32 DevKit**, **SIM800C** GSM/GPRS modem, and **u-blox NEO-6M** GPS module. Designed for real-world automotive reliability with SMS-based remote diagnostics, independent backup battery power for the modem, anti-spam protection, NVS-persisted configuration, and vibration-resistant packaging.

## Key Features

- **Remote Diagnostics via SMS:** Instant status reports including GSM signal strength (`CSQ`), network registration, uptime, boot/reset counter (`bootCnt`), reset reason, freeze statistics, heap usage, instant battery voltage (`AT+CBC`), internal chip temperature, GPS fix coordinates, and satellite count.
- **Remote Recovery Commands:** Independently restart the ESP32 MCU (`res`) or perform a hard reset of the SIM800C modem (`rem` via `AT+CFUN=1,1`) without losing the active GPS session.
- **Dying-Battery & Standby Protocol:** Sends a single critical alert SMS with the last known location when the battery drops below `3350 mV`, then enters low-activity `STANDBY` mode until voltage recovers (`>= 3600 mV`).
- **Anti-Spam & Event Reporter:** Buffers state transitions (network lost/restored, weak signal, GPS fix lost/acquired, stalls, high temperature) and flushes them in compact SMS bursts with rate limiting (`>= 45 s`), retry caps, and backoff timers.
- **Persistent Settings (NVS):** Heartbeat interval (`hb0`–`hb120`) and SMS confirmation window (`wait20`–`wait240`) survive both software resets and power cuts.
- **Watchdog & Freeze Detector:** Monitors task stalls and logs phase tags into RTC memory so unexpected resets report their exact cause after a safe `120 s` RF-quiet boot delay.
- **RF-Isolated Mechanical Design:** Main board, power electronics, and `1000 mAh` backup battery are housed in a vibration-resistant enclosure. The **NEO-6M** module and antenna are mounted remotely via a ~`30 cm` 3-wire harness to minimize GSM RF interference.

## Hardware & Power Architecture

| Subsystem | Component / Specification |
| :--- | :--- |
| **MCU** | ESP32-WROOM-32 DevKit (Classic ESP32) |
| **GSM Modem** | SIM800C (UART2, `9600` baud) |
| **GPS Module** | u-blox NEO-6M + external antenna (~`30 cm` remote harness, UART1, `9600` baud) |
| **Main Input Power** | `MP2315` DC-DC Buck (`12V` vehicle → `5V`) feeding the 1A charger/boost module |
| **Backup Battery** | `1000 mAh` Li-ion/LiPo for emergency tracking if vehicle power is cut |
| **SIM800C Power** | Directly from the backup battery + `2200 µF` decoupling capacitor (isolated from main 5V rail, common `GND`) |
| **Onboard Indicator** | `GPIO2` LED (500 ms blink = alive, 3 s slow pulse = standby, frozen = hung) |

### Pinout Summary (ESP32-WROOM-32)

| Peripheral | Signal | ESP32 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **SIM800C** | Modem TX → ESP RX | `GPIO16` | UART2 RX (`9600` baud) |
| **SIM800C** | ESP TX → Modem RX | `GPIO17` | UART2 TX (`9600` baud) |
| **SIM800C** | PWRKEY | `GPIO23` | Active LOW `1.3 s` pulse |
| **NEO-6M GPS** | GPS TX → ESP RX | `GPIO4` | UART1 RX (`9600` baud) |
| **NEO-6M GPS** | ESP TX (Dummy) | `GPIO33` | Leave unconnected |
| **Status LED** | Onboard LED | `GPIO2` | Alive / Standby indicator |

> **Power Safety Rule (Bench Debugging):** When connecting the ESP32 to a PC via USB for flashing or serial monitoring, do **not** feed `5V` from the external booster/buck at the same time.

## SMS Commands (Owner Number Only)

| Command | Description |
| :--- | :--- |
| `Loc` / `pos` / `where` | Returns a Google Maps link with current coordinates (or GPS diagnostic status if no fix) |
| `Status` | Full system report (signal, registration, uptime, boot #, reset reason, freeze count, battery mV, temp, GPS fix & satellites) |
| `Ping` | Replies `Pong` to confirm link health |
| `res` | Restarts the ESP32 MCU (sends reply SMS first; RTC counters preserved) |
| `rem` | Resets only the SIM800C modem (`AT+CFUN=1,1`) while keeping the MCU & GPS running |
| `cfg` | Displays current NVS-stored configuration |
| `hb0` .. `hb120` | Sets heartbeat SMS interval in minutes (`0` = off, default = `5`) |
| `wait20` .. `wait240` | Sets SMS `+CMGS` confirmation timeout in seconds (default = `60`, plus `15 s` grace) |
| `rep0` / `rep1` | Disables / enables automatic event-report SMS alerts |

## Deployment Checklist

1. Set `MY_PHONE` in `firmware/gps_tracker_t03_v26/T03_SIM_SMS_v26_wroom.ino` to your owner mobile number.
2. Verify `#define USB_CONSOLE 0` and `#define WATCHDOG 1` before flashing the final vehicle build.
3. Board selection in Arduino IDE: **ESP32 Dev Module** (`115200` baud monitor for bench mode).
4. Confirm common `GND` between the battery, `2200 µF` capacitor, SIM800C, and ESP32.
5. Route the `30 cm` NEO-6M harness away from sharp edges and place the GPS antenna facing the sky, separated from the GSM antenna.

## License

MIT License
