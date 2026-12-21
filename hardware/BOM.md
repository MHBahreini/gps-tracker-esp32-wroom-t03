# Bill of Materials — GPS Tracker (T03 v26, ESP32-WROOM-32)

| # | Category | Component / Specification | Qty | Role / Notes |
| :-: | :--- | :--- | :-: | :--- |
| 1 | MCU | ESP32-WROOM-32 DevKit (Classic ESP32) | 1 | Main controller, UART1 (GPS) + UART2 (SIM800C) + USB-UART0 |
| 2 | GSM Modem | SIM800C module (9600 baud) | 1 | SMS telemetry, remote commands, `AT+CBC` battery voltage |
| 3 | GPS Module | u-blox NEO-6M + external ceramic antenna | 1 | NMEA position (`9600` baud), mounted remotely via ~`30 cm` harness |
| 4 | Input Buck | MP2315 DC-DC step-down (`12V` → `5V`) | 1 | Primary vehicle `12V` front-end feeding the charger/boost stage |
| 5 | Charger/Boost | 1A Li-ion charger + `5V` boost module | 1 | Charges backup cell & supplies main `5V` rail |
| 6 | Backup Battery | `1000 mAh` Li-ion / LiPo (`3.7V` nominal) | 1 | Emergency power if vehicle battery is cut; directly feeds SIM800C |
| 7 | Decoupling Cap | `2200 µF` electrolytic capacitor (low-ESR) | 1 | Mounted directly at SIM800C `VCC/GND` for ~2A RF TX peaks |
| 8 | Antenna Harness | 3-wire cable (~`30 cm`) | 1 | Remote NEO-6M connection (keeps GPS away from GSM RF radiation) |
| 9 | Enclosure | Vibration-resistant pack/case | 1 | Houses main board, power stages, and backup battery securely |
| 10 | SIM Card | Active Micro/Standard SIM (2G GSM) | 1 | SMS-enabled, PIN lock disabled |
