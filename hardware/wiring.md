# Wiring & Power Architecture — GPS Tracker (T03 v26)

## 1. Power Distribution

The power path is split to keep SIM800C 2A RF transmit bursts isolated from the ESP32 and GPS rail while keeping a **single common GND** across all modules.

```text
Vehicle 12V ──► [ MP2315 Buck (12V→5V) ] ──► [ 1A Charger / Boost Module ]
                                                │            │
                                                │            └──► 5V Rail ──► ESP32-WROOM-32 + NEO-6M
                                                │
                                                └──► 1000 mAh Li-ion Battery
                                                         │
                                                         ├──► 2200 µF Cap (short, thick leads)
                                                         └──► SIM800C VCC
```

- **Common Ground:** Tie `GND` of MP2315, charger/boost module, `1000 mAh` battery, `2200 µF` capacitor, SIM800C, ESP32, and NEO-6M together.
- **RF Stability:** Keep the leads from the `2200 µF` capacitor to the SIM800C `VCC`/`GND` pins as short and thick as possible.
- **Bench Safety Rule:** When connecting a PC via USB to the ESP32 DevKit, **disconnect** the external `5V` feed from the charger/boost module so the two `5V` rails never fight each other.

## 2. Signal Connections (ESP32-WROOM-32 DevKit)

| Peripheral | Peripheral Pin | ESP32 Pin | Interface / Notes |
| :--- | :--- | :--- | :--- |
| **SIM800C** | TX | `GPIO16` | UART2 RX (`9600` baud) |
| **SIM800C** | RX | `GPIO17` | UART2 TX (`9600` baud) |
| **SIM800C** | PWRKEY | `GPIO23` | Active LOW `1.3 s` power-on/revive pulse |
| **NEO-6M GPS** | TX | `GPIO4` | UART1 RX (`9600` baud, via `30 cm` harness) |
| **NEO-6M GPS** | RX | `GPIO33` | Dummy TX — **leave unconnected** |
| **Status LED** | Anode (onboard) | `GPIO2` | 500 ms blink = alive, 3 s pulse = standby, frozen = hung |

## 3. Mechanical & RF Layout Notes

- The ESP32, SIM800C, power modules, and `1000 mAh` backup battery are enclosed inside a **vibration-resistant pack** suitable for vehicle installation.
- The **NEO-6M GPS module and antenna** are routed out via a **3-wire ~`30 cm` harness** (`VCC`, `GND`, `TX → GPIO4`) to separate GPS reception from GSM RF radiation and make antenna placement easier.
- Protect the `30 cm` harness against abrasion at the enclosure exit and mount the GPS antenna facing the sky away from thick metal shielding.
