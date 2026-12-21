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
