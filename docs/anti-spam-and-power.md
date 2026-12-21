# Diagnostics, Anti-Spam & Power Behavior — T03 v26

This document describes the operational logic behind the **GPS Tracker (T03 v26)** on **ESP32-WROOM-32**, **SIM800C**, and **NEO-6M**, complementing `README.md`, `hardware/BOM.md`, and `hardware/wiring.md`.

## 1. Remote Diagnostics & Recovery

The tracker is designed so vehicle health can be audited remotely by SMS without opening the enclosure or connecting a laptop:

- **Snapshot Telemetry (`Status`):** Reports GSM signal (`CSQ`), registration state, uptime, boot/reset counter (`bootCnt`), last reset reason, freeze statistics, free heap, instant battery voltage (`AT+CBC`), internal temperature, GPS fix state, and satellite count.
- **Location Check (`Loc` / `pos` / `where`):** Returns a Google Maps link when a valid fix is available, or reports GPS lock status when searching.
- **Targeted Restarts:**
  - `res`: Sends confirmation and restarts the ESP32 MCU while keeping RTC counters.
  - `rem`: Resets only the SIM800C modem (`AT+CFUN=1,1`) so an active GPS session is not interrupted.
- **RTC Freeze & Reset Forensics:** Phase tags in RTC memory help identify where a stall occurred before an unexpected reboot, reported after a `120 s` RF-quiet boot window.

## 2. Anti-Spam & Event Reporting

State changes (network loss/recovery, weak signal, GPS fix loss/acquisition, task stalls, thermal alerts) are coalesced instead of firing one SMS per transition:

- **Burst Coalescing:** Queued events are packed into compact SMS summaries.
- **Rate Limiting & Backoff:** Enforces a minimum spacing (`>= 45 s`), retry limits, and backoff timers so carrier/modem hiccups do not flood the owner's phone.
- **Runtime Controls:** `rep0` / `rep1` toggles automatic event alerts, `hb0`–`hb120` sets heartbeat minutes, and `wait20`–`wait240` sets `+CMGS` confirmation timeout (plus a `15 s` grace period).

## 3. Isolated Power & Emergency Backup

- **Normal Vehicle Operation:** `MP2315` (`12V → 5V`) feeds the 1A charger/boost stage for the main rail and keeps the `1000 mAh` backup cell topped up.
- **SIM800C RF Isolation:** The modem draws directly from the `1000 mAh` cell with a short-lead `2200 µF` low-ESR capacitor across `VCC/GND` and a **single common `GND`**, keeping ~2A TX bursts off the MCU/GPS rail.
- **Dying-Battery & Standby:** Below `3350 mV`, one last-location alert SMS is sent before entering `STANDBY` until recovery (`>= 3600 mV`).
- **Bench Rule:** Disconnect external `5V` before plugging in USB, and keep `USB_CONSOLE 0` and `WATCHDOG 1` for vehicle builds.
