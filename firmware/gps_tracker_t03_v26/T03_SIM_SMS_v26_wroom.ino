/*
 * GPS TRACKER - T03 v26 (ESP32-WROOM-32 DevKit) = the FULL v24 logic on
 * the RF-proven SHIELDED board. Pins = the bench-proven WROOM map:
 * SIM800 on UART2 (RX16/TX17), PWRKEY 23, GPS on UART1 (RX 4, dummy
 * TX 33), LED 2. No logic change vs the approved v24.
 * Former title: v24 (C3) = v23 + ANTI-SPAM: READY retry capped
 * (3x 1 min, then 30 min), a FAILED event flush waits 10 min, the
 * 'SMS no confirm' event is capped at 3/life, a SMS that refuses to
 * delete is marked READ so the CMGL net never re-replies to it.
 * Former title: v23 = v22 + dying-battery protocol (one CRIT SMS +
 * location, then STANDBY; wake >=3600 mV -> one 'batt back' SMS)
 * CRIT fires ONE SMS (batt + location), then STANDBY: no heartbeat, no
 * events, no sweeps - only a cheap CBC poll. Wake >=3600 mV -> ONE
 * 'batt back' SMS. The one-shot is retried every 5 min until delivered.
 * Former title: v22 = v21 + WATCHDOG=1 + battery (AT+CBC) + temp line
 * is reset, RESET SMS follows) + battery mV via AT+CBC + batt/temp line
 * in Status and heartbeat SMS. Former title: v21 = v20 + event reporter
 * SMS). On the job nobody watches a console: every state TRANSITION is
 * appended to a buffer and flushed as ONE compact SMS (>=45 s apart):
 *   stall ~Xs - back          (exited a hang, v19 freeze detector)
 *   !modem not answering      (housekeeping revive: pulse + re-init)
 *   !net LOST / net back      (registration lost / regained, 2-round)
 *   !sig weak N/31 / sig back (weak-signal zone, CSQ hysteresis)
 *   !hot TC / temp back       (die temp, 60/50C hysteresis)
 *   GPS fix OK / fix LOST     (first fix + fix lost)
 *   !SMS no confirm           (a send without +CMGS - weak site)
 * '+' prefix events matter first (help needed); mute with rep0.
 * ========================================================================
 * BASE: v18 (hang-proof USB console + res / rem) - every proven behaviour
 *       is kept.
 *
 * WHY v19 (bench facts, 2026-11-18/19):
 *   - SMS confirms of 29-31 s were already seen. At a weak-signal site
 *     the READY SMS WAS delivered to the phone while +CMGS missed the
 *     35 s window: the sketch printed FAILED although the SMS had gone
 *     out. Under weak signal the submit simply takes longer - and the
 *     late confirm was then silently EATEN by the next sendAT's
 *     flushSimInput(), so FAILED-vs-sent was indistinguishable.
 *   - One dirty reset was caught red-handed: boot #2 with reset
 *     "unknown" and an impossible RTC uptime (up: 904090s) - RTC RAM
 *     was corrupted by a brownout-style reset (the magic survived, the
 *     constantly-written uptime snapshot did not). Pure diagnostic
 *     signature of unstable power, no code bug.
 *   - The standalone failures were power, not code: the modem stayed
 *     registered (NETLIGHT 3 s blink) and even STORED incoming SMS
 *     while the ESP32 side was dead. Fix the power for the car - but
 *     the sketch must also survive such dirt on its own.
 *
 * WHAT IS NEW:
 *   1) SMS CONFIRM WINDOW 60 s, SMS-tunable 20-240 ("wait60"/"wait90")
 *      + a dedicated wait that ALSO ends on "+CMS ERROR" (a network
 *      rejection no longer wastes the whole window) + a 15 s late-listen
 *      grace after a timeout so a crawling confirm is still caught and
 *      the log can tell "SENT (late)" from "FAILED".
 *   2) readyFlag is set ONLY on a confirmed send - a failed READY SMS is
 *      retried by the next housekeeping round instead of never.
 *   3) THE MODEM NEVER GIVES UP: housekeeping counts silent rounds; two
 *      in a row trigger one PWRKEY pulse + full modemReinit (bounded,
 *      GPS stays fed). setup()'s old dead-end is gone.
 *   4) SILENT MODEM REBOOT DETECTOR: a power dip can reboot the modem
 *      alone - CMGF/CNMI go factory and we go deaf with no error
 *      anywhere. Boot URCs (RDY / +CFUN: 1 / Call Ready) schedule the
 *      same 15 s re-init the rem command uses.
 *   5) CHEAP INSURANCE: every 60 s housekeeping re-applies ATE0 /
 *      CMGF=1 / CNMI=2,1 - a few hundred ms, so even a missed boot URC
 *      heals within a minute.
 *   6) HEARTBEAT SMS (default every 5 min; "hb0"..."hb120"; 0 = off):
 *      the tracker's pulse when nobody watches a console. The arrival
 *      pattern from the phone side tells the whole story: regular
 *      pulses = alive; they stop = died right there; sig/reg inside
 *      says antenna vs power; boot # climbing = reset loop.
 *   7) SMS TUNABLES PERSISTED in NVS flash (Preferences): hb interval
 *      and confirm window survive res AND power-off - car-ready. They
 *      are written ONLY on change, so no flash wear.
 *
 * UNCHANGED AND PROVEN (v17/v18):
 *   pins, 9600/9600 fixed bauds, Loc/pos/where + Status + Ping, res/rem,
 *   serial keys W/P/S/G/R/M, raw AT passthrough, USB_CONSOLE switch,
 *   RTC-magic boot counter, '>' prompt ESC abort, GPS RX buffer 1024,
 *   gpsService() inside every wait, SMS hygiene (per-reply CMGD, DEL ALL
 *   after first registration, DEL READ/SENT sweeps, unread processed
 *   first), watchdog disarmed in quiet mode, freeze detector, delayed
 *   reset report (>=120 s uptime + registered, one SMS), double-gated
 *   hang-proof USB console with boot banner buffer + poison switch.
 *
 * NOTE: classic ESP32 has three hardware UARTs. UART2 = SIM800 (16/17),
 *       UART1 = GPS remapped to GPIO4/33. UART0 stays the flash/console
 *       port, so a hardware console exists WITHOUT stealing a modem pin.
 *       The car build (USB_CONSOLE 0) never prints anywhere.
 *
 * WIRING (WROOM-32 DevKit, bench-proven on this exact board):
 *   SIM800 TX -> GPIO16 (UART2 RX)   GPIO17 (UART2 TX) -> SIM800 RX
 *   PWRKEY -> GPIO23    GPS TX -> GPIO4    GPIO33 -> GPS RX (dummy,
 *   leave UNCONNECTED). SIM800C VCC: own LiPo/18650 (3.7-4.2 V),
 *   common GND only - best practice.
 *
 * IDE: "ESP32 Dev Module" (classic ESP32-WROOM-32), monitor 115200
 *   POWER RULE when the USB cable is plugged into the PC: the booster
 *   must NOT feed the 5V pin at the same time.
 *
 * SMS COMMANDS: Loc (or pos / where) | Status | Ping | res | rem
 *               cfg                                (show current tunables)
 *               hb0 .. hb120                       (heartbeat minutes, 0=off)
 *               wait20 .. wait240                  (confirm window, seconds)
 * SERIAL KEYS : W = test SMS   P = PWRKEY pulse   S = status   G = GPS
 *               R = ESP restart   M = modem reset (CFUN 1,1)
 *               other = raw AT passthrough
 */

#define USB_CONSOLE 1                // <<< ALWAYS 0 (policy 2026-11-21): all
                                     //     info goes out by SMS; console =
                                     //     UART0 via the onboard USB chip.
                                     //     1 = bench ONLY, flip back by
                                     //     hand if ever needed
#define WATCHDOG    1                // <<< POLICY 2026-11-21: the system may
                                     //     NEVER hang forever. A permanent
                                     //     hang is reset by the task WDT and
                                     //     the RESET SMS follows (120 s). USB
                                     //     is closed now, so port-close can
                                     //     no longer revive it - this is the
                                     //     only net. 0 = quiet/bench mode

#define RESET_SMS_DELAY_S 120UL      // reset report waits this long on purpose:
                                     // its RF burst must stay far from boot
#define FREEZE_GAP_MS     10000UL    // heartbeat gap > 10 s = we were stalled
#define MODEM_RESET_SETTLE_MS 15000UL// CFUN=1,1 needs ~10-15 s to reboot the
                                     // modem before we may talk to it again
#define MODEM_REINIT_TRIES    20     // 20 * 3 s = 60 s registration window
                                     // after a modem reset
#define CON_CHUNK 120                // boot-banner drain chunk size (bytes)
#define SMS_CONFIRM_DEF_S 60         // default +CMGS window in seconds (v18
                                     // had 35; 60 is the agreed first step,
                                     // raise to 90 on weak sites via SMS)
#define SMS_GRACE_S       15         // late-listen after the window: a
                                     // crawling confirm is still caught
#define HB_DEF_MIN        5          // default heartbeat period (minutes)
#define EV_MIN_GAP_MS     45000UL    // min gap between event-report SMS
#define EV_BUF_MAX        600        // pending-events cap (drop oldest)
#define SIG_LOW           7          // CSQ enter-weak threshold (x2 rounds)
#define SIG_OK            10         // CSQ exit-weak threshold (x2 rounds)
#define TEMP_HIGH_C       60.0f      // die temp: enter hot (x2 rounds)
#define TEMP_LOW_C        50.0f      // die temp: back to normal
#define VBAT_OK_MV        3600       // >= this = battery OK
#define VBAT_CRIT_MV      3350       // < this = dying (2A bursts brownout)
#define BATT_SMS_RETRY_MS 300000UL   // one-shot battery SMS retry (5 min)
#define EV_FAIL_GAP_MS    600000UL   // v24: failed event flush -> 10 min
#define READY_RETRY_MS     60000UL   // v24: first READY tries: 1 min apart
#define READY_BACKOFF_MS 1800000UL   // v24: after 3 tries: 30 min apart

#include "esp_task_wdt.h"            // needed for WATCHDOG=1 AND for disarm
#include <Preferences.h>             // NVS: SMS tunables survive power-off

#define SIM_BAUD    9600             // PROVEN - no probing, no chasing
#define GPS_BAUD    9600             // PROVEN - module default, keep it
#define PIN_SIM_RX  16               // UART2 RX <- SIM800 TX (bench-proven)
#define PIN_SIM_TX  17               // UART2 TX -> SIM800 RX (bench-proven)
#define PIN_PWRKEY  23               // ESP     -> SIM800 PWRKEY (bench-proven)
#define PIN_GPS_RX  4                // UART1 RX <- GPS TX
#define PIN_GPS_TX  33               // dummy UART1 TX - leave UNCONNECTED
#define PIN_LED     2                // DevKit onboard LED (GPIO2).
                                     // blink = sketch alive, FROZEN
                                     // state = hung. Driven from hb(),
                                     // which every paced wait calls
#define MY_PHONE    "+9xxxxxxxx"

HardwareSerial sim(2);               // UART2 for the SIM800C
HardwareSerial gps(1);               // UART1 remapped to GPIO4/33 for GPS
Preferences prefs;                   // NVS storage for the SMS tunables

RTC_NOINIT_ATTR uint32_t bootCnt;    // reset counter (survives resets)
RTC_NOINIT_ATTR uint8_t  readyFlag;  // READY SMS already sent
RTC_NOINIT_ATTR uint8_t  rstSmsCnt;  // reset-report SMS count (cap 3 / power cycle)
RTC_NOINIT_ATTR uint32_t rtcMagic;   // validity signature of the RTC RAM
#define RTC_MAGIC_VAL 0x52445452UL   // after a full power-off this RAM holds
                                     // garbage -> the magic catches it

RTC_NOINIT_ATTR char     gPhase[16];        // name of the step we were in
RTC_NOINIT_ATTR uint32_t gUpSecSnap;        // uptime snapshot at that step
                                            // (CAN hold garbage after a dirty
                                            // reset - seen as up: 904090s -
                                            // diagnostic only, never trusted)
RTC_NOINIT_ATTR unsigned long gByteCount;   // GPS flow meters survive resets
RTC_NOINIT_ATTR unsigned long gGgaCount;
RTC_NOINIT_ATTR uint16_t gFrzCnt;           // resumed stalls this power cycle
RTC_NOINIT_ATTR uint16_t gFrzMaxS;          // longest observed stall (seconds)

unsigned long gHbMs = 0;             // heartbeat stamp, plain RAM: every life
                                     // starts clean, gaps are measured INSIDE
                                     // one life only

bool gAbnormalRst    = false;        // last reset was neither power-on nor SW
bool gFirstSweepDone = false;        // first "DEL ALL" wipe done this life
String gRstSmsTxt    = "";           // reset report composed at boot, sent
                                     // later from loop() (RF-quiet boot)

bool gSwRestart        = false;      // res/R: restart AFTER the reply SMS left
bool gModemResetQueued = false;      // rem/M: run AT+CFUN=1,1 in loop()
bool gNeedModemInit    = false;      // rem running OR boot URC seen:
                                     // re-init after the settle time
unsigned long gModemResetAt = 0;     // when CFUN=1,1 / boot URC fired

/* SMS tunables - editable by SMS (wait20..wait240 / hb0..hb120) and
 * persisted in NVS so neither res nor a car power cut can undo them */
uint16_t gSmsWaitS     = SMS_CONFIRM_DEF_S;  // +CMGS confirm window (seconds)
uint16_t gHbMinS       = HB_DEF_MIN;         // heartbeat period (minutes, 0=off)
unsigned long gHbSmsAt = 0;                  // last heartbeat SMS stamp
uint8_t gSilentRounds  = 0;                  // consecutive silent modem rounds
                                             // in housekeeping (2 = revive)

/* v21 event reporter state - detection appends, loop() flushes */
String   gEvBuf = "";               // pending events, ONE SMS on flush
uint32_t gEvCnt = 0;                // events seen since boot
uint16_t gEvPend = 0;               // events waiting in gEvBuf
bool     gRepOn = true;             // rep0/rep1 master switch (NVS)
bool     gEvFlushing = false;       // guard: no cascade from the flush SMS
bool     gEvBaseline = false;       // first hk round sets state, sends none
uint8_t  gRegLostRounds = 0;        // net-lost debounce
bool     gRegLostState = false;
uint8_t  gSigLowRounds = 0;         // weak-signal hysteresis
uint8_t  gSigOkRounds = 0;
bool     gSigWeakState = false;
uint8_t  gHotRounds = 0;            // temperature hysteresis
uint8_t  gCoolRounds = 0;
bool     gTempHotState = false;
int      gVbatMv = -1;              // last valid VBAT reading (mV), -1=unknown
int      gVbWant  = -1;             // proposed batt state this round
uint8_t  gVbRounds = 0;             // debounce for the transition
uint8_t  gVbState = 0;              // 0 ok, 1 low, 2 critical
bool     gStandby = false;          // v23: dying-battery silence mode
bool     gCritPending = false;      // one-shot CRIT SMS armed (with loc)
bool     gBackPending = false;      // one-shot 'batt back' SMS armed
uint8_t  gReadyTries = 0;           // v24: READY attempts this life
unsigned long gReadyAt = 0;         // v24: last READY attempt stamp
uint8_t  gSmsFailEv = 0;            // v24: no-confirm events (cap 3/life)
String   gLastIdx = "";             // v24: SMS index that refused deletion

/* ---------------- phase tag + watchdog control ---------------- */

// remember the current step in RTC RAM; a reset SMS will name it
void setPhase(const char *p) {
  strncpy(gPhase, p, sizeof(gPhase) - 1);
  gPhase[sizeof(gPhase) - 1] = 0;
  gUpSecSnap = millis() / 1000;
}

#if WATCHDOG
// feed the watchdog for THIS task (loopTask); harmless if unsubscribed
void wdtFeed() { esp_task_wdt_reset(); }
#else
void wdtFeed() {}                    // quiet mode: nothing to feed
#endif

#if !WATCHDOG
// quiet mode: disarm the task watchdog COMPLETELY. Evidence from the
// log: every freeze turned into a TG0WDT reset that threw away the GPS
// session, and the report SMS at up: 2 s started a reset chain. From
// now on a freeze just PAUSES the CPU; the freeze detector reports it.
// The interrupt watchdog stays armed (it only fires on true interrupt
// starvation, which this sketch does not cause).
void wdtDisarm() {
  // remove every subscriber the core may have registered, then kill the
  // TWDT entirely; return values are ignored on purpose - worst case is
  // the old v16 behaviour
  TaskHandle_t idle0 = xTaskGetIdleTaskHandle();
  if (idle0) esp_task_wdt_delete(idle0);              // IDLE0 (defensive;
                                    // arduino core does not watch idles)
  esp_task_wdt_delete(xTaskGetCurrentTaskHandle());   // loopTask, if subscribed
  esp_task_wdt_deinit();                              // TWDT timer fully off
}
#endif

/* ---------------- console (native USB, hang-proof) ---------------- */
// NOTE: this block sits ABOVE its first callers (hb / freezeText /
// waitFor) ON PURPOSE. The Arduino IDE auto-creates prototypes for
// functions but never moves variable declarations, and with
// USB_CONSOLE 0 these four calls are macros - in both cases the
// declaration must come before the first line that uses them.

String gBootLog;                     // early setup() lines, drained later
bool   gBootLogSent = false;         // banner fully delivered to the host
uint32_t gDropCnt   = 0;             // dropped console lines (Status shows it)
bool   gUsbPoison   = false;         // console retired for this boot

#if USB_CONSOLE
// A write goes out ONLY when the driver itself reports the port open
// ((bool)Serial -> isCDC_Connected(), the very same predicate write()
// uses internally) AND the TX ring buffer really has room for the whole
// line (availableForWrite). v17 checked only the buffer space - that is
// why it could still enter the buggy write path. Never call flush().
void conPrint(const String &s) {
  if (gUsbPoison) { gDropCnt++; return; }
  if (!(bool)Serial || Serial.availableForWrite() < (int)s.length() + 8) {
    if (!gBootLogSent && gBootLog.length() < 700) gBootLog += s;  // banner
    else gDropCnt++;
    return;
  }
  Serial.print(s);
}
void conPrintln(const String &s) { conPrint(s + "\r\n"); }
void conWrite(char c) {              // byte mirror of modem traffic
  if (gUsbPoison) return;
  if (!(bool)Serial || Serial.availableForWrite() < 8) return;
  Serial.write(c);
}
// drain the buffered boot banner in small chunks once the port is up -
// never more than the ring buffer can take in one step
void conBootDrain() {
  if (gBootLogSent || gUsbPoison || !(bool)Serial) return;
  if (!gBootLog.length()) { gBootLogSent = true; return; }
  int n = gBootLog.length();
  if (n > CON_CHUNK) n = CON_CHUNK;
  if (Serial.availableForWrite() > n + 8) {
    Serial.print(gBootLog.substring(0, n));
    gBootLog = gBootLog.substring(n);
    if (!gBootLog.length()) gBootLogSent = true;
  }
}
#else
// car build: every console call vanishes at compile time - no byte ever
// reaches the USB driver, the buggy CDC write path is never entered
#define conPrint(s)     ((void)0)
#define conPrintln(s)   ((void)0)
#define conWrite(c)     ((void)0)
#define conBootDrain()  ((void)0)
#endif

/* ---------------- v21 event reporter ---------------- */

// record ONE state change. Cheap: String append + console line only -
// NEVER any radio traffic here (the modem may be mid-command). The
// actual SMS goes out from evFlush() in loop() context.
void evAppend(const String &e) {
  gEvCnt++;
  gEvPend++;
  gEvBuf += (gEvBuf.length() ? " | " : "") + e;
  conPrintln("[ev] " + e);
  if (gEvBuf.length() > EV_BUF_MAX)         // sat unregistered too long:
    gEvBuf = "~cut~ " + gEvBuf.substring(gEvBuf.length() - EV_BUF_MAX + 6);
}

// one line for the Status SMS: reporter state + counters
String evStatusText() {
  return "rep:" + String(gRepOn ? "on" : "off") +
         " ev:" + String(gEvCnt) + " pend:" + String(gEvPend);
}

// ESP32 internal die temperature (approximate!). Under load the die
// sits 10-20 C above ambient - treat as a trend meter, not a thermometer.
// CLASSIC ESP32 CAVEAT: temperatureRead() is UNCALIBRATED here and some
// revisions sit at a near-constant ~53 C - if Status temp never moves,
// ignore the !hot event until we bench-calibrate it.
// -999 = sensor refused / nonsense reading -> no temp events this round.
float chipTempC() {
  float t = temperatureRead();
  if (t < -40.0f || t > 110.0f) return -999.0f;
  return t;
}

// one line for Status / heartbeat: battery + die temperature
String battTempText() {
  String s = "batt: ";
  if (gVbatMv > 0) s += String(gVbatMv) + "mV"; else s += "?";
  float tc = chipTempC();
  if (tc > -900.0f) s += "  temp: " + String((int)tc) + "C";
  else              s += "  temp: ?";
  return s;
}

/* v23 battery poll + state machine. ONE cheap AT per hk round; CRIT does
 * NOT spam - it arms ONE combined SMS (batt + location), then standby. */
void battPoll() {
  String rcbc;
  if (sendAT("AT+CBC", rcbc, 2000) != "OK" || rcbc.indexOf("+CBC:") < 0)
    return;
  int p  = rcbc.indexOf("+CBC:");
  int c1 = rcbc.indexOf(',', p);
  int c2 = (c1 < 0) ? -1 : rcbc.indexOf(',', c1 + 1);
  int v  = (c2 < 0) ? -1 : rcbc.substring(c2 + 1).toInt();
  if (v >= 2500 && v <= 4500) gVbatMv = v;
  if (gVbatMv <= 0) return;
  int want = (gVbatMv >= VBAT_OK_MV) ? 0 : (gVbatMv >= VBAT_CRIT_MV) ? 1 : 2;
  if (want != gVbWant) { gVbWant = want; gVbRounds = 0; return; }
  if (want != gVbState) {
    gVbRounds++;
    if (gVbRounds < 2) return;
    gVbState = want;
    gVbRounds = 0;
    if (gVbState == 1) evAppend("!batt low " + String(gVbatMv) + "mV");
    else if (gVbState == 2 && !gStandby && !gCritPending) gCritPending = true;
    else if (gVbState == 0 && gStandby && !gBackPending) gBackPending = true;
    else if (gVbState == 0)
      evAppend("batt back " + String(gVbatMv) + "mV");
  }
}

/* ---------------- freeze detector ---------------- */

// heartbeat stamp + detector in one. EVERY paced wait calls this, so a
// stall is caught on the very next stamp wherever it happened - not
// only between loop() passes. Normal waits stamp every 1-3 ms, so the
// FREEZE_GAP_MS threshold can never fire on them.
// alive-LED: non-blocking 500 ms toggle. Because hb() is stamped by
// EVERY paced wait (readLine / waitFor / waitSmsConfirm / pulse) and
// by loop(), the LED keeps blinking during normal long waits too -
// it only goes frozen when the CPU is truly wedged. Bench rule:
// blinking = alive, frozen = hung.
void ledBlink() {
  static unsigned long t0 = 0;
  static bool on = false;
  unsigned long now = millis();
  if (now - t0 >= (gStandby ? 3000UL : 500UL))   // slow pulse = standby
    { t0 = now; on = !on; digitalWrite(PIN_LED, on); }
}

void hb() {
  ledBlink();
  unsigned long nowMs = millis();
  unsigned long gapMs = nowMs - gHbMs;
  if (gHbMs != 0 && gapMs > FREEZE_GAP_MS) {
    unsigned long gapS = gapMs / 1000UL;
    gFrzCnt++;
    if (gapS > gFrzMaxS) gFrzMaxS = (uint16_t)gapS;
    // try to tell the bench what happened, THEN retire the console: if
    // this very write wedges, closing the port revives the sketch and the
    // NEXT detected stall poisons USB for good (self-healing)
    conPrintln("[freeze] ~" + String(gapS) + " s stall   cnt:" + String(gFrzCnt) +
               "   max:" + String(gFrzMaxS) + " s   -> usb console OFF this boot");
    gUsbPoison = true;
    evAppend("stall ~" + String(gapS) + "s @" + String(gPhase) + " - back");
  }
  gHbMs = nowMs;
}

// freeze meters for Status SMS - e.g. "frz:2 max 17s usb:on drop:3"
String freezeText() {
  String s = "frz:" + String(gFrzCnt) + " max " + String(gFrzMaxS) + "s";
#if USB_CONSOLE
  s += gUsbPoison ? "  usb:off" : "  usb:on";
  if (gDropCnt) s += "  drop:" + String(gDropCnt);
#endif
  return s;
}

/* ---------------- GPS state ---------------- */

double gLat = 0.0, gLon = 0.0;       // last fix, decimal degrees
bool   gFix = false;                 // true when a GGA fix is parsed
unsigned long gFixMs = 0;            // millis() of the last fix
unsigned long gLastNmeaMs = 0;       // RAM only: fresh each life
int    gLastQual = -1;
int    gLastSats = -1;

// convert NMEA ddmm.mmmm / dddmm.mmmm to decimal degrees
double nmeaToDeg(const String &val, const String &hemi) {
  int dot = val.indexOf('.');
  if (dot < 2) return 0.0;
  double d  = val.substring(0, dot - 2).toDouble();
  double m  = val.substring(dot - 2).toDouble();
  double deg = d + m / 60.0;
  if (hemi == "S" || hemi == "W") deg = -deg;
  return deg;
}

// parse one NMEA sentence; we only need $..GGA (position + fix quality)
void parseNMEA(const String &s) {
  if (s.length() < 10 || s[0] != '$') return;
  int c1 = s.indexOf(',');
  if (c1 < 0) return;
  String type = s.substring(1, c1);
  if (type.length() < 5 || !type.endsWith("GGA")) return;
  int p[10]; int idx = 0;
  p[idx++] = c1;
  for (int i = 1; i < 10 && idx < 10; i++) {
    int c = s.indexOf(',', p[idx - 1] + 1);
    if (c < 0) return;
    p[idx++] = c;
  }
  gGgaCount++;
  String qual = s.substring(p[5] + 1, p[6]);
  gLastQual = qual.toInt();
  gLastSats = s.substring(p[6] + 1, p[7]).toInt();
  if (qual == "0" || qual.length() == 0) {    // quality 0 = no fix
    if (gFix && millis() - gFixMs > 30000) gFix = false;  // fix lost
    return;
  }
  String lat = s.substring(p[1] + 1, p[2]);
  String ns  = s.substring(p[2] + 1, p[3]);
  String lon = s.substring(p[3] + 1, p[4]);
  String ew  = s.substring(p[4] + 1, p[5]);
  if (lat.length() < 4 || lon.length() < 5) return;
  gLat = nmeaToDeg(lat, ns);
  gLon = nmeaToDeg(lon, ew);
  if (gLat != 0.0 || gLon != 0.0) { gFix = true; gFixMs = millis(); }
}

// read all pending NMEA lines - called everywhere, even inside modem waits
void gpsService() {
  static String line = "";
  while (gps.available()) {
    char c = (char)gps.read();
    gByteCount++;
    gLastNmeaMs = millis();
    if (c == '\n') {
      if (line.indexOf('*') > 0) parseNMEA(line);
      line = "";
    } else if (c != '\r') line += c;
    if (line.length() > 120) line = "";
  }
}

String gpsStatusText() {
  if (!gFix) return "GPS: no fix (or module not connected on GPIO4)";
  int age = (int)((millis() - gFixMs) / 1000);
  String s = "GPS: fix " + String(gLat, 6) + " , " + String(gLon, 6);
  s += " (age " + String(age) + " s)";
  return s;
}

// flow meters - the answer to "is any NMEA byte arriving at all?"
String gpsDiagText() {
  String s = "nmea ";
  if (gLastNmeaMs == 0) s += "never";
  else s += String((millis() - gLastNmeaMs) / 1000) + "s";
  s += " B:" + String(gByteCount);
  s += " gga:" + String(gGgaCount);
  s += " q:" + String(gLastQual) + " sat:" + String(gLastSats);
  return s;
}

// human uptime for Status / heartbeat: 45s, 12m03s, 3h07m, 5d04h
String uptimeText() {
  unsigned long s = millis() / 1000UL;
  char buf[16];
  if (s < 60UL)         snprintf(buf, sizeof(buf), "%lus", s);
  else if (s < 3600UL)  snprintf(buf, sizeof(buf), "%lum%02lus", s / 60UL, s % 60UL);
  else if (s < 86400UL) snprintf(buf, sizeof(buf), "%luh%02lum", s / 3600UL, (s % 3600UL) / 60UL);
  else                  snprintf(buf, sizeof(buf), "%lud%02luh", s / 86400UL, (s % 86400UL) / 3600UL);
  return String(buf);
}

/* ---------------- low level helpers ---------------- */

void flushSimInput() {
  while (sim.available()) { sim.read(); yield(); }
}

// read one line from the modem ("" on timeout); GPS parser stays fed
String readLine(unsigned long timeout) {
  String line = "";
  unsigned long t0 = millis();
  while (millis() - t0 < timeout) {
    wdtFeed();
    hb();
    gpsService();
    while (sim.available()) {
      char c = (char)sim.read();
      if (c == '\n') { if (line.length()) return line; }
      else if (c != '\r') line += c;
      yield();
    }
    delay(2);
  }
  return line;
}

// read until 'needle' appears (or timeout); bytes mirrored to console
bool waitFor(const char *needle, unsigned long timeout) {
  String acc = "";
  unsigned long t0 = millis();
  while (millis() - t0 < timeout) {
    wdtFeed();
    hb();
    gpsService();
    while (sim.available()) {
      char c = (char)sim.read();
      acc += c;
      conWrite(c);
      if (acc.indexOf(needle) >= 0) return true;
      if (acc.length() > 400) acc = acc.substring(200);
      yield();
    }
    delay(2);
  }
  return false;
}

// send an AT command; collect response lines; return "OK"/"ERROR"/""
String sendAT(const String &cmd, String &resp, unsigned long timeout) {
  flushSimInput();
  sim.print(cmd);
  sim.print("\r");
  resp = "";
  unsigned long t0 = millis();
  while (millis() - t0 < timeout) {
    String line = readLine(300);
    if (line.length()) {
      conPrintln("[rx] " + line);
      if (line == "OK")    return "OK";
      if (line == "ERROR") return "ERROR";
      resp += line + "\n";
    }
  }
  return "";
}

/* ---------------- modem control ---------------- */

void pulsePWRKEY() {
  setPhase("pulse");
  conPrintln("PWR: PWRKEY pulse 1.3 s on GPIO23 ...");
  digitalWrite(PIN_PWRKEY, LOW);
  delay(1300);
  digitalWrite(PIN_PWRKEY, HIGH);
  conPrintln("PWR: released - waiting 6 s for boot ...");
  // paced wait: a bare delay(6000) would starve the freeze metering
  for (int i = 0; i < 20; i++) { wdtFeed(); hb(); delay(300); }
}

bool modemAlive() {
  String r;
  return sendAT("AT", r, 2000) == "OK";
}

// 9600 bd is PROVEN - no more baud probing, no serial-speed chase
bool bringModemUp() {
  setPhase("modemUp");
  sim.begin(SIM_BAUD, SERIAL_8N1, PIN_SIM_RX, PIN_SIM_TX);
  for (int i = 0; i < 3; i++) {
    conPrintln("probe: AT @ 9600 bd (try " + String(i + 1) + "/3) ...");
    if (modemAlive()) {
      conPrintln("modem is ALIVE at 9600 bd");
      return true;
    }
    delay(500);
  }
  return false;
}

bool registeredNow() {
  setPhase("creg");
  String r;
  sendAT("AT+CREG?", r, 3000);
  if (r.indexOf("+CREG:") < 0) return false;
  String tail = r.substring(r.lastIndexOf(',') + 1);
  tail.trim();
  int st = tail.toInt();
  return (st == 1 || st == 5);          // 1 = home network, 5 = roaming
}

int signalNow() {                       // 0..31 (99 = unknown), -1 = no answer
  setPhase("csq");
  String r;
  sendAT("AT+CSQ", r, 3000);
  int p = r.indexOf("+CSQ:");
  if (p < 0) return -1;
  return r.substring(p + 5).toInt();
}

/* dedicated SMS-confirm wait: ends on the +CMGS confirm, on a network
 * rejection, or on timeout. A plain waitFor("+CMGS:") would sit out the
 * WHOLE window after a fast "+CMS ERROR" - a wasted minute under weak
 * signal. 1 = sent, 0 = still nothing, -1 = network rejected */
int waitSmsConfirm(unsigned long timeout) {
  String acc = "";
  unsigned long t0 = millis();
  while (millis() - t0 < timeout) {
    wdtFeed();
    hb();
    gpsService();
    while (sim.available()) {
      char c = (char)sim.read();
      acc += c;
      conWrite(c);
      if (acc.indexOf("+CMGS:") >= 0) return 1;
      if (acc.indexOf("+CMS ERROR") >= 0) return -1;
      if (acc.length() > 300) acc = acc.substring(150);
      yield();
    }
    delay(2);
  }
  return 0;
}

/* ---------------- SMS ---------------- */

bool sendSMS(const String &to, const String &text) {
  setPhase("smsSend");
  conPrintln("SMS: sending to " + to + " ...");
  flushSimInput();
  sim.print("AT+CMGS=\"" + to + "\"\r");
  if (!waitFor(">", 6000)) {
    sim.write(27);                      // ESC aborts the SMS
    sim.print("\r");
    conPrintln("SMS: no '>' prompt - aborted");
    return false;
  }
  delay(50);
  sim.print(text);
  sim.write(26);                        // Ctrl+Z = end of SMS
  conPrintln("SMS: submitted - waiting up to " + String(gSmsWaitS) +
             " s for network confirm ...");
  int rc   = waitSmsConfirm((unsigned long)gSmsWaitS * 1000UL);
  bool late = false;
  if (rc == 0) {
    // weak signal: the submit may still be crawling through the network.
    // The NEXT AT command's flushSimInput() would silently eat the late
    // confirm, so give the modem one listen-only grace window - that is
    // how the log can tell "SENT (late)" from a real failure.
    conPrintln("SMS: no confirm in " + String(gSmsWaitS) + " s - grace " +
               String(SMS_GRACE_S) + " s ...");
    late = true;
    rc = waitSmsConfirm((unsigned long)SMS_GRACE_S * 1000UL);
  }
  if (rc < 0) {
    conPrintln("SMS: network REJECTED (+CMS ERROR) - check SIM credit / SMSC");
    return false;
  }
  if (rc == 1) {
    conPrintln(late ? "SMS: SENT (late confirm)" : "SMS: SENT");
    return true;
  }
  // NOTE: even now the SMS may still be delivered minutes later (confirm
  // eaten by a later flush). A duplicated READY is the lesser evil
  // versus never announcing at all.
  if (!gEvFlushing && gSmsFailEv < 3) {   // v24: cap 3 per life
    gSmsFailEv++;
    evAppend("!SMS no confirm (" + String(gSmsWaitS) + "s) - weak site?");
  }
  conPrintln("SMS: FAILED - no confirm; the SMS may still arrive late");
  return false;
}

/* v21 flush: ONE SMS carrying every collected state change. Radio
 * traffic happens ONLY here (loop context, >=45 s apart, registered
 * only). On failure the buffer survives - the next window retries. */
void evFlush() {
  if (gStandby || gCritPending || gBackPending) return;  // battery silence
  if (!gRepOn || !gEvBuf.length()) return;
  static unsigned long tEv = 0;
  static bool evLastFail = false;   // v24: after a FAILED flush wait 10 min
  if (millis() - tEv < (evLastFail ? EV_FAIL_GAP_MS : EV_MIN_GAP_MS)) return;
  setPhase("evSend");
  String body = "EV" + String(gEvCnt) + " up " + uptimeText() +
                " b#" + String(bootCnt) + ": " + gEvBuf;
  if (body.length() > 320) body = body.substring(0, 320);
  conPrintln("[ev] flush: " + body);
  gEvFlushing = true;
  bool ok = registeredNow() && sendSMS(MY_PHONE, body);
  gEvFlushing = false;
  tEv = millis();
  evLastFail = !ok;                   // v24: no 45 s hammering on failure
  if (ok) { gEvBuf = ""; gEvPend = 0; }
}

// sender = the 2nd quoted field of a +CMGR/+CMGL header line
String extractSender(const String &header) {
  int q1 = header.indexOf('"');
  int q2 = header.indexOf('"', q1 + 1);
  int q3 = header.indexOf('"', q2 + 1);
  int q4 = header.indexOf('"', q3 + 1);
  if (q4 < 0) return "";
  return header.substring(q3 + 1, q4);
}

// all-chars-digits check for the numeric SMS tunables
bool allDigits(const String &s) {
  if (!s.length()) return false;
  for (unsigned int i = 0; i < s.length(); i++)
    if (!isDigit((char)s[i])) return false;
  return true;
}

// build the answer for an owner SMS (= the command interpreter)
String handleCommand(String cmd) {
  cmd.trim();
  cmd.toLowerCase();
  if (cmd == "ping") return "Pong";
  if (cmd == "loc" || cmd == "pos" || cmd == "where") {
    if (!gFix) return gpsStatusText() + "\n" + gpsDiagText();
    return "https://maps.google.com/?q=" + String(gLat, 6) + "," + String(gLon, 6);
  }
  if (cmd == "status") {
    int sg = signalNow();
    bool rg = registeredNow();
    String s = "signal: " + String(sg < 0 ? 99 : sg) + "/31  reg: " +
               (rg ? "YES" : "NO");
    s += "  up: " + uptimeText() + "  boot: #" + String(bootCnt);
    s += "  rst: " + resetReasonText();
    s += "  " + freezeText();
    s += "  " + evStatusText();
    s += "  mem " + String(ESP.getFreeHeap() / 1024) + "/" +
         String(ESP.getMinFreeHeap() / 1024) + "KB";
    s += "\ncfg: hb " + String(gHbMinS) + " min  sms-wait " +
         String(gSmsWaitS) + " s";
    s += "\n" + battTempText();
    s += "\n" + gpsStatusText();
    s += "\n" + gpsDiagText();
    return s;
  }
  if (cmd == "res") {
    // soft reset of the MCU: the reply SMS goes out first, loop() then
    // calls ESP.restart() - RTC RAM (boot counter, GPS meters) survives
    gSwRestart = true;
    return "MCU restarting - send Status in 1-2 min";
  }
  if (cmd == "rem") {
    // hard reset of the MODEM only: reply first, loop() sends CFUN=1,1,
    // then re-inits it. The MCU keeps running - GPS session preserved.
    if (gModemResetQueued || gNeedModemInit)
      return "SIM800 reset already in progress - wait ~2 min";
    gModemResetQueued = true;
    return "SIM800 resetting - next reply in ~1-2 min";
  }
  if (cmd == "cfg") {
    return "cfg: hb " + String(gHbMinS) + " min (0=off) | sms-wait " +
           String(gSmsWaitS) + " s | grace +" + String(SMS_GRACE_S) +
           " s | set: hb0..hb120, wait20..wait240, rep0/rep1";
  }
  if (cmd == "rep0") {                 // mute the event reporter
    gRepOn = false;
    cfgSave();
    return "event SMS OFF (stored) - Status still works";
  }
  if (cmd == "rep1") {
    gRepOn = true;
    cfgSave();
    return "event SMS ON (stored) - pending: " + String(gEvPend);
  }
  if (cmd.startsWith("hb")) {           // hb0..hb120 = heartbeat minutes
    String n = cmd.substring(2);
    n.trim();
    if (!allDigits(n))
      return "usage: hb0 (off) ... hb120 (minutes) - now: " +
             String(gHbMinS) + " min";
    long v = n.toInt();
    if (v > 120) return "hb: 0-120 minutes allowed";
    gHbMinS  = (uint16_t)v;
    gHbSmsAt = millis();                // next pulse a full period away
    cfgSave();
    return (v == 0) ? "heartbeat OFF (stored)"
                    : "heartbeat set: every " + String(v) + " min (stored)";
  }
  if (cmd.startsWith("wait")) {         // wait20..wait240 = confirm window
    String n = cmd.substring(4);
    n.trim();
    if (!allDigits(n))
      return "usage: wait20 ... wait240 (seconds) - now: " +
             String(gSmsWaitS) + " s";
    long v = n.toInt();
    if (v < 20 || v > 240) return "wait: 20-240 s allowed";
    gSmsWaitS = (uint16_t)v;
    cfgSave();
    return "SMS confirm window: " + String(v) + " s (grace +" +
           String(SMS_GRACE_S) + " s) - stored";
  }
  // unknown command -> echo (the old behaviour, kept as confirmation)
  return "GPS Tracker: got your SMS: " + cmd;
}

void replyAndDelete(const String &index, const String &sender, String body) {
  body.replace("\r", " ");
  body.replace("\n", " ");
  body.trim();
  conPrintln("SMS: index " + index + " from " + sender + " text: " + body);
  if (sender == MY_PHONE) {             // commands ONLY from the owner number
    String reply = handleCommand(body);
    if (reply.length() > 320) reply = reply.substring(0, 320);  // 2 SMS max
    sendSMS(sender, reply);
  } else {
    conPrintln("SMS: not from owner - deleting without reply");
  }
  String r;
  setPhase("cmgd");
  if (sendAT("AT+CMGD=" + index, r, 3000) == "OK") {
    gLastIdx = "";                    // slot freed - guard forgets it
  } else if (index != gLastIdx) {
    gLastIdx = index;                  // v24: delete failed - mark READ so
    sendAT("AT+CMGR=" + index, r, 3000);  // the CMGL net never re-replies
  }
}

// new-message notification path: read one SMS by index (+CMTI)
void readViaCMGR(const String &index) {
  setPhase("cmgr");
  String idx = index;
  idx.trim();
  String r;
  sendAT("AT+CMGR=" + idx, r, 5000);
  int hp = r.indexOf("+CMGR:");
  if (hp < 0) { conPrintln("SMS: read failed for index " + idx); return; }
  int nl = r.indexOf('\n', hp);
  String header = (nl < 0) ? r.substring(hp) : r.substring(hp, nl);
  String body   = (nl < 0) ? "" : r.substring(nl + 1);
  replyAndDelete(idx, extractSender(header), body);
}

// safety net: handle ONE stored unread SMS (also catches missed +CMTI)
bool checkStoredSMS() {
  setPhase("cmgl");
  String r;
  sendAT("AT+CMGL=\"REC UNREAD\"", r, 5000);
  int hp = r.indexOf("+CMGL:");
  if (hp < 0) return false;
  int nl = r.indexOf('\n', hp);
  String header = (nl < 0) ? r.substring(hp) : r.substring(hp, nl);
  int c1 = header.indexOf(':') + 1;
  int c2 = header.indexOf(',', c1);
  String index = (c2 < 0) ? header.substring(c1) : header.substring(c1, c2);
  index.trim();
  int next = r.indexOf("+CMGL:", nl);
  int end  = (next < 0) ? (int)r.length() : next;
  String body = (nl < 0) ? "" : r.substring(nl + 1, end);
  replyAndDelete(index, extractSender(header), body);
  return true;
}

// SMS storage hygiene - the inbox must never fill up.
// The caller ALWAYS drains unread SMS first, so a wipe never eats a
// command: unread -> processed -> deleted; only READ/SENT remain, and
// those are exactly what this function removes.
void smsSweep(bool wipeAll) {
  setPhase("cmgda");
  String r;
  if (wipeAll) {
    sendAT("AT+CMGDA=\"DEL ALL\"", r, 5000);
    conPrintln("sweep: DEL ALL done - inbox empty");
  } else {
    sendAT("AT+CMGDA=\"DEL READ\"", r, 5000);
    sendAT("AT+CMGDA=\"DEL SENT\"", r, 5000);
    conPrintln("sweep: DEL READ + DEL SENT done");
  }
}

/* ---------------- SMS tunables persistence (NVS) ---------------- */

// written ONLY when hb / wait commands change a value - no flash wear
void cfgSave() {
  prefs.begin("t03", false);
  prefs.putUShort("cmgsW", gSmsWaitS);
  prefs.putUShort("hbMin", gHbMinS);
  prefs.putUChar("repOn", gRepOn ? 1 : 0);
  prefs.end();
}

// defaults on the very first boot, user values afterwards - survives
// res AND a full power cut (car ignition)
void cfgLoad() {
  prefs.begin("t03", true);
  gSmsWaitS = prefs.getUShort("cmgsW", SMS_CONFIRM_DEF_S);
  gHbMinS   = prefs.getUShort("hbMin", HB_DEF_MIN);
  gRepOn    = prefs.getUChar("repOn", 1) != 0;
  prefs.end();
  if (gSmsWaitS < 20 || gSmsWaitS > 240) gSmsWaitS = SMS_CONFIRM_DEF_S;
  if (gHbMinS > 120)                     gHbMinS = HB_DEF_MIN;
}

/* ---------------- modem re-init after a remote reset ---------------- */

// called ~15 s after AT+CFUN=1,1 (rem command) OR after a detected modem
// boot URC: bring the modem back with the SAME config sequence as
// setup(), while the MCU (and the GPS session) keeps running. Everything
// is bounded: ~15 s alive probes + 60 s registration, all paced waits
// (GPS stays fed, freeze metering stays stamped).
void modemReinit() {
  setPhase("modemReinit");
  conPrintln("[rem] waiting for the modem to answer ...");
  bool alive = false;
  for (int i = 0; i < 5 && !alive; i++) {
    alive = bringModemUp();             // probes AT @ 9600, 3 tries inside
    if (!alive) { for (int j = 0; j < 10; j++) { wdtFeed(); hb(); delay(300); } }
  }
  if (!alive) {
    conPrintln("[rem] modem still silent - send rem again (or P = pulse)");
    return;                             // housekeeping keeps watching
  }
  String r;
  sendAT("ATE0", r, 2000);
  sendAT("AT+CMGF=1", r, 2000);
  if (sendAT("AT+CNMI=2,1,0,0,0", r, 2000) != "OK")
    sendAT("AT+CNMI=1,1,0,0,0", r, 2000);
  conPrintln("[rem] waiting for registration ...");
  bool reg = false;
  for (int i = 0; i < MODEM_REINIT_TRIES && !reg; i++) {
    reg = registeredNow();
    if (!reg) { conPrint("."); wdtFeed(); hb(); delay(3000); }
  }
  conPrintln("");
  if (reg) {
    conPrintln("[rem] modem back - signal " + String(signalNow()) + "/31");
    for (int i = 0; i < 3 && checkStoredSMS(); i++) {}
    smsSweep(!gFirstSweepDone);         // first ever: DEL ALL, else READ+SENT
    gFirstSweepDone = true;
  } else {
    conPrintln("[rem] modem up but NOT registered - housekeeping retries");
  }
}

/* ---------------- main ---------------- */

String resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:    return "power-on";
    case ESP_RST_SW:         return "software reset (upload)";
    case ESP_RST_PANIC:      return "panic / abort";
    case ESP_RST_INT_WDT:    return "interrupt watchdog";
    case ESP_RST_TASK_WDT:   return "task watchdog";
    case ESP_RST_WDT:        return "other watchdog";
    case ESP_RST_BROWNOUT:   return "BROWNOUT (power dip!)";
    case ESP_RST_DEEPSLEEP:  return "deep-sleep wake";
    default:                 return "unknown";
  }
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  pinMode(PIN_PWRKEY, OUTPUT);
  digitalWrite(PIN_PWRKEY, HIGH);       // PWRKEY released

#if !WATCHDOG
  wdtDisarm();                          // quiet mode: a freeze pauses, not resets
#endif

#if USB_CONSOLE
  Serial.begin(115200);                 // USB-CDC console (bench build)
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(20);            // NEVER 0 on core 2.x (issue #12634)
#endif
  delay(2500);                          // let the monitor attach
#else
  // car build: Serial.begin() is never called -> the USB-CDC driver stays
  // dormant, nothing in this sketch writes a single byte to USB
#endif

  gps.setRxBufferSize(1024);            // NMEA survives SMS/AT wait windows
  gps.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);  // NMEA listener
  sim.setRxBufferSize(512);             // room for unsolicited lines during
                                        // long SMS confirm waits

  // ---- SMS tunables from NVS (factory defaults on the very first boot) ----
  cfgLoad();

  // ---- reset diagnostics ----
  uint32_t rst = (uint32_t)esp_reset_reason();
  gAbnormalRst = (rst != ESP_RST_POWERON && rst != ESP_RST_SW);
  if (rst == ESP_RST_POWERON || rtcMagic != RTC_MAGIC_VAL) {
    bootCnt = 1; readyFlag = 0; rstSmsCnt = 0;
    gByteCount = 0; gGgaCount = 0;      // fresh GPS counters at power-on
    gFrzCnt = 0; gFrzMaxS = 0;          // fresh freeze meters at power-on
    gUpSecSnap = 0;
    rtcMagic = RTC_MAGIC_VAL;
    strncpy(gPhase, "boot", sizeof(gPhase) - 1);
    gPhase[sizeof(gPhase) - 1] = 0;
  } else {
    bootCnt++;
    if (rst == ESP_RST_SW) {            // fresh upload OR res: fresh budgets
      rstSmsCnt = 0;
      gFrzCnt = 0; gFrzMaxS = 0;
    }
    gPhase[sizeof(gPhase) - 1] = 0;     // force termination, keep phase
    if (gPhase[0] == 0) strncpy(gPhase, "boot", sizeof(gPhase) - 1);
  }

  // capture the culprit phase NOW: bringModemUp() and everything after it
  // would overwrite gPhase long before the report SMS goes out
  String phAtReset = String(gPhase);
  uint32_t upAtReset = gUpSecSnap;
  if (gAbnormalRst) {                   // composed HERE, sent from loop()
    gRstSmsTxt = "RESET #" + String(bootCnt) + " reason: " + resetReasonText() +
                 " phase: " + phAtReset + " up: " + String(upAtReset) + "s";
    if (gFrzCnt) gRstSmsTxt += "  frz:" + String(gFrzCnt) +
                               " max " + String(gFrzMaxS) + "s";
  }

  conPrintln("=== GPS TRACKER T03 v26 (WROOM-32) ===");
  conPrintln("boot #" + String(bootCnt) + "   reset: " + resetReasonText() +
             "   phase: " + phAtReset + "   up: " + String(upAtReset) + "s");
  conPrintln("SIM RX=16 TX=17 PWRKEY=23   GPS RX=4 TX=33   USB_CONSOLE=" +
             String(USB_CONSOLE) + "   WATCHDOG=" + String(WATCHDOG));
  conPrintln("cfg: hb " + String(gHbMinS) + " min   sms-wait " +
             String(gSmsWaitS) + " s   (SMS: hb0..hb120, wait20..wait240)");
  if (gRstSmsTxt.length())
    conPrintln("reset report pending - goes out after " +
               String(RESET_SMS_DELAY_S) + " s of uptime");
  conPrintln("SMS cmds: Loc/pos/where | Status | Ping | res | rem | cfg | hbN | waitN | rep0/rep1");
  conPrintln("events (rep1): stall/net/sig/temp/GPS/SMS-fail -> one SMS per 45 s window");
  conPrintln("keys: W=test SMS  P=pulse  S=status  G=gps  R=restart  M=modem reset");
conPrintln("alive-LED GPIO2: blink = running, frozen = hung");

  bool alive = bringModemUp();
  if (!alive) {
    conPrintln("modem silent -> exactly ONE PWRKEY pulse");
    pulsePWRKEY();
    alive = bringModemUp();
  }
  if (!alive) {
    // v19: no more dead end. The 60 s housekeeping counts silent rounds
    // and revives the modem (pulse + re-init) by itself, forever.
    conPrintln("modem still silent - NOT giving up:");
    conPrintln("housekeeping keeps probing (2 silent rounds = pulse + re-init).");
    conPrintln("Meanwhile check: battery on VCC, NETLIGHT, common GND.");
  } else {
    String r;
    sendAT("ATE0", r, 2000);
    sendAT("AT+CMGF=1", r, 2000);
    if (sendAT("AT+CNMI=2,1,0,0,0", r, 2000) != "OK")
      sendAT("AT+CNMI=1,1,0,0,0", r, 2000);

    setPhase("regWait");
    conPrintln("waiting up to 45 s for network registration ...");
    bool reg = false;
    for (int i = 0; i < 15 && !reg; i++) {
      reg = registeredNow();
      if (!reg) { conPrint("."); wdtFeed(); hb(); delay(3000); }
    }
    conPrintln("");
    int s = signalNow();
    conPrintln("signal: " + String(s) + "/31   registered: " + (reg ? "YES" : "NOT YET"));

    if (reg) {
      // readyFlag ONLY on a confirmed send - a READY that failed (weak
      // signal, no confirm) is retried by the next housekeeping round
      // instead of being silently considered done (v18 flaw)
      if (!readyFlag &&
          sendSMS(MY_PHONE, "GPS Tracker: READY - cmds: Loc | Status | Ping | res | rem | cfg"))
        readyFlag = 1;
      checkStoredSMS();
      smsSweep(true);                   // clean slate: wipe SIM leftovers
      gFirstSweepDone = true;
    } else {
      conPrintln("not registered yet - the READY SMS goes out as soon as CREG=1/5");
    }
  }

  conPrintln("loop running - send Loc / Status / Ping / res / rem from your phone.");
  setPhase("idle");
  hb();                                 // freeze metering starts for this life

#if WATCHDOG
  esp_task_wdt_add(NULL);               // hunt mode: supervise the loop task
#endif
}

void loop() {
  hb();                                 // freeze detector + heartbeat stamp
  wdtFeed();                            // loop task is alive and well
  setPhase("idle");                     // a reset now reports phase: idle
  gpsService();                         // keep the GPS parser fed
  conBootDrain();                       // flush the buffered boot banner

  /* res: the reply SMS has gone out - now restart the MCU */
  if (gSwRestart) {
    gSwRestart = false;
    setPhase("swReset");
    conPrintln("[cmd] res -> ESP.restart()");
    delay(50);
    ESP.restart();
  }

  /* rem: the reply SMS has gone out - hard reset the modem */
  if (gModemResetQueued && !gNeedModemInit) {
    gModemResetQueued = false;
    setPhase("modemReset");
    conPrintln("[cmd] rem -> AT+CFUN=1,1");
    String r;
    sendAT("AT+CFUN=1,1", r, 3000);     // modem drops the UART while rebooting
    gNeedModemInit = true;
    gModemResetAt = millis();
    conPrintln("modem reset sent - re-init in 15 s (GPS session untouched)");
  }

  /* rem follow-up AND boot-URC follow-up: the modem had ~15 s to settle */
  if (gNeedModemInit && millis() - gModemResetAt >= MODEM_RESET_SETTLE_MS) {
    gNeedModemInit = false;
    modemReinit();
  }

  /* modem -> console; catch +CMTI (new SMS stored) and boot URCs */
  static String modemLine = "";
  while (sim.available()) {
    char c = (char)sim.read();
    conWrite(c);
    yield();
    if (c == '\n') {
      modemLine.trim();
      if (modemLine.startsWith("+CMTI:")) {
        int i = modemLine.lastIndexOf(',') + 1;
        readViaCMGR(modemLine.substring(i));
      }
      // silent modem reboot detector: after a power dip the modem boots
      // on its own, CMGF/CNMI are factory again and we go DEAF with no
      // error anywhere. These boot URCs are the only warning we get;
      // they schedule the same 15 s re-init the rem command uses.
      if (modemLine.startsWith("RDY") || modemLine.startsWith("+CFUN: 1") ||
          modemLine.startsWith("Call Ready")) {
        conPrintln("[modem] boot URC: " + modemLine + " -> re-init in 15 s");
        if (!gNeedModemInit) { gNeedModemInit = true; gModemResetAt = millis(); }
      }
      modemLine = "";
    } else if (c != '\r') modemLine += c;
  }

#if USB_CONSOLE
  /* console -> modem (plus the W / P / S / G / R / M keys) */
  static String consoleLine = "";
  while (Serial.available()) {
    char c = (char)Serial.read();
    yield();
    if (c == '\n') {
      consoleLine.trim();
      if (consoleLine == "W") {
        sendSMS(MY_PHONE, "GPS Tracker: test SMS - the link works");
      } else if (consoleLine == "P") {
        pulsePWRKEY();
        conPrintln(modemAlive() ? "PWR: modem answers now" : "PWR: still silent");
      } else if (consoleLine == "S") {
        conPrintln("signal: " + String(signalNow()) + "/31   registered: " +
                   (registeredNow() ? "YES" : "NO"));
      } else if (consoleLine == "G") {
        conPrintln(gpsStatusText());
        conPrintln(gpsDiagText());
      } else if (consoleLine == "R") {
        setPhase("swReset");
        conPrintln("[key] R -> ESP.restart()");
        delay(50);
        ESP.restart();
      } else if (consoleLine == "M") {
        gModemResetQueued = true;       // loop top runs CFUN=1,1 (no SMS)
        conPrintln("[key] M -> modem reset queued");
      } else if (consoleLine.length()) {
        sim.print(consoleLine);         // raw AT passthrough
        sim.print("\r");
      }
      consoleLine = "";
    } else if (c != '\r') consoleLine += c;
  }
#endif

  /* heartbeat every 10 s (console) */
  static unsigned long tHb = 0;
  if (millis() - tHb > 10000) {
    tHb = millis();
    conPrintln("[hb] up " + String(millis() / 1000) + " s");
  }

  /* delayed reset report: composed at boot, sent only after 120 s of
   * uptime and only once the modem is registered (retry every 30 s).
   * The old 2 s version made our own report SMS the trigger of the next
   * freeze -> reset -> report -> freeze chain (resets #3 and #4). */
  static unsigned long tRst = 0;
  if (!gStandby && gRstSmsTxt.length() &&
      millis() / 1000UL >= RESET_SMS_DELAY_S &&
      millis() - tRst > 30000UL) {
    tRst = millis();
    if (rstSmsCnt >= 3) {
      gRstSmsTxt = "";                  // report budget spent - stay quiet
    } else if (registeredNow() && sendSMS(MY_PHONE, gRstSmsTxt)) {
      rstSmsCnt++;
      gRstSmsTxt = "";                  // delivered - never send it twice
    }
  }

  /* v21: GPS fix transitions -> events (first fix + fix lost) */
  static bool gpsEvInit = false;
  static bool gpsFixRep = false;
  if (!gpsEvInit) { gpsEvInit = true; gpsFixRep = gFix; }  // boot baseline
  if (gFix != gpsFixRep) {
    gpsFixRep = gFix;
    if (gFix) evAppend("GPS fix OK sat " +
                       String(gLastSats < 0 ? 0 : gLastSats));
    else      evAppend("GPS fix LOST");
  }

  /* v21: flush the event buffer - ONE SMS, >=45 s apart, registered only */
  evFlush();

  /* v23: the ONE-SHOT battery SMS - CRIT(+loc) entering standby, or
   * 'batt back' leaving it. Retried every 5 min ONLY until delivered,
   * then total silence. Owner SMS commands still answered. */
  static unsigned long tBattSms = 0;
  if ((gCritPending || gBackPending) &&
      millis() - tBattSms > BATT_SMS_RETRY_MS) {
    tBattSms = millis();
    String body;
    if (gCritPending)
      body = "!batt CRIT " + String(gVbatMv) +
             "mV - standby; wake at " + String(VBAT_OK_MV) + "mV\n" +
             handleCommand("loc");
    else
      body = "batt back " + String(gVbatMv) + "mV - resumed";
    conPrintln("[batt] one-shot: " + body);
    if (registeredNow() && sendSMS(MY_PHONE, body)) {
      if (gCritPending) { gStandby = true;  conPrintln("[batt] standby ON"); }
      if (gBackPending) { gStandby = false; conPrintln("[batt] standby OFF"); }
      gCritPending = false;
      gBackPending = false;
      gEvBuf = "";
      gEvPend = 0;                    // stale events are moot now
    }
  }

  /* heartbeat SMS: the tracker's pulse when nobody watches a console.
   * From the phone side the arrival pattern tells the whole story:
   * regular pulses = alive; they stop = died right there; sig/reg inside
   * says antenna vs power; boot # climbing = reset loop. 0 = off, and
   * the period is SMS-tunable (hb0..hb120, stored in NVS). */
  if (gHbMinS && !gStandby &&
      millis() - gHbSmsAt >= (unsigned long)gHbMinS * 60000UL) {
    gHbSmsAt = millis();
    setPhase("hbSms");
    if (registeredNow()) {
      int s = signalNow();
      String msg = "hb: sig " + String(s < 0 ? 99 : s) + "/31 reg YES up " +
                   uptimeText() + " boot #" + String(bootCnt) + "  " +
                   freezeText();
      msg += "\n" + battTempText();
      msg += "\n" + gpsStatusText();
      sendSMS(MY_PHONE, msg);
    } else {
      conPrintln("[hb] not registered - pulse skipped this round");
    }
  }

  /* housekeeping every 60 s */
  static unsigned long tStat = 0;
  if (millis() - tStat > 60000) {
    tStat = millis();
    setPhase("hk");
    if (gNeedModemInit) {
      conPrintln("[status] modem reset in progress - housekeeping skipped");
    } else if (gStandby) {
      /* v23 STANDBY: minimum radio - ONLY the CBC poll. No probes, no
       * revive, no insurance ATs, no sweeps, no READY, no heartbeat. */
      setPhase("standby");
      battPoll();
    } else {
      int s = signalNow();
      bool reg = registeredNow();
      if (s < 0 && !reg) {
        // the modem stopped answering AT. One flaky round can happen;
        // two in a row mean it is really gone: one PWRKEY pulse, then a
        // full bounded re-init. This is why setup() may never dead-end.
        gSilentRounds++;
        conPrintln("[hk] modem not answering - revive round " +
                   String(gSilentRounds) + "/2");
        if (gSilentRounds >= 2) {
          gSilentRounds = 0;
          evAppend("!modem not answering - pulse+reinit");
          conPrintln("[hk] PWRKEY pulse + full modem re-init ...");
          pulsePWRKEY();
          modemReinit();
        }
      } else {
        gSilentRounds = 0;
        conPrintln("[status] signal " + String(s) + "/31   registered: " +
                   (reg ? "YES" : "NO"));
        /* v21 event transitions - the FIRST round only sets the
         * baseline (a boot must not spam 'net back' etc.) */
        if (!gEvBaseline) {
          gEvBaseline = true;
        } else {
          if (!reg) gRegLostRounds++; else gRegLostRounds = 0;
          if (!gRegLostState && gRegLostRounds >= 2) {
            gRegLostState = true;
            evAppend("!net LOST - searching (sig " +
                     String(s < 0 ? 99 : s) + "/31)");
          } else if (gRegLostState && reg) {
            gRegLostState = false;
            evAppend("net back - sig " + String(s) + "/31");
          }
          if (s >= 0) {                    // weak-signal zone w/ hysteresis
            if (s < SIG_LOW) { gSigLowRounds++; gSigOkRounds = 0; }
            else if (s >= SIG_OK) { gSigOkRounds++; gSigLowRounds = 0; }
            else { gSigLowRounds = 0; gSigOkRounds = 0; }
            if (!gSigWeakState && gSigLowRounds >= 2) {
              gSigWeakState = true;
              evAppend("!sig weak " + String(s) + "/31 - no TX power headroom");
            } else if (gSigWeakState && gSigOkRounds >= 2) {
              gSigWeakState = false;
              evAppend("sig back " + String(s) + "/31");
            }
          }
          float tc = chipTempC();
          if (tc > -900.0f) {              // temperature hysteresis 60/50
            if (tc >= TEMP_HIGH_C) { gHotRounds++; gCoolRounds = 0; }
            else if (tc <= TEMP_LOW_C) { gCoolRounds++; gHotRounds = 0; }
            else { gHotRounds = 0; gCoolRounds = 0; }
            if (!gTempHotState && gHotRounds >= 2) {
              gTempHotState = true;
              evAppend("!hot " + String((int)tc) + "C die - check enclosure");
            } else if (gTempHotState && gCoolRounds >= 2) {
              gTempHotState = false;
              evAppend("temp back " + String((int)tc) + "C");
            }
          }
        }
        battPoll();
        // cheap insurance: CMGF/CNMI are volatile modem RAM - re-apply
        // every round so even a MISSED boot URC heals within a minute
        String r;
        sendAT("ATE0", r, 2000);
        sendAT("AT+CMGF=1", r, 2000);
        if (sendAT("AT+CNMI=2,1,0,0,0", r, 2000) != "OK")
          sendAT("AT+CNMI=1,1,0,0,0", r, 2000);
        /* v24: READY retry is CAPPED - the old every-round retry could
         * spam one SMS per 60 s forever when the +CMGS confirm is never
         * seen (the delivered-but-FAILED trap from the v19 history). */
        if (reg && !readyFlag &&
            millis() - gReadyAt >
              (gReadyTries < 3 ? READY_RETRY_MS : READY_BACKOFF_MS)) {
          gReadyAt = millis();
          gReadyTries++;
          if (sendSMS(MY_PHONE,
                      "GPS Tracker: READY - cmds: Loc | Status | Ping | res | rem | cfg"))
            readyFlag = 1;
        }
        if (reg) {
          for (int i = 0; i < 3 && checkStoredSMS(); i++) {}
          smsSweep(!gFirstSweepDone);     // first time: DEL ALL, then READ+SENT
          gFirstSweepDone = true;
        }
      }
    }
  }

  delay(2);
}
