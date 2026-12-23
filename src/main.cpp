// ===========================================================================
//  Breezedude Beacon for the SenseCAP T1000-E and the MeshTracker X1
// ---------------------------------------------------------------------------
//  Transmits FANET, FLARM and ADS-L position reports, streams NMEA over
//  Bluetooth LE, can sound vario tones, and is configured entirely from a
//  browser. One firmware for both boards, which it tells apart at start, see
//  board.h. The USB serial
//  port is diagnostic output only.
// ===========================================================================

#include <algorithm>
#include <cstdarg>
#include <Arduino.h>
#include <SPI.h>
#include <TinyGPSPlus.h>
#include <Wire.h>
#include <bluefruit.h>
#include <nrf_gpio.h>

#include "accel.h"
#include "battery.h"
#include "board.h"
#include "ble_link.h"
#include "buzzer.h"
#include "config.h"
#include "flight_state.h"
#include "gnss_filter.h"
#include "rx_cache.h"
#include "proto/ads_l.h"
#include "proto/bits.h"
#include "proto/fanet.h"
#include "proto/flarm.h"
#include "proto/nmea.h"
#include "proto/report.h"
#include "proto/sensor_nmea.h"
#include "radio.h"
#include "neighbours.h"
#include "haptic.h"
#include "sats_in_view.h"
#include "slot_clock.h"
#include "vario_sensors.h"
#include "vario_sound.h"

namespace {

// The protocol layer keeps its own namespace; these are the pieces this file
// works with directly.
namespace nmea = proto::nmea;
using proto::AircraftType;
using proto::Report;
using proto::ReportKind;
using proto::Source;
using proto::Traffic;
using proto::Weather;

Radio       radio;
TinyGPSPlus gps;

uint32_t lastTrackingMs = 0;
uint32_t lastNameMs     = 0;
neighbours::Listener fanetNeighbours;
bool     nameSent       = false;   // since switching on
uint32_t lastStatusMs   = 0;
uint32_t lastMotionMs   = 0;
uint32_t txFlashMs      = 0;

// Where in the UTC second we are, estimated from the arrival of the GNSS
// report, and one timer per transmission that has to hit a slot.
timing::SecondClock utcClock;
timing::SlotTimer   fanetSlot;
timing::SlotTimer   flarmSlot;
timing::SlotTimer   flarmUpperSlot;
timing::SlotTimer   adslSlot;
timing::SlotTimer   ldrSlot;

// Which channel and slot the ADS-L frame of this second has, and what the
// other frames do to make way for it.
timing::AdslSchedule adslSchedule;

// Which channel FLARM and ADS-L are listened for on.
timing::ReceivePlan receivePlan;

// Last idle (no-motion) tracking emission per protocol; see idleTrackingDue().
uint32_t lastIdleFlarmMs = 0;
uint32_t lastIdleFlarmUpperMs = 0;
uint32_t lastIdleAdslMs  = 0;
uint32_t lastIdleLdrMs   = 0;

// The pulse-per-second line of the GNSS receiver, where the board has one.
// The interrupt only notes when the edge came; the main loop hands it to the
// clock, which decides whether it is to be believed (slot_clock.h).
volatile uint32_t ppsEdgeMs    = 0;
volatile uint32_t ppsEdgeCount = 0;
uint32_t          ppsEdgesSeen = 0;
bool              ppsAttached  = false;

void onPpsEdge() {
  ppsEdgeMs = millis();
  ppsEdgeCount = ppsEdgeCount + 1;
}

// ---------------------------------------------------------------------------
//  Diagnostic output on the USB serial port
// ---------------------------------------------------------------------------
//  Only while a terminal has the port open, and never waiting for it: a line
//  that does not fit into the port's buffer is dropped, so a terminal that
//  stops reading cannot hold up the transmit timing. Every line starts with
//  the millisecond counter at the moment it was written. See DEVELOPMENT.md
//  for the lines.
bool debugOpen() { return Serial.dtr() != 0; }

void debugLine(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void debugLine(const char *fmt, ...) {
  if (!debugOpen()) return;
  char buf[200];
  int n = snprintf(buf, sizeof(buf), "%lu ", (unsigned long)millis());
  va_list args;
  va_start(args, fmt);
  const int body = vsnprintf(buf + n, sizeof(buf) - size_t(n) - 2, fmt, args);
  va_end(args);
  if (body < 0) return;
  n += body;
  if (n > int(sizeof(buf)) - 3) n = int(sizeof(buf)) - 3;
  buf[n++] = '\r';
  buf[n++] = '\n';
  if (Serial.availableForWrite() < n) return;
  Serial.write(buf, size_t(n));
  Serial.flush();
}

const char *resultName(Radio::Result r) {
  switch (r) {
    case Radio::Result::Sent:     return "sent";
    case Radio::Result::NoBudget: return "nobudget";
    case Radio::Result::Busy:     return "busy";
    default:                      return "FAILED";
  }
}

// One line per transmission attempt: where in the second it started by this
// device's own clock, how long the radio was occupied, and what came of it.
void debugTx(const char *what, Radio::Result r, uint32_t startMs) {
  if (!debugOpen()) return;
  debugLine("tx %s %s at %lu took %lu radio %d setup %lu listen %lu air %lu", what,
            resultName(r), (unsigned long)utcClock.msIntoSecond(startMs),
            (unsigned long)(millis() - startMs), radio.lastStatus(),
            (unsigned long)radio.lastSetupUs(), (unsigned long)radio.lastListenUs(),
            (unsigned long)radio.lastTxUs());
}

bool shuttingDown = false;
bool wakeConfirmed = false;

// ---------------------------------------------------------------------------
//  Where a start got stuck
// ---------------------------------------------------------------------------
//  A part that does not answer can hold the start up for good: the watchdog
//  resets the device after a minute, the start hangs at the same place again,
//  and from outside it looks dead. So each part of the start leaves its name
//  in a register, and a timer restarts the device when a part takes longer
//  than twenty seconds. The next start knows where the last one stopped, says
//  so on the USB port, and after two in a row does without that part: a beacon
//  without its sensors or without its radio can at least say what is wrong.
enum class Stage : uint8_t {
  None, Board, Config, Battery, Gnss, Sensors, Radio, Bluetooth, Loop
};

void watchdogFeed();   // defined further down, with the watchdog

const char *stageName(Stage s) {
  switch (s) {
    case Stage::Board:     return "board detection";
    case Stage::Config:    return "configuration";
    case Stage::Battery:   return "battery";
    case Stage::Gnss:      return "gnss";
    case Stage::Sensors:   return "sensors";
    case Stage::Radio:     return "radio";
    case Stage::Bluetooth: return "bluetooth";
    case Stage::Loop:      return "main loop";
    default:               return "nothing";
  }
}

Stage   hungStage  = Stage::None;   // where the last start stopped, if it did
uint8_t hungCount  = 0;             // watchdog resets in a row
Stage   skipStage  = Stage::None;   // the part this start does without
bool    stageCleared = false;
uint8_t stageKept    = 0;             // the register as this start found it

// The register survives a restart by software, but not one by the watchdog:
// tried on a T1000-E, it reads zero after that. So the parts of the start that
// can hang are timed by a timer of their own, which restarts the device with
// the register intact, and in a third of the time.
constexpr uint32_t kStageTimeoutS = 20;

void stageTimer(bool on) {
  NRF_TIMER4->TASKS_STOP  = 1;
  NRF_TIMER4->TASKS_CLEAR = 1;
  NRF_TIMER4->EVENTS_COMPARE[0] = 0;
  if (!on) {
    NRF_TIMER4->INTENCLR = TIMER_INTENCLR_COMPARE0_Msk;
    NVIC_DisableIRQ(TIMER4_IRQn);
    return;
  }
  NRF_TIMER4->MODE      = TIMER_MODE_MODE_Timer << TIMER_MODE_MODE_Pos;
  NRF_TIMER4->BITMODE   = TIMER_BITMODE_BITMODE_32Bit << TIMER_BITMODE_BITMODE_Pos;
  NRF_TIMER4->PRESCALER = 9;                                // 31250 a second
  NRF_TIMER4->CC[0]     = kStageTimeoutS * 31250UL;
  NRF_TIMER4->INTENSET  = TIMER_INTENSET_COMPARE0_Msk;
  NVIC_SetPriority(TIMER4_IRQn, 3);                         // above what may hang
  NVIC_ClearPendingIRQ(TIMER4_IRQn);
  NVIC_EnableIRQ(TIMER4_IRQn);
  NRF_TIMER4->TASKS_START = 1;
}

// The register is the SoftDevice's once that runs.
void retainedWrite(uint8_t value) {
  uint8_t sd = 0;
  (void)sd_softdevice_is_enabled(&sd);
  if (sd) {
    sd_power_gpregret_clr(1, 0xFF);
    sd_power_gpregret_set(1, value);
  } else {
    NRF_POWER->GPREGRET2 = value;
  }
}

// Low four bits the stage, the three above them the resets in a row.
void enterStage(Stage s) {
  retainedWrite(uint8_t(uint8_t(s) | (hungCount << 4)));
  // Not while waiting for the button or a cable, which may take for ever, and
  // not in the main loop, which the watchdog looks after.
  stageTimer(s == Stage::Board || s == Stage::Config || s == Stage::Sensors ||
             s == Stage::Radio || s == Stage::Bluetooth);
}

bool skipping(Stage s) { return skipStage == s; }

// First thing in setup(). The reset reason comes from the core, which has
// read and cleared the register by then.
void stageBegin() {
  const bool    watchdog = (readResetReason() & POWER_RESETREAS_DOG_Msk) != 0;
  const bool    software = (readResetReason() & POWER_RESETREAS_SREQ_Msk) != 0;
  const uint8_t kept     = uint8_t(NRF_POWER->GPREGRET2);
  const Stage   last     = Stage(kept & 0x0F);
  stageKept = kept;
  if (watchdog) {
    // The register is lost with this one. The start has its own timer, so it
    // was the main loop.
    hungStage = Stage::Loop;
    hungCount = 1;
  } else if (software && (last == Stage::Board || last == Stage::Config ||
                          last == Stage::Sensors || last == Stage::Radio ||
                          last == Stage::Bluetooth)) {
    // Nothing restarts the device on purpose in the middle of these.
    hungStage = last;
    hungCount = uint8_t(((kept >> 4) & 0x07) + 1);
    if (hungCount > 7) hungCount = 7;
    // Bluetooth is not among them: too much of the rest talks to it.
    const bool optional = hungStage == Stage::Sensors || hungStage == Stage::Radio;
    if (hungCount >= 2 && optional) skipStage = hungStage;
  }
  enterStage(Stage::Board);
}

// After a start that hung: a red flicker, and a line on the USB port for
// whoever opens it within a few seconds. Later than this the start may hang
// again before anything can be said.
void stageReport() {
  if (hungStage == Stage::None) return;
  const uint32_t start = millis();
  uint8_t said = 0;
  while (millis() - start < 6000 && said < 3) {
    watchdogFeed();
    digitalWrite(board().ledRed, ((millis() / 80) & 1) ? HIGH : LOW);
    if (Serial.dtr()) {
      Serial.printf("\r\nWatchdog : the last start hung in '%s', %u in a row%s%s\r\n",
                    stageName(hungStage), unsigned(hungCount),
                    skipStage != Stage::None ? "; starting without " : "",
                    skipStage != Stage::None ? stageName(skipStage) : "");
      Serial.flush();
      ++said;
      delay(700);
    }
    delay(20);
  }
  digitalWrite(board().ledRed, LOW);
}

// Half a minute of running clears the count: the next watchdog reset is a
// first one again.
void stageTick() {
  if (stageCleared || millis() < 30000) return;
  stageCleared = true;
  hungCount    = 0;
  enterStage(Stage::Loop);
}

// Everything transmitted comes from the filter rather than straight from the
// parser, so a jump or an altitude spike never reaches the air. Its climb rate
// comes from the smoothed altitude and is what a board without a barometer
// reports; see reportedClimb().
gnss::Filter gnssFilter;

// Whether the device is walking or flying. FANET states this outright with two
// different frame types and ADS-L with a flag, so it has to be decided rather
// than guessed separately in each of them.
flight::Detector flightState;

// Debugging aid, switched from the page: transmit as if flying, so that
// receivers which hide aircraft on the ground can be tested on the ground. Not
// stored, so it ends with the next restart or when the device is switched off.
bool forceAir = false;

// What is transmitted, as opposed to what the detector found.
bool sendAsAirborne() { return forceAir || flightState.airborne(); }

// Keys on the USB serial port that change what the device does, for testing
// on the bench: see debugCommands(). Not in a release build, where whatever
// arrives on that port is thrown away unread: anything may be plugged into a
// USB socket, and a stray character must not be able to make a beacon report
// a flight or invent traffic. Built in with -DBENCH_KEYS=1, which is what the
// environment t1000e-bench in platformio.ini does.
#ifndef BENCH_KEYS
#define BENCH_KEYS 0
#endif

#if BENCH_KEYS
// The FLARM format for this session, in place of the configured one. -1
// leaves the configuration in charge.
int8_t flarmFormatOverride = -1;
#endif

// A fix older than this is stale. The receiver reports once a second, so this
// tolerates a few missed messages before the fix counts as lost.
constexpr uint32_t kFixMaxAgeMs = 4000;

// A fix that drops out for a second or two is normal and says nothing worth
// interrupting a pilot for. Only a loss that lasts is announced, and only such
// a loss makes the return worth announcing either.
constexpr uint32_t kFixLossGraceMs = 10000;

// Sea level above the WGS84 ellipsoid, as the receiver reports it. FLARM and
// ADS-L altitudes are above the ellipsoid, everything else here is above sea
// level, a difference of 45 to 50 m around the Alps.
float geoidM = 0.0f;

// When the last position sentence arrived, and whether the receiver reports
// more often than once a second (it is asked to, see kGnssSetup).
uint32_t lastFixMs     = 0;
uint32_t lastSubSecondFixMs = 0;

// Assembles complete NMEA sentences so they can be forwarded intact.
char    nmeaLine[100];
uint8_t nmeaLen = 0;
bool    nmeaTooLong = false;   // the line being read did not fit and is dropped

uint8_t lowVoltageStrikes = 0;
bool    lastFrameWasV7    = false;

SatsInView satsView;

#if BENCH_KEYS
uint32_t benchPressMs  = 0;    // a press asked for over USB, 0 for none
uint32_t benchPressFor = 0;    // and how long it lasts
bool     showGsv       = false;
uint8_t  fakeNeighbours = 0;   // devices to pretend to hear, see debugCommands

// Compares receiving with the 16 bits FLARM and ADS-L share against receiving
// with the whole sync word of one of them (key w). The three take turns, in
// phases that hold whole blocks of the receive plan, so each spends the same
// time on each channel and hears the same senders from the same place.
struct RxTest {
  static constexpr uint32_t kPhaseMs = 20000;   // five blocks of four seconds
  struct Counts {
    uint32_t ms;                    // time listened for
    uint32_t flarm, flarmOk;        // frames recognised, and those decoded
    uint32_t adsl, adslOk;
    uint32_t falseSyncs;
    int32_t  rssiSum;               // of the decoded ones
  };
  bool     on      = false;
  bool     started = false;         // the first phase waits for a slot 0
  uint8_t  phase   = 0;
  uint32_t sinceMs = 0;
  uint32_t falseAt = 0;             // Radio::falseSyncCount() when it began
  Counts   counts[3] = {};
};
RxTest rxTest;
constexpr Radio::Mode kRxTestModes[] = {Radio::Mode::FlarmAdsl, Radio::Mode::Flarm,
                                        Radio::Mode::Adsl};
#endif

bool buttonPressed() {
#if BENCH_KEYS
  if (benchPressMs && millis() - benchPressMs < benchPressFor) return true;
#endif
  return digitalRead(PIN_BUTTON) == HIGH;
}

// ---------------------------------------------------------------------------
//  LED effects
// ---------------------------------------------------------------------------
//  Software PWM at roughly 260 Hz. The hardware PWM block belongs to the
//  buzzer, and this way the LED stays a plain output afterwards.
//  Returns false if `requireButton` is set and the button was released early.
bool fadeGreen(uint8_t from, uint8_t to, uint16_t ms, bool requireButton) {
  const uint32_t start = millis();
  for (;;) {
    const uint32_t elapsed = millis() - start;
    if (elapsed >= ms) break;
    if (requireButton && !buttonPressed()) return false;

    int duty = int(from) + (int(to) - int(from)) * int32_t(elapsed) / int32_t(ms);
    duty = constrain(duty, 0, 255);

    digitalWrite(board().ledRed, ((elapsed % 160) < 40) ? HIGH : LOW);
    if (duty)       { digitalWrite(board().ledGreen, HIGH); delayMicroseconds(duty * 15); }
    if (duty < 255) { digitalWrite(board().ledGreen, LOW);  delayMicroseconds((255 - duty) * 15); }
  }
  digitalWrite(board().ledRed, LOW);
  return true;
}

void melodyFix()   { beep(1175, 90); beep(1568, 180); }
// The same two notes the other way round, so losing the fix is recognisable
// as the opposite of gaining it without having to be learned separately.
void melodyFixLost() { beep(1568, 90); beep(1175, 220); }
// Deliberately unlike any of the others: a device asking for permission should
// not be mistaken for one reporting a fix.
void melodyAskPairing() {
  for (uint8_t i = 0; i < 2; ++i) { beep(1319, 70); delay(60); beep(988, 70); delay(140); }
}
void feel(haptic::Effect e) { if (cfg.haptic) haptic::play(e); }

void melodyPaired() { beep(988, 70); beep(1319, 70); beep(1760, 160); }
void melodyOn()    { beep(880, 80); beep(1175, 80); beep(1568, 150); }
// A cable plugged into or pulled out of a device that is switched off. Short,
// because nothing else happens: up for in, down for out.
void melodyPlugged()   { beep(1047, 60); beep(1319, 90); }
void melodyUnplugged() { beep(1319, 60); beep(1047, 90); }
void melodyRefuse(){ beep(300, 260); delay(70); beep(240, 420); }

void melodyLowBattery() {
  const uint8_t v = cfg.buzzerVol;
  beep(587, 220);
  beep(523, 220);
  beep(466, 260);
  // A falling slide, which needs the tone to keep running while the frequency
  // changes rather than a sequence of separate beeps.
  for (uint16_t f = 440; f > 175; f -= 11) { toneOn(f, v); delay(24); }
  toneOff();
  delay(120);
  for (uint16_t f = 196; f > 147; f -= 4) { toneOn(f, v); delay(30); }
  toneOff();
}

void shutdownIndication() {
  shuttingDown = true;
  feel(haptic::Effect::Off);                 // runs on its own, along with the tones
  constexpr uint16_t notes[3] = {1568, 1175, 784};
  constexpr uint16_t spans[3] = {160, 160, 320};
  constexpr uint16_t total    = 640;

  uint16_t done = 0;
  for (int i = 0; i < 3; ++i) {
    toneOn(notes[i], cfg.buzzerVol);
    const uint8_t from = uint8_t(255 - uint32_t(done) * 255 / total);
    done = uint16_t(done + spans[i]);
    const uint8_t to = uint8_t(255 - uint32_t(done) * 255 / total);
    fadeGreen(from, to, spans[i], false);
  }
  toneOff();
  digitalWrite(board().ledGreen, LOW);
  digitalWrite(board().ledRed, LOW);
}

// ---------------------------------------------------------------------------
//  Pins
// ---------------------------------------------------------------------------
//  The level is written before the pin becomes an output. The core sets every
//  output latch high on start-up, so the other way round a supply enable would
//  pulse on for a moment each time the device wakes.
void driveOutput(uint8_t pin, uint8_t level) {
  digitalWrite(pin, level);
  pinMode(pin, OUTPUT);
}

// Hands a line to one of the internal pull resistors. Used for everything that
// has to hold a level while the device is off: a pulled input stays as it is
// through the wake-up reset, where a driven output would be forced high by the
// core before setup() gets to it, and the resistor bounds what can flow into a
// chip that has no supply.
void holdWithPull(uint8_t pin, bool high) {
  if (pin >= PINS_COUNT) return;             // not on this board
  nrf_gpio_cfg_input(g_ADigitalPinMap[pin],
                     high ? NRF_GPIO_PIN_PULLUP : NRF_GPIO_PIN_PULLDOWN);
}

// Input buffer disconnected: draws nothing whatever the line does.
void releasePin(uint8_t pin) {
  if (pin < PINS_COUNT) nrf_gpio_cfg_default(g_ADigitalPinMap[pin]);
}

// Everything the board needs before any peripheral is started. The GNSS
// receiver is left exactly as it was while the device was off, with only its
// backup supply on, so that a press that does not lead to a start does not
// disturb it.
void boardInit() {
  const Board &b = board();
  driveOutput(b.batteryAdcEnable, LOW);
  driveOutput(b.flashPower, LOW);
  driveOutput(b.sensorPower, HIGH);
  driveOutput(b.buzzerEnable, HIGH);
  driveOutput(b.hapticEnable, LOW);
  driveOutput(b.rtcPower, LOW);
  driveOutput(PIN_BUZZER, LOW);
  driveOutput(b.ledGreen, LOW);
  driveOutput(b.ledRed, LOW);
  driveOutput(b.ledBlue, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLDOWN);         // the button is active high
  if (b.chargingPin != kNoPin) pinMode(b.chargingPin, INPUT_PULLUP);
  if (b.chargedPin != kNoPin) pinMode(b.chargedPin, INPUT_PULLUP);
  if (b.usbDetectPin != kNoPin) pinMode(b.usbDetectPin, INPUT);

  driveOutput(board().gnssEnable, LOW);
  driveOutput(board().gnssReset, LOW);
  driveOutput(board().gnssWakeInt, LOW);
  driveOutput(board().gnssSleepInt, HIGH);
  driveOutput(board().gnssBackup, HIGH);
}

// ---------------------------------------------------------------------------
//  Watchdog
// ---------------------------------------------------------------------------
//  Nothing else gets the device out of a hang. The button is read by the same
//  loop that would be stuck, and neither the button nor plugging in USB resets
//  the chip unless it is in system-off, so a stuck device looks dead while it
//  empties the battery.
//
//  The watchdog stops by itself in system-off and the bootloader feeds it, so
//  it gets in the way of neither. It cannot be stopped or reconfigured once it
//  runs and it survives a soft reset, which is why it is only set up when it
//  is not running yet.
constexpr uint32_t kWatchdogSeconds = 60;

void watchdogFeed() {
  // All eight reload registers, in case other firmware started it with a
  // different one enabled before this one was installed.
  for (uint8_t i = 0; i < 8; ++i) NRF_WDT->RR[i] = WDT_RR_RR_Reload;
}

void watchdogStart() {
  if (!(NRF_WDT->RUNSTATUS & WDT_RUNSTATUS_RUNSTATUS_Msk)) {
    NRF_WDT->CONFIG = (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) |
                      (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
    NRF_WDT->CRV    = kWatchdogSeconds * 32768UL - 1UL;
    NRF_WDT->RREN   = WDT_RREN_RR0_Msk;
    NRF_WDT->TASKS_START = 1;
  }
  watchdogFeed();
}

// ---------------------------------------------------------------------------
//  Battery
// ---------------------------------------------------------------------------
//  The divider is fed from the sensor supply, which the board's own firmware
//  switches on for the duration of a measurement and off again. Left on it
//  also powers the thermistor and the light sensor, several hundred microamps
//  for nothing. The voltage is therefore sampled every few seconds and
//  everything else reads the stored value.
constexpr uint32_t kBatteryPeriodMs = 10000;
constexpr uint32_t kSensorSettleMs  = 30;

float    batteryVolts     = 0.0f;
bool     batteryValid     = false;
uint32_t batterySampledMs = 0;
uint32_t sensorOnSinceMs  = 0;      // non-zero while the supply is settling

// Requires the sensor supply to be on and settled.
float readBatteryPin() {
  analogReadResolution(12);
  analogReference(AR_INTERNAL_3_0);
  analogSampleTime(40);              // the divider is a high impedance source
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 4; ++i) sum += analogRead(PIN_BAT_ADC);
  return (float(sum) / 4.0f * 3.0f / 4096.0f) * 2.0f;      // 1:2 divider
}

// Blocking variant for start-up, where the answer decides what happens next.
float measureBattery() {
  digitalWrite(board().batteryAdcEnable, HIGH);
  delay(kSensorSettleMs);
  batteryVolts = readBatteryPin();
  digitalWrite(board().batteryAdcEnable, LOW);
  batterySampledMs = millis();
  batteryValid     = true;
  sensorOnSinceMs  = 0;
  return batteryVolts;
}

// Non-blocking variant for the main loop.
void batteryTick() {
  const uint32_t now = millis();
  if (sensorOnSinceMs) {
    if (now - sensorOnSinceMs < kSensorSettleMs) return;
    batteryVolts = readBatteryPin();
    digitalWrite(board().batteryAdcEnable, LOW);
    batterySampledMs = now;
    batteryValid     = true;
    sensorOnSinceMs  = 0;
  } else if (!batteryValid || now - batterySampledMs >= kBatteryPeriodMs) {
    digitalWrite(board().batteryAdcEnable, HIGH);
    sensorOnSinceMs = now ? now : 1;
  }
}

uint8_t batteryPercent(float volts) {
  return battery::percentFromMillivolts(uint16_t(volts * 1000.0f + 0.5f), board().batteryCurve);
}

// USB presence straight from the hardware register, which avoids guessing the
// polarity of the charger status pins.
bool usbPresent() {
  return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
}

// The X1's charger: its two status lines are open drain, pulled to ground
// while the state holds. -1 where the board has none.
int8_t chargeState() {
  const Board& b = board();
  if (b.chargingPin == kNoPin || b.chargedPin == kNoPin) return -1;
  if (digitalRead(b.chargedPin) == LOW) return 2;
  if (digitalRead(b.chargingPin) == LOW) return 1;
  return 0;
}

bool usbLine() {
  const uint8_t p = board().usbDetectPin;
  return p != kNoPin && digitalRead(p) == HIGH;
}

bool batteryBelowCutoff() {
  if (cfg.lowVoltMv == 0 || !batteryValid) return false;
  if (usbPresent()) return false;            // charging, do not interfere
  return batteryVolts * 1000.0f < float(cfg.lowVoltMv);
}

// ---------------------------------------------------------------------------
//  Power off
// ---------------------------------------------------------------------------
//  True system-off draws a few microamps. It is left through the button, by the
//  GPIO detect logic, or by a cable being plugged in, which the chip detects
//  on its own. Either way waking is a reset, so setup() runs again.
//
//  What the rest of the board draws meanwhile depends entirely on the state
//  its lines are left in, and the processor being off does not help with that:
//  pin configuration is retained. Every line that reaches a part without
//  supply is a path into it through that part's protection diodes. The states
//  below follow the board manufacturer's own firmware and the other firmware
//  known to run on it.

//  Left in the retained register when a power-off did not take effect, so the
//  next start can do it again before the SoftDevice is up. Deliberately none
//  of the values the bootloader looks for, which it passes through untouched.
constexpr uint32_t kPowerOffRetryMagic = 0x5A;

//  Tells the bootloader to start the application without looking for a reason
//  to stay in update mode first.
constexpr uint32_t kBootloaderSkipMagic = 0x6D;

void gnssStop(bool keepBackup);              // defined with the rest of GNSS

bool i2cUp = false;

void i2cStart() {
  if (i2cUp) return;
  Wire.setPins(board().i2cSda, board().i2cScl);
  Wire.begin();
  i2cUp = true;
}

// The motor is started as soon as it is first needed: the wake tones play
// before the sensors are, and the vibration belongs to them.
void hapticStart() {
  if (haptic::present()) return;
  i2cStart();
  haptic::begin(board().hapticEnable);
}

void waitForButtonRelease() {
  const uint32_t start = millis();
  while (buttonPressed() && millis() - start < 15000) delay(10);
  delay(150);
  while (buttonPressed() && millis() - start < 15000) delay(10);
}

// Puts every part of the board into the state it should have while off.
void shutDownBoard() {
  gnssStop(cfg.gnssVrtc);
  // Putting the radio to sleep means starting it, which is what hung.
  if (!skipping(Stage::Radio)) radio.shutdown();

  // Sensors. Starting the bus enabled the pull-ups on both of its lines, and
  // with the sensors unpowered they would go on feeding them through their
  // inputs, so the lines are let go before the supply.
  varioSound.stop();
  if (i2cUp) varioSensors.sleep();
  if (i2cUp) Wire.end();
  i2cUp = false;
  releasePin(board().i2cSda);
  releasePin(board().i2cScl);
  holdWithPull(board().sensorPower, false);

  holdWithPull(board().batteryAdcEnable, false);
  holdWithPull(board().flashPower, false);

  HwPWM2.stop();
  holdWithPull(PIN_BUZZER, false);
  holdWithPull(board().buzzerEnable, false);
  holdWithPull(board().ledGreen, false);
  holdWithPull(board().ledRed, false);
  holdWithPull(board().ledBlue, false);
  holdWithPull(board().hapticEnable, false);
  holdWithPull(board().rtcPower, false);
  releasePin(board().gnssPps);
}

void detachButton();

void armButtonWake() {
  detachButton();
  NRF_P0->LATCH = 0xFFFFFFFF;                // clear stale detect state
  NRF_P1->LATCH = 0xFFFFFFFF;
  nrf_gpio_cfg_sense_input(g_ADigitalPinMap[PIN_BUTTON],
                           NRF_GPIO_PIN_PULLDOWN, NRF_GPIO_PIN_SENSE_HIGH);
}

//  Powering off must not fail quietly. A device left in system-on with the CPU
//  parked cannot be reached by the button, because GPIO sense only resets the
//  chip out of system-off, nor by plugging in USB, because VBUS does the same.
//  It looks dead and only a forced reset brings it back. Every path here
//  therefore ends in system-off or in a reset.
void powerOffNow() {
  uint8_t sdEnabled = 0;
  (void)sd_softdevice_is_enabled(&sdEnabled);

  if (sdEnabled) {
    sd_power_gpregret_clr(0, 0xFF);
    sd_power_gpregret_set(0, kBootloaderSkipMagic);

    // Documented to return only when the chip did not power off.
    sd_power_system_off();

    // The POWER peripheral belongs to the SoftDevice while it runs, so writing
    // SYSTEMOFF straight into the register is ignored. Take it back first.
    sd_softdevice_disable();
  }

  NRF_POWER->GPREGRET  = kBootloaderSkipMagic;
  NRF_POWER->SYSTEMOFF = 1;
  __DSB();
  delay(50);

  // Still running. Ask the next start to power off before the SoftDevice comes
  // up, where the write cannot be refused, and reset into it. A device that
  // reboots is recoverable; one parked in system-on is not.
  NRF_POWER->GPREGRET = kPowerOffRetryMagic;
  NVIC_SystemReset();
}

void enterSystemOff() {
  watchdogFeed();
  haptic::end();

  // The session ends here: persist whatever the client changed, so an
  // ungraceful disconnect cannot lose the configuration.
  cfgSaveIfDirty();

  // Off is a state to return to. Whatever restarts the chip next, a cable
  // going in or the supply dipping as one comes out, must not switch the
  // device on by itself.
  cfgSetPowerIntent(false);

  // Wait for release first. The wake condition is a level, not an edge: going
  // to sleep with the button still down satisfies it immediately and the
  // device wakes straight back up.
  waitForButtonRelease();

  shutDownBoard();

  // Shutting the receiver down properly takes over a second, long enough for
  // the button to have been pressed again.
  waitForButtonRelease();
  watchdogFeed();

  // With a cable in, the device does not go into system-off. Pulling the
  // cable out has to be noticed, to acknowledge it, and system-off does not
  // notice it. Restarting goes to the charging state instead, see
  // chargingIdle(), with every part already switched off.
  if (usbPresent()) NVIC_SystemReset();

  armButtonWake();
  powerOffNow();                             // never returns
}

// Second attempt for a power-off that did not take effect, run early in
// setup() while the SoftDevice is still down. If even this is refused, which
// in practice means a debugger is attached, starting up normally is the
// recoverable outcome and parking here is not.
void retryPowerOff() {
  waitForButtonRelease();
  shutDownBoard();
  waitForButtonRelease();
  armButtonWake();

  NRF_POWER->GPREGRET  = kBootloaderSkipMagic;
  NRF_POWER->SYSTEMOFF = 1;
  __DSB();
  delay(100);

  NRF_POWER->GPREGRET = 0;
  boardInit();
}

bool waitForButton(bool wantPressed, uint32_t timeoutMs) {
  const uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    if (buttonPressed() == wantPressed) return true;
    delay(10);
  }
  return false;
}

// Two stage wake, so the device cannot switch itself on in a pocket:
// the press that started it, a release, then a deliberate hold. Returns false,
// with buzzer and LEDs off again, when the gesture was not completed.
bool wakeGesture() {
  beep(1200, 100);

  if (!waitForButton(false, 2000)) return false;
  delay(50);
  // 800 ms here was reported as hard to hit on an X1.
  if (!waitForButton(true, 1500)) return false;

  constexpr uint16_t notes[3] = {880, 1175, 1568};
  constexpr uint16_t hold     = 510;

  if (cfg.haptic) { hapticStart(); feel(haptic::Effect::On); }

  for (int i = 0; i < 3; ++i) {
    toneOn(notes[i], cfg.buzzerVol);
    const uint8_t from = uint8_t(uint32_t(i) * 255 / 3);
    const uint8_t to   = uint8_t(uint32_t(i + 1) * 255 / 3);
    if (!fadeGreen(from, to, hold / 3, true)) {
      toneOff();
      digitalWrite(board().ledGreen, LOW);
      digitalWrite(board().ledRed, LOW);
      return false;
    }
  }
  toneOff();
  digitalWrite(board().ledGreen, HIGH);
  wakeConfirmed = true;
  return true;
}

void confirmWake() {
  if (!wakeGesture()) enterSystemOff();
}

// ---------------------------------------------------------------------------
//  Charging while switched off
// ---------------------------------------------------------------------------
//  The battery charges by itself. The firmware stays out of the way and
//  watches for two things: the cable coming out, which ends in system-off,
//  and the wake gesture, which switches the device on as if it had not been
//  charging. Nothing else is started, no GNSS, radio or Bluetooth, and the
//  LEDs stay dark. The processor is awake for this, on USB power.
constexpr uint32_t kUnplugSettleMs = 300;

void chargingIdle(bool announce) {
  if (announce) melodyPlugged();

  bool     unplugged = false;
  uint32_t unpluggedMs = 0;
  for (;;) {
    watchdogFeed();

    if (usbPresent()) {
      unplugged = false;
    } else if (!unplugged) {
      unplugged   = true;
      unpluggedMs = millis();
    } else if (millis() - unpluggedMs >= kUnplugSettleMs) {
      melodyUnplugged();
      enterSystemOff();                      // never returns: the cable is out
    }

    if (buttonPressed()) {
      if (wakeGesture()) return;
      waitForButtonRelease();
    }
#if BENCH_KEYS
    while (Serial.available() > 0) {
      if (Serial.read() == 'o') return;      // switched on from the bench
    }
#endif
    delay(20);
  }
}

// ---------------------------------------------------------------------------
//  GNSS
// ---------------------------------------------------------------------------
//  The AG3335 is an Airoha part and takes the $PAIR command set. It tolerates
//  some of the older MediaTek $PMTK sentences but not all of them, and a
//  command it does not understand is silently ignored.
//
//  The sequence follows the driver in the board manufacturer's own firmware:
//
//    start   main supply on, a short pulse on the RTC interrupt line to bring
//            the receiver out of its backup mode, then the command that stops
//            it from dozing between fixes, repeated for a second because the
//            first ones are lost while it is still asleep
//    stop    allow sleep again, send it into backup mode, and only then take
//            the main supply away
//
//  Backup mode is what makes the next fix quick: the receiver keeps its clock
//  and what it knows about the satellites on the backup supply. Cutting the
//  main supply without asking for it first leaves that to chance.

// Command with a NMEA checksum, so a corrupted line is rejected instead of
// half-executed.
void gnssSend(const char *sentence) {
  uint8_t sum = 0;
  for (const char *p = sentence + 1; *p; ++p) sum ^= uint8_t(*p);
  char buf[56];
  snprintf(buf, sizeof(buf), "%s*%02X\r\n", sentence, sum);
  Serial1.print(buf);
}

// Nothing here is saved to the receiver's own memory ($PAIR513): the settings
// are applied on every start, so the module is in a known state regardless of
// what any previous firmware left behind.
const char *const kGnssSetup[] = {
    // Four constellations rather than GPS alone. More satellites in view is
    // what makes the difference to time to first fix and to holding a fix
    // under a wing.     GPS GLO GAL BDS QZSS NAVIC
    //
    // The receiver restarts when it gets this command, and forgets what came
    // just before or after it, the lock against sleeping included. So it is
    // only sent when the receiver is not searching for all four already, see
    // GnssPhase::Query, and everything else is sent after the restart.
    "$PAIR066,1,1,1,1,0,0",

    // Four positions a second. ADS-L may carry a position at most 500 ms old
    // (spec G.1.16), and its slots begin 600 and 860 ms after the second:
    // with one fix a second, every frame would be too old.
    "$PAIR050,250",

    // Only the sentences that are actually read: position on every fix, and
    // the satellites in view, for the LED, once a second.
    "$PAIR062,0,1",   // GGA on
    "$PAIR062,1,0",   // GLL off
    "$PAIR062,2,0",   // GSA off
    "$PAIR062,3,4",   // GSV every fourth fix
    "$PAIR062,4,1",   // RMC on
    "$PAIR062,5,0",   // VTG off
    "$PAIR062,6,0",   // ZDA off
};
constexpr uint8_t kGnssSetupCount = sizeof(kGnssSetup) / sizeof(kGnssSetup[0]);

// For a board with a pulse-per-second line: a pulse of 100 ms while the
// receiver has a 3D fix, which is when its edge is aligned to UTC. Sent on
// every start, like the rest, so that the line does not depend on what the
// module was delivered with. The command is from the protocol specification
// of Quectel's modules on the same chip; not tried on a device.
const char *const kGnssPpsSetup = "$PAIR752,2,100";

constexpr uint8_t  kGnssLockRepeats  = 25;
constexpr uint32_t kGnssCommandGapMs = 40;

// The receiver answers every command with $PAIR001,<command>,<result>. A
// setting only counts once that answer is in: sent blind, the whole list was
// seen to go unheard on some starts, leaving the receiver at one fix a second
// with its default sentences. A command without an answer is sent again.
constexpr uint32_t kGnssAckWaitMs     = 300;
// The constellations are answered after the restart they cause, some 300 ms
// later. Sent again before that answer is in, the command causes the next
// restart, and so on until the tries are used up.
constexpr uint32_t kGnssSearchWaitMs  = 2000;
constexpr uint8_t  kGnssSetupTries    = 10;
constexpr int8_t   kGnssNoAnswer      = -1;
constexpr int      kGnssAckProcessing = 1;   // result 1: wait for the next one

int8_t  gnssSetupResult[kGnssSetupCount + 1];   // 0 is success, see the banner
uint8_t gnssSetupSent[kGnssSetupCount + 1];     // how often each was sent
uint8_t gnssSetupTried  = 0;                    // times the current one was sent
int     gnssAckCommand  = -1;                   // the last answer seen
int     gnssAckResult   = -1;

// Bringing the receiver up takes about two seconds of mostly waiting, so it
// is stepped from the main loop instead of holding up the start.
enum class GnssPhase : uint8_t {
  Off, PowerUp, WakePulse, Settle, LockSleep, Query, Setup, Verify, Running, PowerDown
};

// A receiver that is not told to stay awake ($PAIR382) within about a second
// of starting goes to sleep. It still reports once a second then, but hears
// nothing for some twelve seconds. Measured on a T1000-E: talked to from 0.1 s
// after power-up it heard every one of 10 starts, talked to from 1 s on, 3.
// Up to 0.5.2 the receiver was switched on early in setup(), which then went
// on for a second with the radio, Bluetooth and the melody. One start in four
// sent all settings to a receiver that did not hear them, and it stayed at
// one fix a second for the whole session.
//
// Hence: the receiver is started last, so that the loop can talk to it at
// once. It restarts on the command that sets the constellations, and has to
// be told again to stay awake as soon as it answers. It is asked what it
// searches for ($PAIR067) first, and the command only sent when needed. One
// that does not hear is switched off and on rather than talked to blindly.
// The fix rate is read back at the end ($PAIR051), and a receiver that is
// found at one fix a second later on is set up again.
constexpr uint8_t  kGnssDeafTries   = 3;       // times it is switched off and on
constexpr uint8_t  kGnssQueryTries  = 4;
// The fix intervals to ask for, best first. An X1 was seen to refuse 250 ms
// (result 2) and stay at one fix a second; whether it takes 500 is not known.
const char *const kGnssRates[]     = {"$PAIR050,250", "$PAIR050,500"};
constexpr uint16_t kGnssRateMsOf[] = {250, 500};
constexpr uint8_t  kGnssRateCount  = 2;
uint8_t gnssRateChoice = 0;
constexpr uint8_t  kGnssRateRounds  = 3;
constexpr uint32_t kGnssSlowAfterMs = 15000;   // a second apart for this long
constexpr uint8_t  kGnssRecoveries  = 3;       // per session, then it is left

int      gnssSearch[4]      = {-1, -1, -1, -1};   // GPS, GLONASS, Galileo, BeiDou
bool     gnssSearchSent     = false;   // the constellations were set this start
int      gnssRateMs         = -1;      // fix interval as the receiver states it
uint8_t  gnssQueryTried     = 0;
uint8_t  gnssDeaf           = 0;       // starts in a row in which it did not hear
uint8_t  gnssRateRound      = 0;
uint8_t  gnssRecovered      = 0;       // times it was set up again
uint32_t gnssRunningSinceMs = 0;

// A receiver that runs sends sentences all the time, with a fix or without.
// One that has sent nothing for this long has stopped, and nothing but taking
// its supply away brings it back. Without this the device sat there with a
// dead receiver until somebody switched it off and on.
constexpr uint32_t kGnssSilenceMs   = 10000;
constexpr uint32_t kGnssPowerDownMs = 500;
uint32_t lastGnssByteMs = 0;
uint16_t gnssRestarts   = 0;

GnssPhase gnssPhase   = GnssPhase::Off;
uint32_t  gnssPhaseMs = 0;
uint8_t   gnssStep    = 0;
bool      gnssUartUp  = false;

// What became of each setting: its command number and the receiver's result,
// 0 for done and -1 for no answer at all, and after an x how often it had to
// be sent when once was not enough.
void formatGnssSetup(char *out, size_t cap) {
  size_t n = 0;
  out[0] = '\0';
  const uint8_t steps = kGnssSetupCount + (board().gnssPps != kNoPin ? 1 : 0);
  for (uint8_t i = 0; i < steps && n + 14 < cap; ++i) {
    const char *command = i < kGnssSetupCount ? kGnssSetup[i] : kGnssPpsSetup;
    n += size_t(snprintf(out + n, cap - n, "%s%03d:%d", i ? " " : "", atoi(command + 5),
                         gnssSetupResult[i]));
    if (gnssSetupSent[i] > 1 && n + 5 < cap) {
      n += size_t(snprintf(out + n, cap - n, "x%u", gnssSetupSent[i]));
    }
  }
  // The fix interval the receiver states, -1 if it did not say, and how often
  // it had to be set up again while running.
  if (n + 24 < cap) {
    n += size_t(snprintf(out + n, cap - n, " rate:%d", gnssRateMs));
    if (gnssRecovered) n += size_t(snprintf(out + n, cap - n, " again:%u", gnssRecovered));
  }
}

void debugGnssSetup() {
  char text[160];
  formatGnssSetup(text, sizeof(text));
  debugLine("gnss setup %s", text);
}

void gnssEnter(GnssPhase phase) {
  gnssPhase   = phase;
  gnssPhaseMs = millis();
  gnssStep    = 0;
}

void gnssStart() {
  driveOutput(board().gnssBackup, HIGH);
  driveOutput(board().gnssReset, LOW);            // high holds the receiver in reset
  driveOutput(board().gnssSleepInt, HIGH);
  driveOutput(board().gnssWakeInt, LOW);
  // Driven by the receiver. Left floating it picks up noise.
  pinMode(board().gnssResetOut, INPUT_PULLUP);

  Serial1.setPins(PIN_GNSS_MCU_RX, PIN_GNSS_MCU_TX);
  Serial1.begin(GNSS_BAUD);
  gnssUartUp = true;
  for (int8_t &r : gnssSetupResult) r = kGnssNoAnswer;
  for (uint8_t &n : gnssSetupSent) n = 0;
  gnssSetupTried = 0;
  gnssSearchSent = false;
  gnssRateRound  = 0;
  gnssRecovered  = 0;
  gnssRateChoice = 0;
  gnssDeaf       = 0;
  gnssRateMs     = -1;

  // The pulse line is driven by the receiver, but weakly: measured on an X1, it
  // reaches the full level with the pin left without a pull, and stays below
  // the switching threshold against the internal pull-down, which is how the
  // line looked dead up to 0.6.3. Between pulses the receiver holds it low.
  if (board().gnssPps != kNoPin && !ppsAttached) {
    pinMode(board().gnssPps, INPUT);
    ppsAttached = attachInterrupt(board().gnssPps, onPpsEdge, RISING) != 0;
  }

  driveOutput(board().gnssEnable, HIGH);
  lastGnssByteMs = millis();
  gnssEnter(GnssPhase::PowerUp);
}

void gnssTick() {
  const uint32_t elapsed = millis() - gnssPhaseMs;

  switch (gnssPhase) {
    case GnssPhase::PowerUp:
      if (elapsed < 50) break;
      digitalWrite(board().gnssWakeInt, HIGH);     // leave backup mode
      gnssEnter(GnssPhase::WakePulse);
      break;

    case GnssPhase::WakePulse:
      if (elapsed < 3) break;
      digitalWrite(board().gnssWakeInt, LOW);
      gnssEnter(GnssPhase::Settle);
      break;

    case GnssPhase::Settle:
      if (elapsed >= 50) gnssEnter(GnssPhase::LockSleep);
      break;

    case GnssPhase::LockSleep:
      if (elapsed < kGnssCommandGapMs) break;
      gnssSend("$PAIR382,1");
      gnssPhaseMs = millis();
      if (++gnssStep >= kGnssLockRepeats) {
        gnssSearch[0]  = -1;
        gnssQueryTried = 0;
        gnssEnter(GnssPhase::Query);
      }
      break;

    // What the receiver searches for. No answer means that it does not hear.
    case GnssPhase::Query: {
      const bool answered = gnssSearch[0] >= 0;
      const bool givenUp  = gnssQueryTried >= kGnssQueryTries && elapsed >= kGnssAckWaitMs;
      if (answered) gnssDeaf = 0;
      if (!answered && givenUp && gnssDeaf < kGnssDeafTries) {
        ++gnssDeaf;
        debugLine("gnss does not hear, supply off and on (%u)", unsigned(gnssDeaf));
        digitalWrite(board().gnssEnable, LOW);
        gnssEnter(GnssPhase::PowerDown);
        break;
      }
      if (answered || givenUp) {
        const bool allFour = answered && gnssSearch[0] == 1 && gnssSearch[1] == 1 &&
                             gnssSearch[2] == 1 && gnssSearch[3] == 1;
        gnssEnter(GnssPhase::Setup);
        gnssSetupTried = 0;
        if (allFour || gnssSearchSent) {
          // Nothing to set, or set a moment ago: on with the rest.
          if (allFour && !gnssSearchSent) gnssSetupResult[0] = 0;
          gnssStep = 1;
        }
        break;
      }
      if (gnssQueryTried && elapsed < kGnssAckWaitMs) break;
      gnssSend("$PAIR067");
      ++gnssQueryTried;
      gnssPhaseMs = millis();
      break;
    }

    case GnssPhase::Setup: {
      const uint8_t steps = kGnssSetupCount + (board().gnssPps != kNoPin ? 1 : 0);
      const char *command = gnssStep < kGnssSetupCount ? kGnssSetup[gnssStep] : kGnssPpsSetup;
      const bool  isRate  = gnssStep == 1;
      if (isRate) command = kGnssRates[gnssRateChoice];
      const int   id      = atoi(command + 5);          // "$PAIR050,250" -> 50

      const uint32_t wait  = gnssStep == 0 ? kGnssSearchWaitMs : kGnssAckWaitMs;
      const uint8_t  tries = gnssStep == 0 ? 3 : kGnssSetupTries;

      const bool answered = gnssSetupTried && gnssAckCommand == id &&
                            gnssAckResult != kGnssAckProcessing;
      const bool givenUp  = gnssSetupTried >= tries && elapsed >= wait;
      if (answered && isRate && gnssAckResult != 0 && gnssRateChoice + 1 < kGnssRateCount) {
        ++gnssRateChoice;                       // refused: the next slower one
        gnssSetupTried = 0;
        break;
      }
      if (answered || givenUp) {
        if (answered) gnssSetupResult[gnssStep] = int8_t(gnssAckResult);
        gnssSetupSent[gnssStep] = gnssSetupTried;
        gnssSetupTried = 0;
        if (gnssStep == 0) {
          // The constellations. The answer comes after the restart they cause:
          // begin again at once, with the lock against sleeping, which the
          // receiver has lost.
          gnssSearchSent = true;
          gnssEnter(GnssPhase::LockSleep);
          break;
        }
        if (++gnssStep >= steps) {
          gnssRateMs     = -1;
          gnssQueryTried = 0;
          gnssEnter(GnssPhase::Verify);
        }
        break;
      }
      if (gnssSetupTried && elapsed < wait) break;
      gnssAckCommand = -1;
      gnssSend(command);
      ++gnssSetupTried;
      gnssPhaseMs = millis();
      break;
    }

    // The fix rate as the receiver states it. If it is not the one that was
    // set, the settings go out once more; after a few rounds it is left at
    // what it is, and the status says one fix a second.
    case GnssPhase::Verify: {
      const bool answered = gnssRateMs >= 0;
      const bool givenUp  = gnssQueryTried >= kGnssQueryTries && elapsed >= kGnssAckWaitMs;
      if (answered || givenUp) {
        if (answered && gnssSetupResult[1] == 0 && gnssRateMs != kGnssRateMsOf[gnssRateChoice] &&
            ++gnssRateRound < kGnssRateRounds) {
          gnssEnter(GnssPhase::Setup);
          gnssSetupTried = 0;
          gnssStep = 1;
          break;
        }
        gnssEnter(GnssPhase::Running);
        gnssRunningSinceMs = millis();
        debugGnssSetup();
        gnssSend("$PAIR021");     // its firmware, for whoever reads the log
        break;
      }
      if (gnssQueryTried && elapsed < kGnssAckWaitMs) break;
      gnssSend("$PAIR051");
      ++gnssQueryTried;
      gnssPhaseMs = millis();
      break;
    }

    case GnssPhase::Running: {
      const uint32_t now = millis();
      if (now - lastGnssByteMs >= kGnssSilenceMs) {
        ++gnssRestarts;
        debugLine("gnss silent, supply off and on (%u)", unsigned(gnssRestarts));
        digitalWrite(board().gnssEnable, LOW);
        gnssEnter(GnssPhase::PowerDown);
        break;
      }
      // Reports are coming in, but a second apart, and have been for a while:
      // the receiver has lost its settings, by a restart of its own or by
      // whatever else. Set it up again, a few times at most.
      const bool reporting = now - lastFixMs < 3000;
      const bool slow      = now - lastSubSecondFixMs > kGnssSlowAfterMs &&
                             now - gnssRunningSinceMs > kGnssSlowAfterMs;
      // Not a receiver that refused the rate: asking again changes nothing.
      if (reporting && slow && gnssSetupResult[1] == 0 && gnssRecovered < kGnssRecoveries) {
        ++gnssRecovered;
        gnssRateRound = 0;
        debugLine("gnss at one fix a second, set up again (%u)", unsigned(gnssRecovered));
        gnssEnter(GnssPhase::LockSleep);
      }
      break;
    }

    case GnssPhase::PowerDown:
      if (elapsed < kGnssPowerDownMs) break;
      for (int8_t &r : gnssSetupResult) r = kGnssNoAnswer;
      for (uint8_t &n : gnssSetupSent) n = 0;
      gnssSetupTried = 0;
      gnssSearchSent = false;
      gnssRateRound  = 0;
      digitalWrite(board().gnssEnable, HIGH);
      lastGnssByteMs = millis();
          gnssEnter(GnssPhase::PowerUp);
      break;

    default:
      break;
  }
}

// Stops the UART without any wait that could last forever. The core's own
// end() loops until the peripheral reports that it has stopped, and a loop
// with no way out has no place on the way to switching the device off.
void gnssUartStop() {
  NVIC_DisableIRQ(UARTE0_UART0_IRQn);
  NRF_UARTE0->INTENCLR         = 0xFFFFFFFF;
  NRF_UARTE0->EVENTS_RXTO      = 0;
  NRF_UARTE0->EVENTS_TXSTOPPED = 0;
  NRF_UARTE0->TASKS_STOPRX     = 1;
  NRF_UARTE0->TASKS_STOPTX     = 1;

  const uint32_t start = millis();
  while (!(NRF_UARTE0->EVENTS_TXSTOPPED && NRF_UARTE0->EVENTS_RXTO) &&
         millis() - start < 20) {
  }

  NRF_UARTE0->ENABLE   = UARTE_ENABLE_ENABLE_Disabled;
  NRF_UARTE0->PSEL.TXD = 0xFFFFFFFF;
  NRF_UARTE0->PSEL.RXD = 0xFFFFFFFF;
  releasePin(PIN_GNSS_MCU_RX);
  releasePin(PIN_GNSS_MCU_TX);
}

// Leaves the receiver in the state it should have while the device is off.
// With the backup supply kept it sits in its backup mode; without, it is
// simply unpowered. Either way no line is left driving into it.
void gnssStop(bool keepBackup) {
  if (gnssUartUp) {
    for (uint8_t i = 0; i < 4; ++i) {
      gnssSend("$PAIR382,0");                // allow sleep again
      delay(kGnssCommandGapMs);
    }
    if (keepBackup) {
      for (uint8_t i = 0; i < kGnssLockRepeats; ++i) {
        gnssSend("$PAIR650,0");              // backup mode until woken by pin
        delay(kGnssCommandGapMs);
      }
    }
    delay(50);
  }

  digitalWrite(board().gnssEnable, LOW);
  if (gnssUartUp) gnssUartStop();
  gnssUartUp = false;
  gnssPhase  = GnssPhase::Off;
  if (ppsAttached) {
    detachInterrupt(board().gnssPps);
    ppsAttached = false;
  }

  holdWithPull(board().gnssEnable, false);
  holdWithPull(board().gnssReset, false);
  holdWithPull(board().gnssWakeInt, false);        // a high level would wake it
  holdWithPull(board().gnssSleepInt, false);
  holdWithPull(board().gnssBackup, keepBackup);
  releasePin(board().gnssResetOut);
}

// How often a device that is lying still still transmits.
constexpr uint32_t kIdleTrackingMs = 10000;

bool haveFix();   // defined below, after pollGnss()

// Whether anything can tell movement: the T1000-E's accelerometer, or on the
// X1 the IMU or, until that is fitted, the barometer.
bool motionSensing() { return accel.ok() || varioSensors.motionOk(); }

// Movement, as far as it can be told without a GNSS fix: either nothing can
// sense it, or something reported motion within the last fifteen seconds.
// Transmitting as if flying means at the full rate, too.
bool motionActive() {
  return forceAir || !motionSensing() || (millis() - lastMotionMs < 15000UL);
}

// While the device lies still it still reports, just rarely, so a pilot on the
// ground stays visible without occupying the band. Only asked here; the time
// is noted once the frame has actually been dealt with, so one that had to
// wait for the channel keeps its turn.
bool idleTrackingDue(uint32_t lastMs) {
  return millis() - lastMs >= kIdleTrackingMs;
}

// Passes on edges of the pulse line that came in since the last pass. An edge
// arriving between the two reads is picked up by the next pass instead.
void pollPps() {
  const uint32_t count = ppsEdgeCount;
  if (count == ppsEdgesSeen) return;
  const uint32_t edgeMs = ppsEdgeMs;
  if (ppsEdgeCount != count) return;
  // More than one edge since the last pass is not a pulse a second apart; the
  // clock is told about the last one and finds the interval wrong by itself.
  ppsEdgesSeen = count;
  utcClock.onPulse(edgeMs);
}

void pollGnss() {
  pollPps();
  uint16_t budget = 512;
  if (Serial1.available()) lastGnssByteMs = millis();
  while (Serial1.available() && budget--) {
    const char c = char(Serial1.read());
    gps.encode(c);

    // A line that does not fit is dropped whole. Cut off, it would be passed
    // on without its line end, and the rest of it would be read as the start
    // of a sentence of its own.
    if (nmeaLen < sizeof(nmeaLine) - 3) nmeaLine[nmeaLen++] = c;
    else                                nmeaTooLong = true;
    if (c == '\n' && nmeaTooLong) {
      // The receiver's firmware version is such a line; its beginning is
      // all the log needs.
      if (!memcmp(nmeaLine, "$PAIR", 5) && debugOpen()) {
        debugLine("gnss says %.*s...", int(nmeaLen), nmeaLine);
      }
      nmeaTooLong = false;
      nmeaLen     = 0;
      continue;
    }
    if (c == '\n') {
      nmeaLine[nmeaLen] = '\0';
      satsView.sentence(nmeaLine, millis());
#if BENCH_KEYS
      if (showGsv && nmeaLen > 7 && !memcmp(nmeaLine + 3, "GSV", 3)) {
        debugLine("%.*s", int(nmeaLen - 2), nmeaLine);
      }
#endif
      // Whatever the receiver says besides its sentences, for the bench.
      if (nmeaLen > 7 && !memcmp(nmeaLine, "$PAIR", 5) && debugOpen()) {
        int n = 0;
        while (n < nmeaLen && nmeaLine[n] != '*') ++n;
        debugLine("gnss says %.*s", n, nmeaLine);
      }
      // $PAIR001,<command>,<result>: the answer to a command, see gnssTick().
      if (nmeaLen > 10 && !memcmp(nmeaLine, "$PAIR001,", 9)) {
        nmeaLine[nmeaLen] = '\0';
        int command = -1, result = -1;
        if (sscanf(nmeaLine + 9, "%d,%d", &command, &result) == 2) {
          gnssAckCommand = command;
          gnssAckResult  = result;
        }
      }
      // The answers to the two questions of the set-up: what the receiver
      // searches for, and its fix interval. The first is printed without a
      // comma after the name in the documentation, so either is read.
      if (nmeaLen > 9 && !memcmp(nmeaLine, "$PAIR067", 8)) {
        nmeaLine[nmeaLen] = 0;
        int v[4] = {-1, -1, -1, -1};
        const char *p = nmeaLine + 8;
        if (*p == ',') ++p;
        if (sscanf(p, "%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3]) == 4) {
          for (int i = 0; i < 4; ++i) gnssSearch[i] = v[i];
        }
      }
      if (nmeaLen > 10 && !memcmp(nmeaLine, "$PAIR051,", 9)) {
        nmeaLine[nmeaLen] = 0;
        int interval = -1;
        if (sscanf(nmeaLine + 9, "%d", &interval) == 1 && interval > 0) gnssRateMs = interval;
      }
      const bool gga = nmeaLen > 6 && !memcmp(nmeaLine + 3, "GGA", 3);
      const bool rmc = nmeaLen > 6 && !memcmp(nmeaLine + 3, "RMC", 3);
      const int  cs  = (gga || rmc) ? nmea::fixCentiseconds(nmeaLine, nmeaLen) : -1;
      const bool fullSecond = cs <= 0;
      // Before the receiver knows the time its fixes are not on the quarter
      // seconds (.012, .262, ...), and none of them is on the full second.
      const bool firstOfSecond = cs < 25;
      // The position sentence leads each report, which makes its arrival the
      // best available mark for where the UTC second started. Only the report
      // on the full second marks it; the three in between would not.
      if ((gga || rmc) && debugOpen()) {
        // The fix time as the receiver states it. The counter in front of the
        // line is when the sentence was complete: the difference to true UTC
        // is the latency the slot timing has to assume.
        int field = 0;
        while (field < 12 && 7 + field < nmeaLen && nmeaLine[7 + field] != ',') ++field;
        debugLine("%s %.*s", gga ? "gga" : "rmc", field, nmeaLine + 7);
      }
      if (gga) {
        lastFixMs = millis();
        // More than one fix a second shows in the fix times: two in a row
        // less than a second apart. Not in when they arrive, which bunches up
        // whenever the loop was held up, and not in the fraction alone, which
        // is odd on every fix until the receiver knows the time.
        if (cs >= 0) {
          static int lastStamp = -1;
          const int stamp = ((nmeaLine[11] - '0') * 10 + (nmeaLine[12] - '0')) * 100 + cs;
          const int step  = lastStamp < 0 ? 0 : (stamp - lastStamp + 6000) % 6000;
          if (step > 0 && step < 100) lastSubSecondFixMs = lastFixMs;
          lastStamp = stamp;
        }
        if (fullSecond) utcClock.onReport(lastFixMs);
        nmea::geoidSeparation(nmeaLine, nmeaLen, geoidM);
      }
      // Only the sentences cockpit applications need, once a second. The full
      // GNSS stream exceeds what the BLE link can carry and would starve the
      // responses.
      if ((gga || rmc) && firstOfSecond) bleWriteNmea(nmeaLine, nmeaLen);
      nmeaLen = 0;
    }
  }

  // One filter step per reported position. isUpdated() clears on read, so this
  // runs once per fix rather than on every pass through the loop.
  if (gps.location.isUpdated() && gps.location.isValid()) {
    gnss::Fix f;
    f.latitude    = gps.location.lat();
    f.longitude   = gps.location.lng();
    f.altitude    = gps.altitude.isValid() ? float(gps.altitude.meters()) : 0.0f;
    f.groundSpeed = gps.speed.isValid() ? float(gps.speed.mps()) : 0.0f;
    f.track       = gps.course.isValid() ? float(gps.course.deg()) : 0.0f;
    f.satellites  = gps.satellites.isValid() ? uint8_t(gps.satellites.value()) : 0;
    f.timeMs      = millis();
    // The detector reads the filtered values: raw speed and altitude jitter
    // would have it changing its mind on the ground.
    if (gnssFilter.update(f)) {
      const gnss::Position& pos = gnssFilter.position();
      flightState.update(f.timeMs, pos.groundSpeed, pos.climbRate, pos.altitude);
    }
  }
}

// TinyGPS++ marks a location valid from the first fix onwards and never takes
// it back, so age is what separates a live fix from the memory of one. The
// filter must have accepted a position as well: a reading it threw away is not
// something to transmit.
bool haveFix() {
  return gnssFilter.valid() &&
         gps.location.isValid() &&
         gps.location.age() < kFixMaxAgeMs &&
         gps.satellites.isValid() &&
         gps.satellites.value() >= gnss::kMinSatellites;
}

// Satellites in view (GSV), summed over all constellations. Falls back to the
// GGA count while no GSV has arrived yet.
uint8_t satsInView() {
  const uint32_t now = millis();
  if (satsView.known(now)) return satsView.total(now);
  return gps.satellites.isValid() ? uint8_t(gps.satellites.value()) : 0;
}

// The climb rate to report and to play: the barometer's once it has settled,
// otherwise the one derived from the GNSS altitude.
float reportedClimb() {
  return varioSensors.climbValid() ? varioSensors.climbMs() : gnssFilter.position().climbRate;
}

bool reportedClimbValid() { return varioSensors.climbValid() || haveFix(); }

// ---------------------------------------------------------------------------
//  Transmission
// ---------------------------------------------------------------------------
void flashTx() { txFlashMs = millis(); }

void sendFanet() {
  // Without a live fix there is no position worth transmitting. Sending the
  // last known one would put the aircraft somewhere it is not, which is worse
  // than being absent from the network.
  if (!cfg.fanetOn || !radio.ready() || !haveFix()) return;

  const gnss::Position& fix = gnssFilter.position();

  const proto::fanet::Identity id{cfg.vendorId, cfg.deviceId};
  const uint32_t now = millis();

  // Full cadence while moving; one frame every ten seconds while lying still,
  // so a resting pilot stays visible without flooding the band. In a busy sky
  // the interval grows, as FANET asks, see airtime::fanetStretch().
  // From the neighbours counted where there is a count, and from the load
  // the slotted protocols find, whichever asks for more.
  const bool    counted = fanetNeighbours.known();
  const uint8_t nearby  = counted ? fanetNeighbours.count(now) : 0;
  const uint8_t stretch = std::max(airtime::fanetStretch(radio.loadPercent()),
                                   neighbours::stretch(nearby, airtime::kStretchMax));
  const uint32_t trackingMs = uint32_t(cfg.trackMs) * stretch;
  const bool trackingDue = (now - lastTrackingMs) >=
      (motionActive() ? trackingMs : std::max(trackingMs, kIdleTrackingMs));
  // The first one as soon as there is a position: counted from switching on,
  // a pilot with a long interval would stay nameless for that long.
  const bool nameDue = cfg.nameMs && cfg.pilot[0] &&
                       (!nameSent || (now - lastNameMs) >= cfg.nameMs);
  if (!trackingDue && !nameDue) return;

  // LoRa has no slots of its own, but the radio is shared: a frame started at
  // the wrong moment would still be on the air when a FLARM or ADS-L slot
  // comes up. One frame per second, in the stretch that is free of both.
  if (!fanetSlot.due(utcClock, timing::kFanetWindow, now, uint32_t(random(0x7FFFFFFF)))) return;

  // Large enough for any of the three frames below.
  constexpr size_t kFrameMax =
      std::max({proto::fanet::kNameMaxBytes, proto::fanet::kTrackingBytes,
                proto::fanet::kGroundBytes});
  uint8_t frame[kFrameMax];
  size_t  len = 0;

  if (nameDue) {
    len = proto::fanet::buildName(id, cfg.pilot, frame);
  } else if (sendAsAirborne()) {
    proto::fanet::State s;
    s.latitude       = fix.latitude;
    s.longitude      = fix.longitude;
    s.altitude       = fix.altitude;
    s.groundSpeed    = fix.groundSpeed * 3.6f;      // m/s to km/h
    s.climbRate      = reportedClimb();
    s.track          = fix.track;
    s.aircraft       = proto::fanet::Aircraft(cfg.acType);
    s.onlineTracking = cfg.online;
    len = proto::fanet::buildTracking(id, s, frame);
  } else {
    // On the ground there is no aircraft to report: no altitude, no
    // velocity, no category. Ground tracking says where we are and what we
    // are doing, and receivers show it as a walker rather than as traffic.
    len = proto::fanet::buildGround(id, fix.latitude, fix.longitude,
                                    proto::fanet::Ground::Walking, cfg.online, frame);
  }

  radio.setFanetCodingRate(neighbours::codingRate(counted, nearby));
  const uint32_t txStartMs = millis();
  const Radio::Result r = radio.sendFanet(frame, len);
  debugTx("fanet", r, txStartMs);
  if (r == Radio::Result::Busy) {
    fanetSlot.defer(utcClock, timing::kFanetWindow, millis(), radio.retryDelayMs());
    return;
  }
  // Over budget, the frame stays due and is tried again in a later second.
  if (r == Radio::Result::NoBudget) return;

  if (nameDue) { lastNameMs = now; nameSent = true; }
  else         lastTrackingMs = now;
  if (r == Radio::Result::Sent) flashTx();
}

// UTC date and time to unix seconds.
//
// The timestamp feeds the key derivation of both FLARM frame formats, so it has
// to be exact UTC. That rules out mktime(), which interprets its input as local
// time: anywhere outside UTC the derived key would be wrong and every frame
// would be discarded by the receiver, with nothing to see on the transmitting
// side. Computed directly here, which also avoids depending on libc.
uint32_t toUnixTime(uint16_t year, uint8_t month, uint8_t day,
                    uint8_t hour, uint8_t minute, uint8_t second) {
  const int32_t  y   = int32_t(year) - (month <= 2 ? 1 : 0);
  const int32_t  era = (y >= 0 ? y : y - 399) / 400;
  const uint32_t yoe = uint32_t(y - era * 400);
  const uint32_t doy = uint32_t((153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1);
  const uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  const int32_t  days = era * 146097 + int32_t(doe) - 719468;
  return uint32_t(days) * 86400UL + hour * 3600UL + minute * 60UL + second;
}

// Current UTC as unix seconds, or 0 while the receiver has no valid time.
uint32_t gnssUnixTime() {
  if (!gps.date.isValid() || !gps.time.isValid()) return 0;
  return toUnixTime(gps.date.year(), gps.date.month(), gps.date.day(),
                    gps.time.hour(), gps.time.minute(), gps.time.second());
}


proto::flarm::Aircraft flarmAircraft(uint8_t fanetType) {
  using A = proto::flarm::Aircraft;
  switch (fanetType) {
    case 1:  return A::Paraglider;
    case 2:  return A::HangGlider;
    case 3:  return A::Balloon;
    case 4:  return A::Glider;
    case 5:  return A::Powered;
    case 6:  return A::Helicopter;
    case 7:  return A::Uav;
    default: return A::Unknown;
  }
}

// How old the receiver's last report may be for its time to be the current
// second: reports come at least once a second, and the frame goes out 0.5 to
// 0.6 s into it.
constexpr uint32_t kFlarmMaxReportAgeMs = 1100;

// One FLARM frame, in the first slot on 868.2 MHz or the second on 868.4.
void sendFlarmIn(bool upper) {
  if (!cfg.flarmOn || !radio.ready() || !haveFix()) return;
  // The frame is keyed on the time of transmission, so a wrong clock is as
  // useless to a receiver as a wrong position.
  if (!gps.date.isValid() || !gps.time.isValid()) return;

  // That time is the one of the receiver's last report. A fix counts as live
  // for some seconds after it, but a frame keyed with the time of a report
  // that is more than a second old says the wrong second, and nobody can
  // read it. No frame is better than that one.
  if (millis() - lastFixMs > kFlarmMaxReportAgeMs) return;

  // Once per second in each slot, at a random moment inside it. Receivers are
  // on each frequency only for that part of the second.
  // In slot 0 the frame makes way for an ADS-L frame on the same frequency.
  const uint32_t now = millis();
  adslSchedule.follow(utcClock, now);
  const timing::Window& window = upper        ? timing::kFlarmUpperWindow
                                 : cfg.adslOn ? adslSchedule.flarmWindow()
                                              : timing::kFlarmWindow;
  timing::SlotTimer& slot = upper ? flarmUpperSlot : flarmSlot;
  uint32_t& lastIdle = upper ? lastIdleFlarmUpperMs : lastIdleFlarmMs;
  if (!slot.due(utcClock, window, now, uint32_t(random(0x7FFFFFFF)))) return;

  // Full cadence while moving; one frame every ten seconds while lying still.
  if (!motionActive() && !idleTrackingDue(lastIdle)) return;

  const gnss::Position& fix = gnssFilter.position();

  proto::flarm::State s;
  s.latitude    = fix.latitude;
  s.longitude   = fix.longitude;
  s.altitude    = fix.altitude + geoidM;
  s.groundSpeed = fix.groundSpeed;
  s.climbRate   = reportedClimb();
  s.track       = fix.track;
  s.airborne    = sendAsAirborne();
  s.address     = (uint32_t(cfg.flarmVendor) << 16) | cfg.flarmDevId;
  s.aircraft    = flarmAircraft(cfg.acType);
  s.utcSeconds  = toUnixTime(gps.date.year(), gps.date.month(), gps.date.day(),
                             gps.time.hour(), gps.time.minute(), gps.time.second());
  if (upper) {
    // Due early in a second, the frame belongs to the slot of the one before,
    // and is keyed with that. The last report is of that second until the
    // first of the new one has come in, some 45 ms after it began.
    const bool reportOfThisSecond = int32_t(lastFixMs - utcClock.secondStart(millis())) >= 0;
    if (reportOfThisSecond) s.utcSeconds -= 1;
  }

  // Alternating keeps receivers that only understand the older format served,
  // see proto::flarm::alternateFormat().
#if BENCH_KEYS
  const uint8_t wanted = flarmFormatOverride >= 0 ? uint8_t(flarmFormatOverride) : cfg.flarmProto;
#else
  const uint8_t wanted = cfg.flarmProto;
#endif
  proto::flarm::Format fmt;
  if      (wanted == 6) fmt = proto::flarm::Format::V6;
  else if (wanted == 7) fmt = proto::flarm::Format::V7;
  else fmt = proto::flarm::alternateFormat(s.utcSeconds, upper);
  lastFrameWasV7 = (fmt == proto::flarm::Format::V7);

  uint8_t frame[proto::flarm::kFrameBytes];
  proto::flarm::buildFrame(s, fmt, frame);

  const uint32_t txStartMs = millis();
  const Radio::Result r = radio.sendFlarm(frame, sizeof(frame), upper);
  debugTx(upper ? (lastFrameWasV7 ? "flarm7-upper" : "flarm6-upper")
                : (lastFrameWasV7 ? "flarm7" : "flarm6"), r, txStartMs);
  if (r == Radio::Result::Busy &&
      slot.defer(utcClock, window, millis(), radio.retryDelayMs())) return;

  lastIdle = millis();
  if (r == Radio::Result::Sent) flashTx();
}

void sendFlarm() {
  sendFlarmIn(false);
  sendFlarmIn(true);
}

// ADS-L category (spec G.1.3) for the FANET aircraft type from the config,
// following the same semantics as the OGN mapping in the reference impl.
proto::ads_l::Aircraft adslCategory(uint8_t fanetType) {
  using A = proto::ads_l::Aircraft;
  switch (fanetType) {
    case 1:  case 2: return A::HangGliderParaglider;
    case 3:           return A::LighterThanAir;
    case 4:           return A::Glider;
    case 5:           return A::LightFixedWing;
    case 6:           return A::Rotorcraft;
    case 7:           return A::UasOpen;
    default:          return A::None;
  }
}

// Quarter seconds since the full hour, modulo 60, of the position's fix
// (spec G.1.1). Values 60..63 are forbidden, so the count wraps at 60.
uint8_t adslTimestamp(uint32_t utcSeconds, int centiseconds) {
  return uint8_t(((utcSeconds % 3600UL) * 4UL + uint32_t(centiseconds) / 25U) % 60UL);
}

// A position may go out in ADS-L for this long after its fix (spec G.1.16).
// The sentence arrives some 45 ms after the fix, see slot_clock.h.
constexpr uint32_t kAdslMaxAgeMs = 500;

bool adslFixFresh() {
  // A receiver that ignores the request for four fixes a second only ever has
  // old positions in the slots. Sending them anyway is the lesser evil than
  // not appearing in ADS-L at all; the status field gHz says which it is.
  if (millis() - lastSubSecondFixMs > 5000) return true;
  return millis() - lastFixMs + utcClock.latencyMs() <= kAdslMaxAgeMs;
}

// The traffic frame for the position as it is now. The same 24 bytes go out
// on every ADS-L channel.
void buildAdslFrame(uint8_t frame[proto::ads_l::kFrameBytes]) {
  const gnss::Position& fix = gnssFilter.position();

  proto::ads_l::State s;
  s.latitude    = fix.latitude;
  s.longitude   = fix.longitude;
  s.altitude    = fix.altitude + geoidM;
  s.groundSpeed = fix.groundSpeed;
  s.climbRate   = reportedClimb();
  s.track       = fix.track;
  s.addressTable = cfg.adslTable;
  s.address      = cfg.adslAddr ? cfg.adslAddr
                                : (uint32_t(cfg.flarmVendor) << 16) | cfg.flarmDevId;
  s.aircraft    = uint8_t(adslCategory(cfg.acType));
  s.timestamp   = adslTimestamp(toUnixTime(gps.date.year(), gps.date.month(),
                                           gps.date.day(), gps.time.hour(),
                                           gps.time.minute(), gps.time.second()),
                                gps.time.centisecond());
  if (gps.hdop.isValid() && gps.hdop.value() > 0) {
    s.horizontalAccuracy = proto::ads_l::horizontalAccuracyCode(
        proto::ads_l::hfomFromHdop(float(gps.hdop.hdop())));
  }
  s.flightState = sendAsAirborne() ? 2 : 1;   // spec G.1.2

  proto::ads_l::buildFrame(s, frame);
}

// Full cadence while flying and moving; on the ground once every ten seconds,
// which the spec asks for (G.1.16) whether the pilot walks or not.
bool adslDue(uint32_t lastIdleMs) {
  if ((!motionActive() || !sendAsAirborne()) && !idleTrackingDue(lastIdleMs)) return false;
  return adslFixFresh();
}

void sendAdsl() {
  if (!cfg.adslOn || !radio.ready() || !haveFix()) return;
  if (!gps.date.isValid() || !gps.time.isValid()) return;

  // The two channels take turns, and so, less regularly, do the two slots,
  // see timing::AdslSchedule.
  const uint32_t now = millis();
  adslSchedule.follow(utcClock, now);
  const timing::Window& window = adslSchedule.window();
  if (!adslSlot.due(utcClock, window, now, uint32_t(random(0x7FFFFFFF)))) return;
  if (!adslDue(lastIdleAdslMs)) return;

  uint8_t frame[proto::ads_l::kFrameBytes];
  buildAdslFrame(frame);

  const Radio::Result r = radio.sendAdsl(frame, sizeof(frame), adslSchedule.upper());
  debugTx(adslSchedule.upper() ? (adslSchedule.early() ? "adsl-upper" : "adsl-upper-late")
                               : (adslSchedule.early() ? "adsl-lower-early" : "adsl-lower"),
          r, now);
  if (r == Radio::Result::Busy &&
      adslSlot.defer(utcClock, window, millis(), radio.retryDelayMs())) return;

  lastIdleAdslMs = millis();
  if (r == Radio::Result::Sent) flashTx();
  adslSchedule.done(uint32_t(random(0x7FFFFFFF)));
}

// The same frame on the low data rate channel in the O-band. Independent of
// the two channels above: either can be switched on without the other.
void sendAdslLdr() {
  if (!cfg.adslLdrOn || !radio.ready() || !haveFix()) return;
  if (!gps.date.isValid() || !gps.time.isValid()) return;

  const uint32_t now = millis();
  const timing::Window& window = timing::kAdslLdrWindow;
  if (!ldrSlot.due(utcClock, window, now, uint32_t(random(0x7FFFFFFF)))) return;
  if (!adslDue(lastIdleLdrMs)) return;

  uint8_t frame[proto::ads_l::kFrameBytes];
  buildAdslFrame(frame);

  const uint32_t txStartMs = millis();
  const Radio::Result r = radio.sendAdslLdr(frame, sizeof(frame));
  debugTx("adsl-ldr", r, txStartMs);
  if (r == Radio::Result::Busy &&
      ldrSlot.defer(utcClock, window, millis(), radio.retryDelayMs())) return;

  lastIdleLdrMs = millis();
  if (r == Radio::Result::Sent) flashTx();
}

// ---------------------------------------------------------------------------
//  Automatic shutdown
// ---------------------------------------------------------------------------
void checkAutoOff() {
  // Debounced over three measurements: the supply dips briefly during
  // transmission and a single reading must not switch the device off.
  static uint32_t judgedSampleMs = 0;
  if (batteryValid && batterySampledMs != judgedSampleMs) {
    judgedSampleMs = batterySampledMs;
    if (batteryBelowCutoff()) {
      if (++lowVoltageStrikes >= 3) {
        feel(haptic::Effect::Off);
        melodyLowBattery();
        enterSystemOff();
      }
    } else {
      lowVoltageStrikes = 0;
    }
  }

  // Only active while a sensor actually answers. A silent sensor looks like
  // no movement and must never shut the device down by itself.
  //
  // Without an accelerometer or IMU the barometer stands in, and it cannot
  // see walking on level ground; there the GNSS speed does. Both are read
  // every pass so that neither holds its movement over to the next.
  bool moved = accel.ok() && accel.motionSince();
  if (varioSensors.motionSince()) moved = true;
  if (!accel.ok() && !varioSensors.hasImu() && haveFix() &&
      gnssFilter.position().groundSpeed > 1.0f) {
    moved = true;
  }
  if (moved) lastMotionMs = millis();

  if (cfg.autoOffMin && motionSensing()) {
    if (millis() - lastMotionMs >= uint32_t(cfg.autoOffMin) * 60000UL) {
      shutdownIndication();
      enterSystemOff();
    }
  }
}

// ---------------------------------------------------------------------------
//  Status LED
// ---------------------------------------------------------------------------
//  No fix: amber, with red blinking out twice a second as a sign of life and
//  one short gap per satellite. With a fix: green flashes on transmission.
void updateMainLeds() {
  static uint32_t phaseMs       = 0;
  static uint8_t  step          = 0;
  static bool     everHadFix    = false;
  static bool     lossAnnounced = false;
  static uint32_t lostSinceMs   = 0;

  if (shuttingDown) {
    digitalWrite(board().ledGreen, LOW);
    digitalWrite(board().ledRed, LOW);
    return;
  }

  const uint32_t now = millis();

  // A client waiting for confirmation overrides the fix display: it is the
  // only thing the device needs from the user at that moment.
  if (bleAuthPending()) {
    const bool on = (now % 400) < 200;
    digitalWrite(board().ledGreen, on ? HIGH : LOW);
    digitalWrite(board().ledRed,   on ? LOW : HIGH);
    return;
  }

  const bool fix = haveFix();

  if (fix) {
    // Announced on the first fix, and again after a loss that was announced.
    // A short dropout stays silent in both directions.
    if (!everHadFix || lossAnnounced) {
      melodyFix();
      digitalWrite(board().ledRed, LOW);
    }
    everHadFix    = true;
    lossAnnounced = false;
    lostSinceMs   = 0;
  } else if (everHadFix) {
    if (!lostSinceMs) {
      lostSinceMs = now;
    } else if (!lossAnnounced && now - lostSinceMs >= kFixLossGraceMs) {
      // Transmission stopped the moment the fix went stale; the tone is what
      // tells the pilot, who is not looking at the device.
      melodyFixLost();
      // The next fix may be a long way from here, and holding this one as a
      // reference would have the filter reject it as a jump.
      gnssFilter.reset();
      // The state stands; what happened while there was no fix is unknown and
      // must not count towards a takeoff or a landing.
      flightState.reset();
      lossAnnounced = true;
    }
  }

  if (!fix) {
    const bool redBeat = (now % 500) >= 60;   // red blinks out twice a second
    digitalWrite(board().ledRed, redBeat ? HIGH : LOW);

    uint8_t satellites = satsInView();
    if (satellites > 12) satellites = 12;
    if (satellites == 0) { digitalWrite(board().ledGreen, HIGH); return; }

    // Against amber a green blink would be invisible, so the count shows as
    // short dark gaps instead. Both colours go out for a gap: with only the
    // green one off, each gap would read as a red flash.
    const uint8_t pulses = uint8_t(satellites * 2);
    if (step < pulses) {
      const bool gap = (step % 2) == 0;
      digitalWrite(board().ledGreen, gap ? LOW : HIGH);
      if (gap) digitalWrite(board().ledRed, LOW);
      if (now - phaseMs >= (gap ? 110u : 190u)) { phaseMs = now; ++step; }
    } else {
      digitalWrite(board().ledGreen, HIGH);
      if (now - phaseMs >= 1500u) { phaseMs = now; step = 0; }
    }
    return;
  }

  digitalWrite(board().ledRed, LOW);
  step = 0;
  // A real transmission is a longer flash; while the device lies still, a very
  // short blink every second keeps it visibly alive between the ten-second
  // idle transmissions.
  const bool txGlow   = txFlashMs && (now - txFlashMs) < 150;
  const bool idleBeat = !motionActive() && ((now % 1000) < 25);
  digitalWrite(board().ledGreen, (txGlow || idleBeat) ? HIGH : LOW);
}

// The X1's blue LED says what Bluetooth is doing: a client waiting for the
// button, quick blinks; a client connected, a blink once a second, half a
// second after the green one. The others go dark while it is on, so that it
// is never seen together with them.
void updateBlueLed() {
  const uint8_t pin = board().ledBlue;
  if (pin == kNoPin) return;
  bool on = false;
  if (!shuttingDown) {
    const uint32_t now = millis();
    if (bleAuthPending())   on = (now % 250) < 50;
    else if (bleConnected()) on = ((now + 500) % 1000) < 40;
  }
  if (on) {
    digitalWrite(board().ledGreen, LOW);
    digitalWrite(board().ledRed, LOW);
  }
  digitalWrite(pin, on ? HIGH : LOW);
}

void updateLeds() {
  updateMainLeds();
  updateBlueLed();
}

// ---------------------------------------------------------------------------
//  Button
// ---------------------------------------------------------------------------
//  Short press reports status, two short presses in quick succession switch
//  the vario tones on or off. Holding three seconds plays the shutdown melody;
//  releasing after it powers the device off. Holding on only postpones that.
//
//  A single press is answered once it is clear no second one follows, which
//  delays its beep by the double tap window. 500 ms was felt as sluggish; a
//  double tap leaves well under 300 ms between release and second press.
constexpr uint32_t kShutdownHoldMs = 3000;
constexpr uint32_t kShortPressMs   = 1000;
constexpr uint32_t kDoubleTapMs    = 300;

void announceVario(bool on) {
  if (on) { beep(1000, 60); beep(1500, 60); beep(2000, 90); }
  else    { beep(2000, 60); beep(1500, 60); beep(1000, 90); }
}

// The vario mode as last acted on, so a change arriving from the page is
// noticed in onConfigChanged().
bool varioApplied = false;

// The mode is a setting like any other: it is stored, and every configuration
// client is told, so the page never shows a stale switch.
void setVario(bool on) {
  if (cfg.vario == on) return;
  cfg.vario = on;
  varioApplied = on;
  cfgMarkDirty();
  bleSendConfig();
  if (on) varioSound.startTrial();
  else    varioSound.stop();
}

// The button's edges, taken by an interrupt with the time they happened. Read
// in the main loop instead, a press was seen late or not at all whenever the
// loop was held up: a transmission holds it for up to 46 ms, saving the
// settings for most of a second. And a contact that bounces turned one press
// into two, so that a double press became three and switched the vario on
// and off again (reported on an X1). Bounces within kDebounceMs of an edge
// are ignored; the level is checked once more when they are over.
constexpr uint32_t kDebounceMs = 25;
constexpr uint8_t  kEdgeSlots  = 16;

volatile uint32_t edgeMs[kEdgeSlots];
volatile bool     edgeDown[kEdgeSlots];
volatile uint8_t  edgeHead = 0, edgeTail = 0;
volatile bool     stableDown = false;
volatile uint32_t lastEdgeMs = 0;
bool              edgesAttached = false;

void pushEdge(bool down, uint32_t ms) {
  const uint8_t next = uint8_t((edgeHead + 1) % kEdgeSlots);
  if (next == edgeTail) return;              // full: the loop is far behind
  edgeMs[edgeHead]   = ms;
  edgeDown[edgeHead] = down;
  edgeHead = next;
}

void onButtonEdge() {
  const uint32_t ms = millis();
  const bool down = digitalRead(PIN_BUTTON) == HIGH;
  if (down == stableDown) return;
  if (ms - lastEdgeMs < kDebounceMs) return;
  stableDown = down;
  lastEdgeMs = ms;
  pushEdge(down, ms);
}

void attachButton() {
  if (edgesAttached) return;
  stableDown = digitalRead(PIN_BUTTON) == HIGH;
  lastEdgeMs = millis();
  edgeHead = edgeTail = 0;
  attachInterrupt(PIN_BUTTON, onButtonEdge, CHANGE);
  edgesAttached = true;
}

void detachButton() {
  if (!edgesAttached) return;
  detachInterrupt(PIN_BUTTON);
  edgesAttached = false;
}

// The next edge, or false. A level that differs from the last edge once the
// bounces are over, an edge lost among them, becomes one now.
bool nextEdge(bool& down, uint32_t& ms) {
  noInterrupts();
  if (edgeTail == edgeHead) {
    const uint32_t now = millis();
    bool level = digitalRead(PIN_BUTTON) == HIGH;
#if BENCH_KEYS
    if (benchPressMs && now - benchPressMs < benchPressFor) level = true;
#endif
    if (level != stableDown && now - lastEdgeMs >= kDebounceMs) {
      stableDown = level;
      lastEdgeMs = now;
      pushEdge(level, now);
    }
  }
  const bool any = edgeTail != edgeHead;
  if (any) {
    down = edgeDown[edgeTail];
    ms   = edgeMs[edgeTail];
    edgeTail = uint8_t((edgeTail + 1) % kEdgeSlots);
  }
  interrupts();
  return any;
}

void handleButton() {
  static bool     isDown = false;
  static uint32_t pressedAt = 0;
  static bool     armed = false;
  static bool     released = false;
  static bool     usedForPairing = false;
  static uint32_t tapReleasedAt = 0;    // a short press waiting for a second one
  static bool     secondTap = false;

  attachButton();

  bool down; uint32_t at;
  while (nextEdge(down, at)) {
    // After a confirmed wake the button is still held, so ignore everything
    // until it has been released once.
    if (!released) {
      if (!down) released = true;
      isDown = down;
      continue;
    }

    if (down && !isDown) {
      pressedAt = at;
      armed = false;
      usedForPairing = false;
      secondTap = tapReleasedAt && at - tapReleasedAt < kDoubleTapMs;
      tapReleasedAt = 0;

      // The press squeezes the case, and the barometer sees that as a jump.
      varioSensors.holdBaro();

      if (bleAuthPending()) {
        // A client waiting for confirmation is answered on the press itself,
        // not on the release: the click says at once that the button was hit,
        // and the melody follows as soon as the client has its answer. The
        // whole point of the confirmation is that it happens here rather than
        // over the air, so while one is waiting the press means this and
        // nothing else.
        usedForPairing = true;
        secondTap = false;
        beep(2200, 25);
        if (bleAuthConfirm()) { feel(haptic::Effect::Confirm); melodyPaired(); }
        else                  melodyRefuse();
      }
    }

    if (!down && isDown) {
      if (armed) {
        enterSystemOff();
      } else if (!usedForPairing && at - pressedAt < kShortPressMs) {
        if (secondTap) {
          setVario(!cfg.vario);
          feel(haptic::Effect::Confirm);
          announceVario(cfg.vario);
        } else {
          tapReleasedAt = at | 1;   // never 0, which means none waiting
        }
      }
      secondTap = false;
    }
    isDown = down;
  }

  if (!released) return;

  // A press that let a client in does nothing else, however long it is held.
  // Letting it in takes a second or more, and holding the button until the
  // melody confirms it is the natural thing to do: that switched the beacon
  // off as soon as the button was let go.
  if (isDown && !armed && !usedForPairing && millis() - pressedAt >= kShutdownHoldMs) {
    armed = true;
    shutdownIndication();
  }

  if (!isDown && tapReleasedAt && millis() - tapReleasedAt >= kDoubleTapMs) {
    tapReleasedAt = 0;
    feel(haptic::Effect::Confirm);
    beep(1500, 80);
    bleSendStatus();
  }
}

// ADS-L uses its own category list, so map it onto the one the NMEA output
// expects. Several ADS-L categories have no counterpart and become unknown.
// The ADS-L address mapping table is wider than the three identifier types the
// data port sentence knows, so anything without a counterpart is reported as an
// unassigned address rather than claimed to be something it is not.
uint8_t adslToNmeaAddressType(uint8_t table) {
  switch (table) {
    case 5:  return 1;    // ICAO
    case 6:  return 2;    // FLARM
    default: return 0;    // OGN, FANET, manufacturer pages: no equivalent
  }
}

AircraftType adslToNmeaAircraft(uint8_t category) {
  switch (category) {
    case 1:  return AircraftType::Powered;        // light fixed wing
    case 2:  return AircraftType::Jet;            // small to heavy fixed wing
    case 3:  return AircraftType::Helicopter;
    case 4:  return AircraftType::Glider;
    case 5:  return AircraftType::Balloon;        // lighter than air
    case 6:  return AircraftType::Powered;        // ultralight
    case 7:  return AircraftType::Paraglider;     // hang glider or paraglider
    case 8:  return AircraftType::Parachute;
    case 10: return AircraftType::Helicopter;     // gyrocopter
    case 11:
    case 12:
    case 13: return AircraftType::Uav;
    // Added in Issue 2 of the specification.
    case 14: return AircraftType::Uav;            // model plane
    case 15: return AircraftType::Helicopter;     // heavy rotorcraft
    case 16: return AircraftType::HangGlider;
    case 17: return AircraftType::Powered;        // paramotor
    default: return AircraftType::Unknown;
  }
}

// ---------------------------------------------------------------------------
//  Receiving other aircraft
// ---------------------------------------------------------------------------
//  FLARM and ADS-L are received together, FANET only by itself: it uses a
//  different modem and there is one radio. Reception is off unless asked for:
//  listening keeps the receiver powered continuously and is the largest single
//  draw on this board.
//
//  Decoded aircraft are reported as the FLARM data port sentences, which is
//  what navigation applications understand regardless of how the frame
//  arrived. Weather stations have no standard sentence and use our own.

constexpr size_t   kMaxTargets      = 16;
constexpr uint32_t kTargetTimeoutMs = 20000;   // drop a target after silence

struct Target {
  uint32_t address  = 0;
  uint32_t lastSeen = 0;
  bool     used     = false;
};

Target   targets[kMaxTargets];

// The targets above are only addresses and timestamps, enough to count what is
// in range for the status sentence. This keeps the reports themselves, so a
// client that connects a minute later starts with what is in the air rather
// than with an empty list.
rx::Cache rxCache;
uint32_t lastStatusSentenceMs = 0;
uint32_t rxFrameCount   = 0;
uint32_t rxDecodedCount = 0;

// Whether the neighbours can be counted at all: FANET is sent at its full
// rate, and the radio is not taken by listening for another protocol.
bool countingNeighbours() {
  if (!cfg.fanetOn || !radio.ready() || !motionActive()) return false;
  return cfg.rxOn ? cfg.rxProto == 1 : cfg.autoRx;
}

Radio::Mode wantedRxMode() {
#if BENCH_KEYS
  if (rxTest.on) return kRxTestModes[rxTest.phase];
#endif
  if (!cfg.rxOn) {
    return fanetNeighbours.listening() ? Radio::Mode::Fanet : Radio::Mode::None;
  }
  return cfg.rxProto == 1 ? Radio::Mode::Fanet : Radio::Mode::FlarmAdsl;
}

const char* rxProtoName() { return cfg.rxProto == 1 ? "fanet" : "flarm and adsl"; }

// Remembers a target and reports how many are currently being tracked.
unsigned noteTarget(uint32_t address) {
  const uint32_t now = millis();
  int free = -1;

  for (size_t i = 0; i < kMaxTargets; ++i) {
    if (targets[i].used && now - targets[i].lastSeen > kTargetTimeoutMs) {
      targets[i].used = false;
    }
    if (targets[i].used && targets[i].address == address) {
      targets[i].lastSeen = now;
      address = 0;                    // already counted
    } else if (!targets[i].used && free < 0) {
      free = int(i);
    }
  }

  if (address != 0 && free >= 0) {
    targets[free] = Target{address, now, true};
  }

  unsigned count = 0;
  for (const auto& t : targets) if (t.used) ++count;
  return count;
}

unsigned trackedCount() {
  const uint32_t now = millis();
  unsigned count = 0;
  for (auto& t : targets) {
    if (t.used && now - t.lastSeen > kTargetTimeoutMs) t.used = false;
    if (t.used) ++count;
  }
  return count;
}

nmea::Own ownPosition() {
  nmea::Own own;
  own.valid = haveFix();
  if (own.valid) {
    const gnss::Position& fix = gnssFilter.position();
    own.latitude  = fix.latitude;
    own.longitude = fix.longitude;
    own.altitude  = fix.altitude;
    // The same answer every transmitted frame gives, not a guess from the
    // speed: soaring into wind is flying without ground speed.
    own.airborne  = sendAsAirborne();
  }
  return own;
}

void emitSentence(const char* line, size_t len) {
  if (len) bleWriteNmea(line, len);
}

void reportTraffic(const Traffic& t) {
  const unsigned tracked = noteTarget(t.address);
  ++rxDecodedCount;
  rxCache.note(millis(), t);

  char line[128];
  emitSentence(line, nmea::buildTraffic(line, sizeof(line), t, ownPosition()));
  bleSendTraffic(t, tracked);
}

void reportWeather(const Weather& w) {
  ++rxDecodedCount;
  rxCache.note(millis(), w);
  char line[160];
  emitSentence(line, nmea::buildWeather(line, sizeof(line), w));
  bleSendWeather(w);
}

// Everything heard in the last few minutes, sent to a client that has just
// arrived. Each report carries its real age, so nothing old is shown as if it
// had just come in.
//
// The cache holds more than the link takes in one go, so it is handed over a
// few entries at a time as the queue empties, see continueReplay().
unsigned replayNext      = rx::kMaxEntries;   // past the end: nothing to do
uint32_t replayStartedMs = 0;

void replayReceptions() {
  rxCache.expire(millis());
  replayNext      = 0;
  replayStartedMs = millis();
}

void continueReplay() {
  if (replayNext >= rxCache.capacity()) return;

  static uint32_t lastTryMs = 0;
  const uint32_t now = millis();
  if (now - lastTryMs < 20) return;
  lastTryMs = now;

  // A client that left in the middle has no queue to fill, which looks the
  // same as a full one. Given up on rather than retried forever.
  if (now - replayStartedMs > 5000) { replayNext = rxCache.capacity(); return; }

  // The most one entry produces: a position, a weather report and a name.
  constexpr size_t kEntryRoom = 512;
  const unsigned tracked = trackedCount();

  while (replayNext < rxCache.capacity() && bleEventRoom() >= kEntryRoom) {
    const rx::Entry& e = rxCache.at(replayNext++);
    if (!e.used) continue;
    const uint32_t age = (now - e.lastSeen) / 1000U;

    if (e.hasTraffic) bleSendTraffic(e.traffic, tracked, age);
    if (e.hasWeather) bleSendWeather(e.weather, age);
    // The name last: it is the one that means nothing on its own, and this way
    // it lands on an entry the client already has.
    if (e.hasName)    bleSendName(e.name, age);
  }
}

void handleRxFrame(Radio::Mode mode, const uint8_t* frame, size_t len, int16_t rssi);

// What handleRxFrame() made of the last frame, for the line on the USB port.
struct RxNote {
  const char* outcome = "";       // "ok", or why it was not used
  uint32_t    address = 0;        // the sender, where known
};
RxNote rxNote;

// One line per frame received for the pilot: protocol, frequency, when in the
// UTC second it was picked up (shortly after its end), sender, signal and
// whether it could be decoded.
void debugRx(Radio::Mode mode, bool upper, uint32_t heardMs, int16_t rssi) {
  if (!debugOpen()) return;
  const char* name = mode == Radio::Mode::Flarm ? "flarm"
                   : mode == Radio::Mode::Adsl  ? "adsl" : "fanet";
  const char* mhz  = (mode != Radio::Mode::Fanet && upper) ? "868.4" : "868.2";
  char at[12] = "-";
  if (utcClock.synced(heardMs)) {
    snprintf(at, sizeof(at), "%lu", (unsigned long)utcClock.msIntoSecond(heardMs));
  }
  char who[12] = "-";
  if (rxNote.address != 0) {
    snprintf(who, sizeof(who), "%06lX", (unsigned long)(rxNote.address & 0xFFFFFFUL));
  }
#if BENCH_KEYS
  if (radio.listening() == Radio::Mode::FlarmAdsl) {
    debugLine("rx %s %s end %s ms %s %d dBm %s, %s %d", name, mhz, at, who, int(rssi),
              rxNote.outcome, mode == Radio::Mode::Adsl ? "end" : "sync",
              int(radio.lastOtherRssi()));
    return;
  }
#endif
  debugLine("rx %s %s end %s ms %s %d dBm %s", name, mhz, at, who, int(rssi), rxNote.outcome);
}

#if BENCH_KEYS
void printRxTest() {
  static const char* const names[] = {"shared", "flarm", "adsl"};
  for (int i = 0; i < 3; ++i) {
    const RxTest::Counts& n = rxTest.counts[i];
    const uint32_t ok = n.flarmOk + n.adslOk;
    debugLine("rxtest %-6s %lu s, flarm %lu ok %lu, adsl %lu ok %lu, false %lu, mean %ld dBm",
              names[i], (unsigned long)((n.ms + 500) / 1000), (unsigned long)n.flarm,
              (unsigned long)n.flarmOk, (unsigned long)n.adsl, (unsigned long)n.adslOk,
              (unsigned long)n.falseSyncs, ok ? long(n.rssiSum / int32_t(ok)) : 0L);
  }
}

// Ends the phase that is running and counts it. One that was cut short, by the
// key or because the time was lost, has its frames counted with its time.
void closeRxTestPhase(uint32_t now) {
  if (!rxTest.started) return;
  RxTest::Counts& n = rxTest.counts[rxTest.phase];
  n.ms         += now - rxTest.sinceMs;
  n.falseSyncs += radio.falseSyncCount() - rxTest.falseAt;
  rxTest.started = false;
}

void toggleRxTest() {
  if (rxTest.on) {
    closeRxTestPhase(millis());
    printRxTest();
    rxTest.on = false;
    debugLine("rxtest ended");
    return;
  }
  rxTest    = RxTest{};
  rxTest.on = true;
  cfg.rxOn  = true;                 // until the restart, not saved
  debugLine("rxtest started, results every minute, w ends it");
}

// Phases begin when slot 0 opens and with a fresh receive plan.
void tickRxTest(uint32_t now) {
  if (!rxTest.on) return;
  if (!utcClock.synced(now)) {
    closeRxTestPhase(now);
    return;
  }
  const uint32_t ms = utcClock.msIntoSecond(now);
  if (ms < timing::kRxSlot0FromMs || ms >= timing::kRxSlot0FromMs + 100) return;
  if (rxTest.started) {
    // Half a second early will do: the next slot 0 is a second away.
    if (now - rxTest.sinceMs < RxTest::kPhaseMs - 500) return;
    closeRxTestPhase(now);
    rxTest.phase = uint8_t((rxTest.phase + 1) % 3);
    if (rxTest.phase == 0) printRxTest();
  }
  rxTest.started = true;
  rxTest.sinceMs = now;
  rxTest.falseAt = radio.falseSyncCount();
  receivePlan    = timing::ReceivePlan{};
}

void countRxTest(Radio::Mode from, int16_t rssi) {
  if (!rxTest.on || !rxTest.started) return;
  RxTest::Counts& n = rxTest.counts[rxTest.phase];
  const bool ok = strcmp(rxNote.outcome, "ok") == 0;
  if (from == Radio::Mode::Flarm) { ++n.flarm; n.flarmOk += ok; }
  if (from == Radio::Mode::Adsl)  { ++n.adsl;  n.adslOk  += ok; }
  if (ok) n.rssiSum += rssi;
}
#endif

void pollRadio() {
  fanetNeighbours.tick(millis(), countingNeighbours(), radio.loadPercent());
  // FLARM and ADS-L change channel with the slots. Without the time there is
  // nothing to decode a FLARM frame with anyway.
  const uint32_t now = millis();
#if BENCH_KEYS
  tickRxTest(now);
#endif
  const bool slotted = radio.listening() != Radio::Mode::None &&
                       radio.listening() != Radio::Mode::Fanet;
  if (slotted && utcClock.synced(now)) {
    radio.setRxUpper(receivePlan.upper(utcClock, now, uint32_t(random(0x7FFFFFFF))));
  }
#if BENCH_KEYS
  // Each pretended device sends every ten seconds, and is only heard while
  // the radio listens.
  static uint32_t lastFakeMs = 0;
  static uint8_t  nextFake   = 0;
  if (fakeNeighbours && millis() - lastFakeMs >= 10000u / fakeNeighbours) {
    lastFakeMs = millis();
    nextFake   = uint8_t((nextFake + 1) % fakeNeighbours);
    if (fanetNeighbours.listening()) fanetNeighbours.heard(0xFC0100u + nextFake, millis());
  }
#endif
  const Radio::Mode wanted = wantedRxMode();
  if (radio.listening() != wanted) {
    radio.listen(wanted);
    if (wanted == Radio::Mode::None) {
      for (auto& t : targets) t.used = false;
      rxCache.clear();
    }
  }
  if (wanted == Radio::Mode::None) return;

  uint8_t frame[64];
  // The channel stays the same through poll(): a hop happens only above.
  const bool rxUpper = radio.rxUpper();
  Radio::Mode from;
  const size_t len = radio.poll(frame, sizeof(frame), from);
  if (len == 0) return;
  const uint32_t heardMs = millis();

  // Every FANET frame begins with its type and the sender's address. Whoever
  // sent it is a neighbour, whatever the frame says.
  if (wanted == Radio::Mode::Fanet && len >= 4) {
    const bool own = frame[1] == cfg.vendorId &&
                     (uint16_t(frame[2]) | uint16_t(frame[3]) << 8) == cfg.deviceId;
    if (!own) {
      debugLine("fanet heard %02X:%02X%02X type %u, %d dBm", frame[1], frame[3], frame[2],
                unsigned(frame[0] & 0x3F), int(radio.lastRssi()));
      fanetNeighbours.heard(uint32_t(frame[1]) << 16 | uint32_t(frame[3]) << 8 | frame[2],
                            millis());
    }
  }
  // Listening to count is not the pilot asking for traffic.
  if (!cfg.rxOn) return;
  handleRxFrame(from, frame, len, radio.lastRssi());
  debugRx(from, rxUpper, heardMs, radio.lastRssi());
#if BENCH_KEYS
  countRxTest(from, radio.lastRssi());
#endif
}

// A frame as the radio delivers it, and the protocol it belongs to.
void handleRxFrame(Radio::Mode mode, const uint8_t* frame, size_t len, int16_t rssi) {
  ++rxFrameCount;
  rxNote = RxNote{"short", 0};

  switch (mode) {
    case Radio::Mode::Flarm: {
      if (len < proto::flarm::kFrameBytes) return;
      proto::flarm::Reference ref;
      ref.latitude   = gps.location.lat();
      ref.longitude  = gps.location.lng();
      ref.utcSeconds = gnssUnixTime();
      // Positions are sent relative to the receiver, and the clock keys the
      // cipher, so nothing can be decoded before we have a fix ourselves.
      rxNote.outcome = "nofix";
      if (!haveFix() || ref.utcSeconds == 0) return;

      Traffic t;
      rxNote.outcome = "undecoded";
      if (proto::flarm::decodeFrame(frame, ref, t)) {
        rxNote = RxNote{"ok", t.address};
        t.altitude -= geoidM;
        t.rssi = rssi;
        reportTraffic(t);
      }
      break;
    }

    case Radio::Mode::Fanet: {
      if (len >= 4) {
        rxNote.address = uint32_t(frame[1]) << 16 | uint32_t(frame[3]) << 8 | frame[2];
      }
      rxNote.outcome = "undecoded";
      Report r;
      if (!proto::fanet::decodeFrame(frame, len, r)) return;
      rxNote.outcome = "ok";
      if (r.kind == ReportKind::Traffic) {
        r.traffic.rssi = rssi;
        reportTraffic(r.traffic);
      } else if (r.kind == ReportKind::Weather) {
        r.weather.rssi = rssi;
        reportWeather(r.weather);
      } else if (r.kind == ReportKind::Name) {
        rxCache.note(millis(), r.name);
        bleSendName(r.name);
      }
      break;
    }

    case Radio::Mode::Adsl: {
      // The frame is Manchester encoded on air and has to be halved first.
      uint8_t body[proto::ads_l::kFrameBytes];
      if (len < 2 * sizeof(body)) return;
      rxNote.outcome = "manchester";
      if (!proto::manchesterDecode(frame, sizeof(body), body)) return;

      proto::ads_l::Decoded d;
      rxNote.outcome = "undecoded";
      if (!proto::ads_l::decodeFrame(body, d)) return;
      rxNote = RxNote{"ok", d.address};

      Traffic t;
      t.source      = Source::Adsl;
      t.address     = d.address;
      t.addressType = adslToNmeaAddressType(d.addressTable);
      t.latitude    = d.latitude;
      t.longitude   = d.longitude;
      t.altitude    = d.altitude - geoidM;
      t.groundSpeed = d.groundSpeed;
      t.climbRate   = d.climbRate;
      t.track       = d.track;
      t.hasAltitude = d.altitudeValid;
      t.hasClimb    = d.climbValid;
      t.aircraft    = adslToNmeaAircraft(d.aircraft);
      t.hasPosition = true;
      t.hasVelocity = d.speedValid;
      t.rssi        = rssi;
      reportTraffic(t);
      break;
    }

    default:
      break;
  }
}

// The heartbeat sentence is what a consumer uses to detect that a compatible
// stream is present at all, so it goes out every second while receiving.
void sendRxStatus() {
  if (!cfg.rxOn) return;
  if (millis() - lastStatusSentenceMs < 1000) return;
  lastStatusSentenceMs = millis();

  const bool transmitting = cfg.fanetOn || cfg.flarmOn || cfg.adslOn || cfg.adslLdrOn;
  char line[96];
  emitSentence(line, nmea::buildStatus(line, sizeof(line), trackedCount(),
                                       transmitting, ownPosition()));
}

// ---------------------------------------------------------------------------
//  Vario
// ---------------------------------------------------------------------------
//  Flight software takes pressure and climb from $LK8EX1, ten times a second,
//  which is what external varios send. Only with a barometer: without one
//  there is nothing the phone does not know already from the GNSS stream.
//  With an IMU, attitude and acceleration follow in $PCPROBE five times a
//  second. That sentence is LK8000's; XCTrack accepts it, but what it does
//  with it is not documented, so it is experimental here.
void sendSensorSentences() {
  static uint32_t lastBaroMs = 0, lastAttitudeMs = 0;
  const uint32_t now = millis();
  const int battery = batteryValid ? int(batteryPercent(batteryVolts)) : -1;
  char line[100];

  if (varioSensors.climbValid() && now - lastBaroMs >= 100) {
    lastBaroMs = now;
    nmea::Barometric b;
    b.pressureValid    = true;
    b.pressurePa       = varioSensors.pressurePa();
    b.altitudeM        = varioSensors.pressureAltitudeM();
    b.climbValid       = true;
    b.climbMs          = varioSensors.climbMs();
    b.temperatureValid = true;
    b.temperatureC     = varioSensors.temperatureC();
    b.batteryPercent   = battery;
    emitSentence(line, nmea::buildLk8ex1(line, sizeof(line), b));
  }

  if (varioSensors.attitudeValid() && now - lastAttitudeMs >= 200) {
    lastAttitudeMs = now;
    nmea::Attitude a;
    varioSensors.attitude(a.q);
    varioSensors.accelG(a.accelG);
    a.temperatureC   = varioSensors.temperatureC();
    a.batteryPercent = battery;
    emitSentence(line, nmea::buildPcprobe(line, sizeof(line), a));
  }
}

void varioTick() {
  if (!cfg.vario) return;
  varioSound.tick(reportedClimb(), reportedClimbValid(), flightState.airborne(), cfg.buzzerVol);
}

// ---------------------------------------------------------------------------
//  Callbacks for the BLE layer
// ---------------------------------------------------------------------------
void fillStatus(LiveStatus& st) {
  st.fix        = haveFix();
  st.sats       = satsInView();
  st.satsUsed   = gps.satellites.isValid() ? uint8_t(gps.satellites.value()) : 0;
  st.neighbours      = fanetNeighbours.count(millis());
  st.listenLevel     = uint8_t(fanetNeighbours.level());
  st.neighboursKnown = fanetNeighbours.known();
  const gnss::Position& fix = gnssFilter.position();
  st.lat        = fix.latitude;
  st.lon        = fix.longitude;
  st.altM       = fix.altitude;
  st.speedKmh   = fix.groundSpeed * 3.6f;
  st.climbMs    = reportedClimb();
  st.headingDeg = fix.track;
  st.battV      = batteryVolts;
  st.battPct    = batteryPercent(st.battV);
  st.charging   = usbPresent();
  st.fanetTx    = radio.fanetCount();
  st.flarmTx    = radio.flarmCount();
  st.adslTx     = radio.adslCount();
  st.ldrTx      = radio.ldrCount();
  st.txSkipped  = radio.skippedCount();
  st.txBusy     = radio.busyCount();
  st.load       = radio.loadPercent();
  st.flarmState = radio.lastStatus();
  st.flarmV7    = lastFrameWasV7;
  st.motionOk   = motionSensing();
  st.noMotionS  = (millis() - lastMotionMs) / 1000UL;
  st.radioOk    = radio.ready();
  st.forceAir   = forceAir;
  st.utc        = gnssUnixTime();
  st.gnssHz     = (lastSubSecondFixMs && millis() - lastSubSecondFixMs < 5000) ? 4 : 1;
  st.geoidM     = geoidM;
  st.hasPps     = board().gnssPps != kNoPin;
  st.ppsState   = uint8_t(utcClock.pulseState(millis()));
  st.reportLagMs = utcClock.reportLagMs();
  st.board      = board().name;
  st.baro       = varioSensors.hasBaro();
  st.haptic      = haptic::present();
  st.chargeState = chargeState();
  st.usbLine     = usbLine();
  st.imu        = varioSensors.hasImu();
  st.mag        = varioSensors.hasMag();
  st.flashBytes = boardFlashBytes();
}

// A client that has not been confirmed is asking to configure the device.
// This has to be noticeable without looking at the device, and it repeats: the
// prompt fires once per connection, so a pilot who missed it simply reconnects.
void onAuthPrompt() {
  // A client that keeps trying would otherwise have the device beeping
  // continuously. The prompt is rate limited; the LED keeps signalling for as
  // long as one is waiting.
  static uint32_t lastPromptMs = 0;
  const uint32_t now = millis();
  if (lastPromptMs && now - lastPromptMs < 10000) return;
  lastPromptMs = now;
  melodyAskPairing();
}

// Nobody pressed the button in time. The tone says that the request is gone
// and a press means what it usually means again.
void onAuthExpired() { melodyRefuse(); }

void onConfigChanged() {
  // Switched on from the page: the same trial as with the button.
  if (cfg.vario != varioApplied) {
    if (cfg.vario) varioSound.startTrial();
    else           varioSound.stop();
    varioApplied = cfg.vario;
  }
  radio.setTxPower(cfg.txPower);
  radio.setAccess(cfg.lbt, cfg.flarmOn, cfg.adslOn);
  radio.listen(wantedRxMode());
}
void onBeepRequest(uint8_t volume) { beepAt(1400, 180, volume); }
void onForceAir(bool on) { forceAir = on; }

// What the device is, for whoever opens the serial port. Printed at start, and
// again whenever a terminal opens the port, since nobody is listening yet at
// start.
void printBanner() {
  const uint8_t *reply = boardRadioReply();
  const bool motionOk = motionSensing();
  Serial.printf("\r\n=== Breezedude Beacon %s ===\r\n", FW_VERSION);
  Serial.printf("Board    : %s (radio reply %02X %02X %02X %02X %02X)\r\n", board().name,
                reply[0], reply[1], reply[2], reply[3], reply[4]);
  Serial.printf("Flash    : %lu bytes\r\n", (unsigned long)boardFlashBytes());
  Serial.printf("Sensors  : accel %s, baro %s, imu %s, mag %s\r\n", accel.ok() ? "yes" : "no",
                varioSensors.hasBaro() ? "yes" : "no", varioSensors.hasImu() ? "yes" : "no",
                varioSensors.hasMag() ? "yes" : "no");
  Serial.printf("BLE name : BreezedudeBeacon-%04X\r\n", cfg.deviceId);
  Serial.printf("Radio    : %s (status %d)\r\n",
                radio.ready() ? "ok" : "FAILED", radio.lastStatus());
  Serial.printf("Motion   : %s, auto-off %s, cutoff %u mV\r\n",
                motionOk ? "ok" : "NOT FOUND (motion auto-off disabled)",
                (cfg.autoOffMin && motionOk) ? "on" : "off", cfg.lowVoltMv);
  {
    int32_t e[4];
    bleServiceErrors(e);
    Serial.printf("BLE setup: nmea %ld, config %ld, tx %ld, rx %ld\r\n", (long)e[0], (long)e[1],
                  (long)e[2], (long)e[3]);
  }
  Serial.printf("Transmit : fanet %d, flarm %d, adsl %d, ldr %d, lbt %d, power %d dBm\r\n",
                cfg.fanetOn, cfg.flarmOn, cfg.adslOn, cfg.adslLdrOn, cfg.lbt, cfg.txPower);
  Serial.printf("Reset    : reason %08lX, stage %02X\r\n", (unsigned long)readResetReason(),
                stageKept);
  if (hungStage != Stage::None) {
    Serial.printf("Watchdog : the last start hung in '%s', %u in a row\r\n",
                  stageName(hungStage), unsigned(hungCount));
  }
  if (skipStage != Stage::None) {
    Serial.printf("Skipped  : %s, because the start hung there twice\r\n", stageName(skipStage));
  }
  Serial.printf("Receive  : %s\r\n", !cfg.rxOn ? "off" : rxProtoName());
  char setup[160];
  formatGnssSetup(setup, sizeof(setup));
  Serial.printf("GNSS     : %s, setup %s\r\n",
                gnssPhase == GnssPhase::Running ? "running" : "starting", setup);
  Serial.printf("In view  : %u", unsigned(satsInView()));
  for (uint8_t s = 0; s < SatsInView::kSystems; ++s) {
    const unsigned n = satsView.count(s, millis());
    if (n) Serial.printf(", %s %u", SatsInView::name(s), n);
  }
  Serial.printf("\r\n");
#if BENCH_KEYS
  Serial.printf("Bench    : keys enabled (? lists them), NOT A RELEASE BUILD\r\n");
#endif
}

// Once a second while a terminal is listening.
void debugStatus() {
  static bool wasOpen = false;
  const bool open = debugOpen();
  if (open && !wasOpen) printBanner();
  wasOpen = open;
  if (!open) return;

  const uint32_t now = millis();
  const gnss::Position& fix = gnssFilter.position();
  debugLine("st fix %d sat %u/%u hdop %.1f ghz %u sync %d pps %u air %d moving %d bat %.2f "
            "alt %.0f spd %.1f clb %.1f tx %lu/%lu/%lu/%lu skip %lu busy %lu rxerr %lu load %u nb %u lvl %u airtime %ld",
            haveFix(), gps.satellites.isValid() ? unsigned(gps.satellites.value()) : 0U,
            unsigned(satsInView()), gps.hdop.isValid() ? gps.hdop.hdop() : 0.0,
            (lastSubSecondFixMs && now - lastSubSecondFixMs < 5000) ? 4U : 1U,
            utcClock.synced(now), unsigned(utcClock.pulseState(now)), sendAsAirborne(),
            motionActive(), double(batteryVolts),
            double(fix.altitude), double(fix.groundSpeed), double(fix.climbRate),
            (unsigned long)radio.fanetCount(), (unsigned long)radio.flarmCount(),
            (unsigned long)radio.adslCount(), (unsigned long)radio.ldrCount(),
            (unsigned long)radio.skippedCount(), (unsigned long)radio.busyCount(),
            (unsigned long)radio.rxStartFailures(),
            unsigned(radio.loadPercent()), unsigned(fanetNeighbours.count(now)),
            unsigned(fanetNeighbours.level()),
            (long)radio.airtimeLeftMs());
}

// A radio that did not start is asked again every ten seconds. It used to be
// asked once: a chip that was slow at that one moment left the beacon silent
// until it was switched off and on, with nothing to show for it.
void retryRadio() {
  static uint32_t lastTryMs = 0;
  if (radio.ready() || skipping(Stage::Radio) || millis() - lastTryMs < 10000) return;
  lastTryMs = millis();
  const bool ok = radio.begin(cfg.txPower);
  radio.setAccess(cfg.lbt, cfg.flarmOn, cfg.adslOn);
  debugLine("radio start tried again: %s (status %d)", ok ? "ok" : "failed", radio.lastStatus());
}

#if BENCH_KEYS
// Test traffic for the receive path, from the USB port: one aircraft for each
// protocol and format, placed around our own position, and a weather station.
// The frames are built by the encoders and go through the code a received
// frame goes through, so what a navigation app is sent for them can be
// checked without a second transmitter. Whatever the receive setting is.
void injectTestFrames() {
  if (!haveFix() || gnssUnixTime() == 0) {
    debugLine("test frames need a fix");
    return;
  }
  const gnss::Position& own = gnssFilter.position();
  const double north = 1.0 / 111320.0;                               // degrees per metre
  const double east  = north / cos(own.latitude * 3.14159265358979 / 180.0);

  {
    // FANET: 500 m north, 300 m west, 120 m above; eastwards at 36 km/h,
    // climbing 1.5 m/s. Then its name, and a weather station.
    const proto::fanet::Identity id{0x11, 0x0001};
    proto::fanet::State s;
    s.latitude    = own.latitude + 500.0 * north;
    s.longitude   = own.longitude - 300.0 * east;
    s.altitude    = own.altitude + 120.0f;
    s.groundSpeed = 36.0f;
    s.climbRate   = 1.5f;
    s.track       = 90.0f;
    uint8_t tracking[proto::fanet::kTrackingBytes];
    handleRxFrame(Radio::Mode::Fanet, tracking, proto::fanet::buildTracking(id, s, tracking), -70);
    uint8_t name[proto::fanet::kNameMaxBytes];
    handleRxFrame(Radio::Mode::Fanet, name, proto::fanet::buildName(id, "Test Pilot", name), -70);
    static const uint8_t weather[] = {0x04, 0xBD, 0x0B, 0x08, 0x7A, 0x2B, 0x2C, 0x43, 0x9A, 0x1D,
                                      0x0B, 0x2A, 0x40, 0x32, 0x50, 0x7D, 0x86, 0x1C, 0x0F};
    handleRxFrame(Radio::Mode::Fanet, weather, sizeof(weather), -80);
  }

  for (int i = 0; i < 2; ++i) {
    // FLARM, once in each format: 1000 and 1500 m south, 200 m east, 50 m
    // below; northwards at 25 m/s, sinking 2 m/s. A glider.
    proto::flarm::State s;
    s.latitude    = own.latitude - (1000.0 + 500.0 * i) * north;
    s.longitude   = own.longitude + 200.0 * east;
    s.altitude    = own.altitude + geoidM - 50.0f;
    s.groundSpeed = 25.0f;
    s.climbRate   = -2.0f;
    s.track       = 0.0f;
    s.utcSeconds  = gnssUnixTime();
    s.address     = 0xDD0002u + uint32_t(i);
    s.airborne    = true;
    s.aircraft    = proto::flarm::Aircraft::Glider;
    uint8_t frame[proto::flarm::kFrameBytes];
    proto::flarm::buildFrame(s, i ? proto::flarm::Format::V6 : proto::flarm::Format::V7, frame);
    handleRxFrame(Radio::Mode::Flarm, frame, sizeof(frame), -85);
  }

  {
    // ADS-L: 2000 m east, 300 m above; westwards at 40 m/s, level. A light
    // aircraft with an ICAO address.
    proto::ads_l::State s;
    s.latitude     = own.latitude;
    s.longitude    = own.longitude + 2000.0 * east;
    s.altitude     = own.altitude + geoidM + 300.0f;
    s.groundSpeed  = 40.0f;
    s.climbRate    = 0.0f;
    s.track        = 270.0f;
    s.addressTable = 5;
    s.address      = 0x3F0004u;
    s.aircraft     = uint8_t(proto::ads_l::Aircraft::LightFixedWing);
    s.flightState  = 2;
    uint8_t body[proto::ads_l::kFrameBytes];
    proto::ads_l::buildFrame(s, body);
    uint8_t air[2 * proto::ads_l::kFrameBytes];
    proto::manchesterEncode(body, sizeof(body), air);
    handleRxFrame(Radio::Mode::Adsl, air, sizeof(air), -90);
  }
  debugLine("test frames: fanet 110001, flarm DD0002 DD0003, ads-l 3F0004, weather BD080B");
}

#if BENCH_KEYS
// Looks for a pulse-per-second line: every pin configured as an input gets
// its input buffer connected for three seconds, is sampled every millisecond,
// and is put back as it was. Outputs and the pins of peripherals are left
// alone. Prints the pins that changed, with how often and when they rose.
void scanForPulses() {
  NRF_GPIO_Type* ports[2] = {NRF_P0, NRF_P1};
  uint32_t saved[2][32];
  for (int p = 0; p < 2; ++p)
    for (int i = 0; i < 32; ++i) {
      saved[p][i] = ports[p]->PIN_CNF[i];
      const bool input = (saved[p][i] & GPIO_PIN_CNF_DIR_Msk) == 0;
      if (input) ports[p]->PIN_CNF[i] = saved[p][i] & ~GPIO_PIN_CNF_INPUT_Msk;
    }
  delay(2);
  uint16_t changes[64] = {};
  uint32_t rises[64][4] = {};
  uint32_t last[2] = {ports[0]->IN, ports[1]->IN};
  const uint32_t start = millis();
  while (millis() - start < 3000) {
    watchdogFeed();
    for (int p = 0; p < 2; ++p) {
      const uint32_t now = ports[p]->IN;
      uint32_t diff = now ^ last[p];
      while (diff) {
        const int i = __builtin_ctz(diff);
        diff &= diff - 1;
        const int k = p * 32 + i;
        if (changes[k] < 65535) ++changes[k];
        if ((now >> i) & 1) {
          for (int r = 0; r < 4; ++r) if (!rises[k][r]) { rises[k][r] = millis() - start; break; }
        }
      }
      last[p] = now;
    }
    delayMicroseconds(1000);
  }
  for (int p = 0; p < 2; ++p)
    for (int i = 0; i < 32; ++i) ports[p]->PIN_CNF[i] = saved[p][i];
  for (int k = 0; k < 64; ++k) {
    if (!changes[k]) continue;
    Serial.printf("pin P%d.%02d: %u changes, rising at %lu %lu %lu %lu ms\r\n", k / 32, k % 32,
                  unsigned(changes[k]), (unsigned long)rises[k][0], (unsigned long)rises[k][1],
                  (unsigned long)rises[k][2], (unsigned long)rises[k][3]);
  }
  Serial.printf("pin scan done\r\n");
}
#endif

// Single keys from the terminal, for testing on the bench.
void debugCommands() {
  while (Serial.available() > 0) {
    const int key = Serial.read();
    switch (key) {
      case 'a':
        forceAir = !forceAir;
        debugLine("force air %d", forceAir);
        break;
      case 'f':
        // configured -> V6 -> V7 -> alternating -> configured
        flarmFormatOverride = flarmFormatOverride < 0 ? 6 : flarmFormatOverride == 6 ? 7
                              : flarmFormatOverride == 7 ? 0 : -1;
        debugLine("flarm format %d (-1 as configured: %u, 0 alternating)", flarmFormatOverride,
                  cfg.flarmProto);
        break;
      case 't':
        injectTestFrames();
        break;
      case 'g':
        showGsv = !showGsv;
        break;
      case 'S':
        scanForPulses();
        break;
      case 'b': {
        int32_t e[4];
        bleServiceErrors(e);
        debugLine("ble setup: nmea %ld, config %ld, tx %ld, rx %ld; connected %d, open %d",
                  (long)e[0], (long)e[1], (long)e[2], (long)e[3], int(bleConnected()), int(bleLinkOpen()));
        debugLine("charger: charging line %d, charged line %d, usb line %d, vbus %d; haptic %d",
                  board().chargingPin != kNoPin ? digitalRead(board().chargingPin) : -1,
                  board().chargedPin != kNoPin ? digitalRead(board().chargedPin) : -1,
                  board().usbDetectPin != kNoPin ? digitalRead(board().usbDetectPin) : -1,
                  int(usbPresent()), int(haptic::present()));
        break;
      }
      case 'u': {
        // What P0.04 carries: its voltage, without pull, 200 times over two
        // seconds. A divider shows a steady fraction of the supply, a pulse
        // line low with highs, an open pin whatever it floats to.
        detachInterrupt(board().gnssPps);
        pinMode(board().gnssPps, INPUT);
        analogReadResolution(12);
        analogReference(AR_INTERNAL_3_0);
        int lo = 4096, hi = -1; long sum = 0;
        for (int i = 0; i < 200; ++i) {
          const int v = analogRead(PIN_A1);
          lo = v < lo ? v : lo; hi = v > hi ? v : hi; sum += v;
          watchdogFeed();
          delay(10);
        }
        debugLine("P0.04 analog: min %d max %d mean %ld of 4095, at 3.0 V full scale",
                  lo, hi, sum / 200);
        pinMode(board().gnssPps, INPUT);
        attachInterrupt(board().gnssPps, onPpsEdge, RISING);
        break;
      }
      case 'y':
        // The pulse whatever the fix, to see whether the line is wired at all.
        gnssSend("$PAIR752,4,200");
        debugLine("asked for a pulse whatever the fix");
        break;
      case 'i': {
        // Raw interrupt flags over two seconds of receiving, without clearing
        // them: what the chip detects, preamble, sync word, a whole frame.
        uint32_t seen = 0;
        const uint32_t start = millis();
        while (millis() - start < 2000) { seen |= radio.irqFlagsNow(); watchdogFeed(); delay(2); }
        debugLine("irq flags while %s: polled %08lX, at the line %08lX", rxProtoName(),
                  (unsigned long)seen, (unsigned long)radio.takeIrqSeen());
        break;
      }
      case 'v':
        // what to receive for the pilot, until the restart: FANET, or FLARM and ADS-L
        cfg.rxOn    = true;
        cfg.rxProto = cfg.rxProto == 1 ? 0 : 1;
        debugLine("receiving %s, %lu channel changes so far, %lu receive starts failed, "
                  "%lu frames, %lu of them false, last length %u",
                  rxProtoName(),
                  (unsigned long)radio.rxHops(), (unsigned long)radio.rxStartFailures(),
                  (unsigned long)radio.rxDoneCount(), (unsigned long)radio.falseSyncCount(),
                  unsigned(radio.lastReportedLength()));
        break;
      case 'w':
        toggleRxTest();
        break;
      case 'R':
        cfg.rxOn = !cfg.rxOn;                  // until the restart, not saved
        fanetNeighbours.forget();
        debugLine("receiving for the pilot %d", int(cfg.rxOn));
        break;
      case 'n':
        fakeNeighbours = fakeNeighbours == 0 ? 4 : fakeNeighbours == 4 ? 25 : 0;
        debugLine("pretending %u FANET devices", unsigned(fakeNeighbours));
        break;
      case 'p':
      case 'P':
        benchPressFor = key == 'P' ? 5000 : 150;
        benchPressMs  = millis() | 1;
        debugLine("button pressed for %lu ms", (unsigned long)benchPressFor);
        break;
      case 'x':
        debugLine("switching off");
        enterSystemOff();                      // with a cable in: to charging
        break;
      case 'r':
        debugLine("restart");
        delay(50);
        NVIC_SystemReset();
        break;
      // Faults to recover from: the receiver at one fix a second, the receiver
      // searching for GPS alone, and a start that hangs at the sensors.
      case '1':
        gnssSend("$PAIR050,1000");
        debugLine("receiver set to one fix a second");
        break;
      case 'c':
        gnssSend("$PAIR066,1,0,0,0,0,0");
        debugLine("receiver set to GPS alone");
        break;
      case 'J':
        // The receiver's own jamming detection: $PAIRSPF,1 good, 2 and 3
        // jamming detected.
        gnssSend("$PAIR391,1");
        debugLine("receiver: jamming detection on");
        break;
      case 'K':
        // Full cold start: the receiver forgets time, position, orbits and
        // what it has stored of them, and searches the whole sky again.
        gnssSend("$PAIR007");
        debugLine("receiver: full cold start");
        break;
      case 'G':
        // The receiver without any supply for five seconds, its backup
        // domain included, and started again from scratch.
        debugLine("receiver: main and backup supply off for 5 s");
        digitalWrite(board().gnssEnable, LOW);
        if (board().gnssBackup != kNoPin) digitalWrite(board().gnssBackup, LOW);
        for (int i = 0; i < 50; ++i) { watchdogFeed(); delay(100); }
        if (board().gnssBackup != kNoPin) digitalWrite(board().gnssBackup, HIGH);
        delay(50);
        gnssStart();
        debugLine("receiver started again");
        break;
      case 'd':
        // Switched on and left alone for a second and a half.
        digitalWrite(board().gnssEnable, LOW);
        delay(500);
        digitalWrite(board().gnssEnable, HIGH);
        delay(1500);
        gnssSearchSent = false;
        gnssEnter(GnssPhase::LockSleep);
        debugLine("receiver left to fall asleep");
        break;
      case 'h':
        debugLine("hanging, as if in the sensors");
        enterStage(Stage::Sensors);
        for (;;) {}
      case '?':
        debugLine("keys: a = transmit as if flying, f = next FLARM format, t = test traffic, g = GSV, R = receive on/off, v = receive FANET or FLARM with ADS-L, w = compare sync words, n = 4, 25, no FANET devices");
        debugLine("keys: p = press the button, P = hold it 5 s, x = off, r = restart, 1 = receiver at 1 Hz, c = GPS alone, d = deaf, h = hang");
        break;
      default:
        break;
    }
  }
}
#else
// A release build takes nothing from the port. It is read all the same, so
// that a host that keeps sending does not sit on a full buffer.
void debugCommands() {
  while (Serial.available() > 0) (void)Serial.read();
}
#endif

}  // namespace

// The part of the start that runs has taken too long, see stageTimer().
extern "C" void TIMER4_IRQHandler(void) { NVIC_SystemReset(); }

// ===========================================================================
void setup() {
  // Before anything else: several pins mean different things on the two
  // boards, and the radio is the one part that can say which this is.
  stageBegin();
  boardDetect();
  boardInit();
  utcClock.setLatencyMs(board().gnssLatencyMs);
  watchdogStart();

  enterStage(Stage::Config);
  cfgSetDefaults();
  cfgLoad();

  // A power-off that did not take effect on the last run, before anything else
  // gets a chance to enable the SoftDevice again.
  if (NRF_POWER->GPREGRET == kPowerOffRetryMagic) {
    NRF_POWER->GPREGRET = 0;
    retryPowerOff();
  }

  Serial.begin(115200);
  buzzerInit();
  stageReport();

  // Devices whose clocks agree must not pick the same moment in a slot, so the
  // sequence starts somewhere else on every unit.
  randomSeed(NRF_FICR->DEVICEID[0] ^ NRF_FICR->DEVICEID[1] ^ micros());

  // Refuse to start on an empty battery, before asking for the wake gesture.
  enterStage(Stage::Battery);
  measureBattery();
  if (batteryBelowCutoff()) {
    melodyRefuse();
    enterSystemOff();
  }

  // Whatever restarted the chip, the device comes back in the state it was
  // in. Only the button switches it on.
  const uint32_t reason = readResetReason();
  if (reason & POWER_RESETREAS_OFF_Msk) {
    // The button woke it from system-off.
    confirmWake();
  } else if (reason & POWER_RESETREAS_VBUS_Msk) {
    // A cable was plugged into a device that was switched off.
    chargingIdle(true);
  } else if (!cfgPowerIntent()) {
    // Off before the restart. A reset with no reason recorded is a power-up,
    // which is how plugging in or pulling out a cable can arrive; any other
    // reason is the firmware's own, such as switching off while charging.
    if (usbPresent()) chargingIdle(reason == 0);
    else              enterSystemOff();
  }
  // On from here, until switched off.
  cfgSetPowerIntent(true);

  // The accelerometer is the T1000-E's. The X1 has none, and its bus is
  // better not asked for parts that are not there.
  enterStage(Stage::Sensors);
  bool accelOk = false;
  if (!skipping(Stage::Sensors)) {
    i2cStart();
    if (board().id == BoardId::T1000E) accelOk = accel.begin();
    varioSensors.begin();
    hapticStart();
  }
  varioSound.begin();
  // Already on at power-up: the trial says so, as switching it on would.
  varioApplied = cfg.vario;
  if (cfg.vario) varioSound.startTrial();
  const bool motionOk = accelOk || varioSensors.motionOk();
  lastMotionMs = millis();

  enterStage(Stage::Radio);
  const bool radioOk = !skipping(Stage::Radio) && radio.begin(cfg.txPower);
  radio.setAccess(cfg.lbt, cfg.flarmOn, cfg.adslOn);

  // The name lives in the scan response, which has its own 31 byte budget, so
  // 21 characters plus the two byte header fit comfortably.
  char name[32];
  snprintf(name, sizeof(name), "BreezedudeBeacon-%04X", cfg.deviceId);
  enterStage(Stage::Bluetooth);
  bleBegin(name);
  bleSetStatusProvider(fillStatus);
  bleSetConfigChangedCb(onConfigChanged);
  bleSetAuthPromptCb(onAuthPrompt);
  bleSetAuthExpiredCb(onAuthExpired);
  bleSetReplayCb(replayReceptions);
  bleSetBeepCb(onBeepRequest);
  bleSetForceAirCb(onForceAir);

  if (!wakeConfirmed) {
    digitalWrite(board().ledGreen, HIGH);
    feel(haptic::Effect::On);
    melodyOn();
  }
  digitalWrite(board().ledGreen, LOW);

  (void)radioOk;
  (void)motionOk;
  printBanner();

  // Last, because it has to be talked to at once: see GnssPhase.
  enterStage(Stage::Gnss);
  if (!skipping(Stage::Gnss)) gnssStart();

  enterStage(Stage::Loop);
}

// ---------------------------------------------------------------------------
void loop() {
  watchdogFeed();
  stageTick();
  pollGnss();
  gnssTick();
  batteryTick();
  blePoll();
  continueReplay();
  handleButton();
  debugCommands();
  sendFanet();
  sendFlarm();
  sendAdsl();
  sendAdslLdr();
  pollRadio();
  sendRxStatus();
  varioSensors.poll();
  sendSensorSentences();
  varioTick();
  updateLeds();

  if (millis() - lastStatusMs >= 1000) {
    lastStatusMs = millis();
    bleSetBattery(batteryPercent(batteryVolts));
    bleSendStatus();
    debugStatus();
    checkAutoOff();
    retryRadio();

    // Changes are written once they have settled rather than only at the end
    // of the session, and the result is reported so a failure is visible in
    // the configuration page instead of being discovered at the next start.
    const CfgSaveResult saved = cfgSaveIfSettled();
    if (saved != CfgSaveResult::None) bleSendSaved(saved == CfgSaveResult::Ok);
  }

  // Let the processor sleep until the next tick. Without this the loop spins
  // flat out, which costs several milliamps for nothing: everything it polls
  // is either buffered or slower than a millisecond.
  delay(1);
}
