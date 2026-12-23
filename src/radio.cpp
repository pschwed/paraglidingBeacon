#include "radio.h"

#include <nrf_gpio.h>

#include "board.h"
#include "proto/bits.h"
#include "proto/ads_l.h"
#include "proto/flarm.h"
#include "proto/fsk_sync.h"

// Restores the old behaviour of resetting the chip before every frame. It
// costs a third of a second per frame and makes slot timing impossible, so it
// is only here as a way back should a chip turn out to need it.
#ifndef RADIO_REINIT_EACH_FRAME
#define RADIO_REINIT_EACH_FRAME 0
#endif

namespace {

// ---- board ----------------------------------------------------------------
// The crystal oscillator is supplied from the chip's DIO3, on both boards.
constexpr float kTcxoVoltage = 1.6f;

// ---- FANET: LoRa ------------------------------------------------------------
constexpr float   kFanetFrequency  = 868.2f;  // MHz
constexpr float   kFanetBandwidth  = 250.0f;  // kHz
constexpr uint8_t kFanetSpreading  = 7;
constexpr uint8_t kFanetCodingRate = 5;       // 4/5
constexpr uint8_t kFanetSyncWord   = 0xF1;
constexpr uint16_t kFanetPreamble  = 12;

// ---- FLARM and ADS-L: 2-FSK, 100 kbit/s, Manchester in software ------------
constexpr float    kLowerChannel  = 868.2f;   // MHz
constexpr float    kUpperChannel  = 868.4f;   // MHz
constexpr float    kFskBitrate    = 100.0f;   // kbit/s
constexpr float    kFskDeviation  = 50.0f;    // kHz
// Receive side only. The signal is 200 kHz wide by Carson's rule, so the next
// narrower filter setting would cut into it.
constexpr float    kFskBandwidth  = 234.3f;   // kHz
constexpr uint16_t kFskPreamble   = 8;        // bits

using proto::fsk::kAdslAirBytes;
using proto::fsk::kAdslSyncWord;
using proto::fsk::kFlarmAirBytes;
using proto::fsk::kFlarmSyncWord;

// ---- ADS-L low data rate: 2-GFSK, 38.4 kbit/s, no line coding (spec C.3) ----
//  Another band, 869.4 to 869.65 MHz, which allows 500 mW e.r.p. and 10 % duty
//  cycle. The frame is the one sent on the other two channels, in a different
//  wrapping (proto::ads_l::buildLdrPacket).
constexpr float    kLdrFrequency  = 869.525f;  // MHz
constexpr float    kLdrBitrate    = 38.4f;     // kbit/s
constexpr float    kLdrDeviation  = 12.5f;     // kHz
constexpr float    kLdrBandwidth  = 78.2f;     // kHz, receive side only
// The spec asks for 20 to 27 dBm e.r.p. on this channel. This is what both
// chips can deliver, and the antenna takes some of it away again.
constexpr int8_t   kLdrPowerDbm   = 22;

// The preamble is "10" forty times, 80 bits, followed by the sync word B4 2B.
// The chip is given the last 48 bits of the preamble as part of its sync
// word, and sends the 32 before them itself. Which of the two alternating
// patterns a chip uses for its own preamble is not something every data sheet
// says, and this way the bits a receiver locks on to before the sync word are
// right whichever it is.
constexpr uint16_t kLdrPreamble   = 32;        // bits, from the chip
constexpr uint8_t  kLdrSyncWord[] = {0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xB4, 0x2B};
constexpr size_t   kLdrAirBytes   = proto::ads_l::kLdrPacketBytes;

const LoraSettings kFanet = {kFanetFrequency, kFanetBandwidth, kFanetSpreading,
                             kFanetCodingRate, kFanetSyncWord, kFanetPreamble};

template <size_t N>
FskSettings fskFor(const uint8_t (&syncWord)[N], size_t airBytes, float frequencyMhz) {
  return {frequencyMhz, kFskBitrate, kFskDeviation, kFskBandwidth, kFskPreamble,
          syncWord, uint8_t(N), uint8_t(airBytes), RADIOLIB_SHAPING_0_5};
}

const FskSettings kLdr = {kLdrFrequency, kLdrBitrate, kLdrDeviation, kLdrBandwidth,
                          kLdrPreamble, kLdrSyncWord, sizeof(kLdrSyncWord),
                          uint8_t(kLdrAirBytes), RADIOLIB_SHAPING_1_0};

// ---- sharing the band, see airtime.h ----------------------------------------
// Time on air of the slotted frames, which have a fixed length.
const uint32_t kFlarmCostUs = airtime::fskUs(kFlarmAirBytes, kFskPreamble, 8, 100000);
const uint32_t kAdslCostUs  = airtime::fskUs(kAdslAirBytes, kFskPreamble, 8, 100000);

uint32_t fanetCostUs(size_t len, uint8_t codingRate) {
  return airtime::loraUs(len, kFanetSpreading, 250000, codingRate, kFanetPreamble);
}

// What FANET leaves in the account for each second of FLARM and ADS-L, so
// that the slotted protocols are not the ones that go short.
constexpr uint32_t kReserveSeconds = 2;

// Clear channel assessment. The standard measures its threshold at the
// antenna: 15 dB above the sensitivity it requires, which for 200 to 250 kHz
// of channel comes to -79 and -78 dBm, for an antenna with no gain over a
// dipole. This antenna has less, which would allow a higher figure at the
// chip; -85 dBm stays clear of that and well above the noise floor.
constexpr float    kCcaThresholdDbm = -85.0f;
constexpr uint32_t kCcaSettleUs     = 300;    // receiver up and RSSI valid
constexpr uint8_t  kCcaSamples      = 8;      // 2 ms in all; the minimum is 0.16 ms
constexpr uint32_t kCcaStepUs       = 250;

// Random pause after a busy channel, before listening again. ADS-L asks for
// 15 to 250 ms (spec C.2); the others keep short pauses, because their slot
// would be over before a long one ended.
constexpr uint32_t kBackoffMinMs  = 5;
constexpr uint32_t kBackoffSpanMs = 20;
constexpr uint32_t kAdslBackoffMinMs  = 15;
constexpr uint32_t kAdslBackoffSpanMs = 236;
// The low data rate channel: 10 to 50 ms (spec C.3).
constexpr uint32_t kLdrBackoffMinMs   = 10;
constexpr uint32_t kLdrBackoffSpanMs  = 41;

unsigned channelOf(float frequencyMhz) { return frequencyMhz > 868.3f ? 1U : 0U; }

}  // namespace

Radio::Radio()
    : spi_(NRF_SPIM2, PIN_LR_MISO, PIN_LR_SCK, PIN_LR_MOSI),
      module_(PIN_LR_NSS, PIN_LR_IRQ, PIN_LR_RST, PIN_LR_BUSY, spi_) {}

// ---------------------------------------------------------------------------
bool Radio::begin(int8_t txPower) {
  power_ = txPower;
  if (!chip_) chip_ = makeChipDriver(board().radio, &module_);
  spi_.begin();
  ready_ = initChip();
  return ready_;
}

void Radio::setTxPower(int8_t txPower) {
  power_ = txPower;
  mode_  = Mode::None;               // force a reconfiguration
}

// Resets and calibrates the chip and leaves it configured for FANET. This is
// the slow part, a third of a second, and happens once rather than per frame.
bool Radio::initChip() {
  chipUp_ = false;
  mode_   = Mode::None;
  // A chip that is being reset is not listening, whatever it did before.
  // Left set, poll() went on waiting for a frame that could not come.
  receiving_ = false;

  if (!chip_) return false;
  status_ = chip_->begin(kFanet, power_, kTcxoVoltage);
  if (status_ != RADIOLIB_ERR_NONE) return false;

  chipUp_    = true;
  mode_      = Mode::Fanet;
  frequency_ = kFanetFrequency;
  return true;
}

// ---------------------------------------------------------------------------
//  Modem configuration
// ---------------------------------------------------------------------------
//  Every setting is sent again on each switch rather than only the ones that
//  differ. Changing the packet type resets the modulation and packet
//  parameters inside the chip, and the handful of commands takes a few
//  milliseconds. The sequences are in radio_chip.cpp.
bool Radio::apply(Mode mode, float frequencyMhz) {
  switch (mode) {
    case Mode::Fanet: {
      LoraSettings lora = kFanet;
      lora.frequencyMhz = frequencyMhz;
      lora.codingRate   = fanetCr_;
      status_ = chip_->applyLora(lora, power_);
      break;
    }
    case Mode::Flarm:
      status_ = chip_->applyFsk(fskFor(kFlarmSyncWord, kFlarmAirBytes, frequencyMhz), power_);
      break;
    case Mode::Adsl:
      status_ = chip_->applyFsk(fskFor(kAdslSyncWord, kAdslAirBytes, frequencyMhz), power_);
      break;
    case Mode::FlarmAdsl:
      status_ = chip_->applyFsk(fskFor(proto::fsk::kSharedSyncWord, proto::fsk::kCaptureBytes,
                                       frequencyMhz), power_);
      break;
    case Mode::AdslLdr:
      status_ = chip_->applyFsk(kLdr, kLdrPowerDbm);
      break;
    default:
      return false;
  }
  return status_ == RADIOLIB_ERR_NONE;
}


bool Radio::select(Mode mode, float frequencyMhz) {
  if (RADIO_REINIT_EACH_FRAME && mode != mode_) chipUp_ = false;
  if (!chipUp_ && !initChip()) return false;

  if (mode == mode_ && frequencyMhz == frequency_) return true;

  if (!apply(mode, frequencyMhz)) {
    // The chip refused something. Rather than give up on the frame, start it
    // from scratch once; if that does not help either, the caller is told.
    if (!initChip() || !apply(mode, frequencyMhz)) {
      mode_ = Mode::None;
      return false;
    }
  }
  mode_      = mode;
  frequency_ = frequencyMhz;
  return true;
}

// ===========================================================================
//  Transmit
// ===========================================================================
void Radio::setAccess(bool lbt, bool flarmOn, bool adslOn) {
  lbt_ = lbt;
  budget_.setRule(lbt ? airtime::kPolite : airtime::kDutyCycle, millis());
  // FLARM goes out twice a second, once in each slot, ADS-L once.
  reserveUs_ = kReserveSeconds * ((flarmOn ? 2 * kFlarmCostUs : 0) + (adslOn ? kAdslCostUs : 0));
}

// Starts receiving from standby. The LR2021 answers "parameter error" to the
// commands that start receiving while it is receiving already, where the
// LR1110 takes them; on an X1 every FANET frame was then held back as if the
// channel were busy, with listening before talk and receiving both on
// (reported from a device, issue 8). Standby first costs one short command.
int16_t Radio::startReceiveFresh() {
  chip_->standby();
  const int16_t s = chip_->startReceive();
  if (s != RADIOLIB_ERR_NONE) ++rxStartFailures_;
  return s;
}

// Listens on the frequency the modem is set to. Measured, this takes 10 ms
// after a change of modem and 4 ms without one: the sampling itself is 2 ms,
// the rest is the receiver starting and the level being read over the bus.
// The radio is back in standby afterwards.
bool Radio::channelClear() {
  receiving_ = false;
  // A radio that cannot listen cannot say the channel is free.
  if (startReceiveFresh() != RADIOLIB_ERR_NONE) return false;

  delayMicroseconds(kCcaSettleUs);
  float loudest = -200.0f;
  for (uint8_t i = 0; i < kCcaSamples; ++i) {
    const float rssi = chip_->instantRssi();          // stays in receive
    if (rssi > loudest) loudest = rssi;
    delayMicroseconds(kCcaStepUs);
  }
  chip_->standby();
  return loudest < kCcaThresholdDbm;
}

// Everything every frame goes through: the account, the pause on the
// frequency, the modem, listening, and the transmission itself.
Radio::Result Radio::send(Mode mode, float frequencyMhz, const uint8_t* data, size_t len,
                          uint32_t costUs, uint32_t reserveUs) {
  if (!ready_) return Result::Failed;

  const uint32_t now     = millis();
  const unsigned channel = channelOf(frequencyMhz);

  if (!budget_.affordable(now, costUs, reserveUs)) {
    ++skipped_;
    return Result::NoBudget;
  }
  if (lbt_) {
    const uint32_t wait = offTime_.waitMs(now, channel);
    if (wait) {
      retryMs_ = wait;
      return Result::Busy;
    }
  }

  const uint32_t setupStartUs = micros();
  if (!select(mode, frequencyMhz)) return Result::Failed;
  setupUs_ = micros() - setupStartUs;

  uint32_t tookUs = 0;
  const Result r = transmitNow(mode, data, len, tookUs);
  if (r == Result::Busy) return r;

  // Booked whether or not the radio reported success, at the time the frame
  // is on the air, which is known exactly: preamble, sync word and payload at
  // the bit rate. Not at how long the transmit call took. That was the rule
  // here once, to be on the safe side, until the call was measured: 13 ms for
  // a frame of 5 ms, the rest being bus transfers before and after. Booked
  // that way, FLARM and ADS-L alone came to more than the account refills,
  // and after some ten minutes of flight FANET all but stopped.
  (void)tookUs;
  const uint32_t endMs = millis();
  budget_.charge(endMs, costUs);
  offTime_.transmitted(endMs, channel);
  return r;
}

// Listens, if that is switched on, and transmits on whatever the modem is set
// to. Result::Busy means nothing went out.
Radio::Result Radio::transmitNow(Mode mode, const uint8_t* data, size_t len, uint32_t& tookUs) {
  const uint32_t listenStartUs = micros();
  const bool clear = !lbt_ || channelClear();
  listenUs_ = micros() - listenStartUs;
  txUs_     = 0;
  // The slotted protocols only: their attempts come at random moments of a
  // slot everybody shares, which makes them a fair sample of it.
  if (lbt_ && (mode == Mode::Flarm || mode == Mode::Adsl)) load_.sample(!clear);
  if (!clear) {
    ++busy_;
    switch (mode) {
      case Mode::Adsl:
        retryMs_ = kAdslBackoffMinMs + uint32_t(random(kAdslBackoffSpanMs));
        break;
      case Mode::AdslLdr:
        retryMs_ = kLdrBackoffMinMs + uint32_t(random(kLdrBackoffSpanMs));
        break;
      default:
        retryMs_ = kBackoffMinMs + uint32_t(random(kBackoffSpanMs));
        break;
    }
    resumeReceive();
    return Result::Busy;
  }

  receiving_ = false;
  const uint32_t startUs = micros();
  status_ = chip_->transmit(data, len);
  tookUs = micros() - startUs;
  txUs_  = tookUs;
  return status_ == RADIOLIB_ERR_NONE ? Result::Sent : Result::Failed;
}

void Radio::setFanetCodingRate(uint8_t denominator) {
  if (denominator < 5 || denominator > 8 || denominator == fanetCr_) return;
  fanetCr_ = denominator;
  if (mode_ == Mode::Fanet) mode_ = Mode::None;      // the modem is set again
  // A receiver that runs does not need the new rate, but would hold the old
  // settings for the next frame sent; that one sets the modem anyway.
}

Radio::Result Radio::sendFanet(const uint8_t* data, size_t len) {
  // FANET is the one that gives way: it leaves room for the slotted frames.
  const Result r = send(Mode::Fanet, kFanetFrequency, data, len, fanetCostUs(len, fanetCr_), reserveUs_);
  if (r == Result::Sent) ++fanetCount_;
  resumeReceive();
  return r;
}

Radio::Result Radio::sendFlarm(const uint8_t* data, size_t len, bool upperChannel) {
  const Result r = send(Mode::Flarm, upperChannel ? kUpperChannel : kLowerChannel, data, len,
                        kFlarmCostUs, 0);

  // The FSK settings are sent afresh for the next frame. A run of consecutive
  // frames on one configuration was once seen to stop being received after
  // the first, and re-sending costs 9 ms.
  mode_ = Mode::None;

  if (r == Result::Sent) ++flarmCount_;
  resumeReceive();
  return r;
}

Radio::Result Radio::sendAdsl(const uint8_t* data, size_t len, bool upperChannel) {
  if (len != proto::ads_l::kFrameBytes) return Result::Failed;
  uint8_t air[kAdslAirBytes];
  proto::manchesterEncode(data, len, air);
  const Result r = send(Mode::Adsl, upperChannel ? kUpperChannel : kLowerChannel,
                        air, sizeof(air), kAdslCostUs, 0);

  mode_ = Mode::None;

  if (r == Result::Sent) ++adslCount_;
  resumeReceive();
  return r;
}

// The airtime account and the pause per frequency are those of the band
// around 868.3 MHz and do not apply here. This band allows 10 % duty cycle,
// and one frame of 9 ms a second, which is all the caller ever asks for, is
// under 1 %.
Radio::Result Radio::sendAdslLdr(const uint8_t* data, size_t len) {
  if (!ready_ || len != proto::ads_l::kFrameBytes) return Result::Failed;

  uint8_t air[kLdrAirBytes];
  proto::ads_l::buildLdrPacket(data, air);

  Result r = Result::Failed;
  const uint32_t setupStartUs = micros();
  const bool selected = select(Mode::AdslLdr, kLdrFrequency);
  setupUs_ = micros() - setupStartUs;
  if (selected) {
    uint32_t tookUs = 0;
    r = transmitNow(Mode::AdslLdr, air, sizeof(air), tookUs);
  }

  // The next frame of any kind sets the modem up afresh, its power included.
  mode_ = Mode::None;

  if (r == Result::Sent) ++ldrCount_;
  resumeReceive();
  return r;
}

// ---------------------------------------------------------------------------
//  Following the reference firmware for this board: back to standby, release
//  the oscillator supply, which also resets the chip into a state that sleep
//  can always be entered from, then sleep without retaining anything.
void Radio::shutdown() {
  // A chip that was never started in this session may be sitting in standby
  // from its own power-on, which draws a milliamp for as long as the battery
  // lasts. It has to be brought up once to be told to sleep.
  if (!chip_) chip_ = makeChipDriver(board().radio, &module_);
  if (!chipUp_) {
    spi_.begin();
    initChip();
  }
  if (chipUp_) chip_->sleep();
  spi_.end();

  // A falling edge on chip select is what wakes the radio, so that line is
  // held high, by a pull-up rather than driven so that it rides through the
  // wake-up reset untouched. Reset stays released. The remaining lines are
  // parked so that nothing floats into an input buffer on either side.
  nrf_gpio_cfg_input(g_ADigitalPinMap[PIN_LR_NSS], NRF_GPIO_PIN_PULLUP);
  nrf_gpio_cfg_input(g_ADigitalPinMap[PIN_LR_SCK], NRF_GPIO_PIN_PULLDOWN);
  nrf_gpio_cfg_input(g_ADigitalPinMap[PIN_LR_MOSI], NRF_GPIO_PIN_PULLDOWN);
  nrf_gpio_cfg_default(g_ADigitalPinMap[PIN_LR_MISO]);
  nrf_gpio_cfg_default(g_ADigitalPinMap[PIN_LR_BUSY]);
  nrf_gpio_cfg_default(g_ADigitalPinMap[PIN_LR_IRQ]);

  chipUp_    = false;
  ready_     = false;
  receiving_ = false;
  mode_      = Mode::None;
}

// ===========================================================================
//  Receive
// ===========================================================================
//  FLARM and ADS-L share a modem setting and are received together, see
//  proto/fsk_sync.h. FANET is LoRa and needs the radio to itself. Listening is
//  therefore an explicit choice, and Mode::None leaves the chip idle rather
//  than burning current in a receive state nobody reads.
bool Radio::listen(Mode mode) {
  rxMode_ = mode;
  if (!ready_ || mode == Mode::None) {
    receiving_ = false;
    if (ready_) chip_->standby();
    return true;
  }
  return resumeReceive();
}

void Radio::setRxUpper(bool upper) {
  if (upper == rxUpper_) return;
  rxUpper_ = upper;
  ++rxHops_;
  if (receiving_ && rxMode_ != Mode::Fanet) resumeReceive();
}

bool Radio::resumeReceive() {
  if (!ready_ || rxMode_ == Mode::None) return false;
  // FANET has one channel; FLARM and ADS-L change with the slots.
  const float channel = (rxMode_ != Mode::Fanet && rxUpper_) ? kUpperChannel : kLowerChannel;
  if (!select(rxMode_, channel)) return false;

  status_ = startReceiveFresh();
  receiving_ = (status_ == RADIOLIB_ERR_NONE);
  return receiving_;
}

size_t Radio::poll(uint8_t* buf, size_t cap, Mode& from) {
  from = rxMode_;
  if (!receiving_) {
    // Transmitting takes the radio away from us, so pick listening back up.
    if (rxMode_ != Mode::None) resumeReceive();
    return 0;
  }

  // The chip raises its interrupt line when a frame is complete. Asking it
  // over the bus on every pass instead would keep the bus and the processor
  // busy for nothing.
  if (digitalRead(PIN_LR_IRQ) == LOW) return 0;
  irqSeen_ |= chip_->irqFlags();

  if (!chip_->frameReceived()) {
    chip_->clearIrq();
    resumeReceive();
    return 0;
  }

  size_t len = chip_->frameLength();
  ++rxDone_;
  lastLen_ = uint16_t(len);
  const bool shared = rxMode_ == Mode::FlarmAdsl;
  uint8_t capture[proto::fsk::kCaptureBytes];
  if (len == 0 || len > cap || (shared && (len != sizeof(capture) || cap < kFlarmAirBytes))) {
    chip_->clearIrq();
    resumeReceive();
    return 0;
  }

  const int16_t state = chip_->readFrame(shared ? capture : buf, len);
  rssi_ = int16_t(chip_->frameRssi());
  otherRssi_ = shared ? int16_t(chip_->fskSyncRssi()) : rssi_;
  chip_->clearIrq();

  // readData leaves the chip in standby, so listening has to be restarted for
  // the next frame.
  resumeReceive();
  if (state != RADIOLIB_ERR_NONE) return 0;
  if (!shared) return len;

  proto::fsk::Kind kind;
  len = proto::fsk::split(capture, buf, kind);
  if (kind == proto::fsk::Kind::None) ++falseSyncs_;
  from = kind == proto::fsk::Kind::Adsl ? Mode::Adsl : Mode::Flarm;
  // The capture is as long as a FLARM frame. Behind an ADS-L frame its last
  // bytes are noise, and the chip's reading for the frame is that of the noise:
  // -92 dBm for a sender that has -58 with the whole sync word (measured on a
  // T1000-E). The reading at the sync word is not touched by what follows.
  if (from == Mode::Adsl) {
    const int16_t atSync = otherRssi_;
    otherRssi_ = rssi_;
    rssi_      = atSync;
  }
  return len;
}
