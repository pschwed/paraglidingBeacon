#pragma once
// ===========================================================================
//  Transceiver
// ---------------------------------------------------------------------------
//  One radio serves every protocol, so the modem is switched between LoRa
//  and FSK many times a second. This class owns that state and takes finished
//  frames from the protocol layer; it does not know how they were built, nor
//  when they are due. Which chip it talks to, LR1110 or LR2021, is behind
//  ChipDriver (radio_chip.h).
// ===========================================================================

#include <Arduino.h>
#include <RadioLib.h>
#include <SPI.h>

#include "airtime.h"
#include "radio_chip.h"

class Radio {
 public:
  // FlarmAdsl is for receiving only: both at once, on one channel at a time.
  enum class Mode : uint8_t { None, Fanet, Flarm, Adsl, AdslLdr, FlarmAdsl };

  // What became of a frame.
  enum class Result : uint8_t {
    Sent,
    NoBudget,   // the airtime account is spent; try again in a later second
    Busy,       // the channel is in use or has to rest; retryDelayMs() says when
    Failed,     // the radio refused
  };

  Radio();

  bool begin(int8_t txPower);
  void setTxPower(int8_t txPower);

  // How the band is shared, see airtime.h. With `lbt` the radio listens
  // before every frame and the polite limits apply, without it the 1 % duty
  // cycle. The switched on slotted protocols are what FANET gives way to.
  void setAccess(bool lbt, bool flarmOn, bool adslOn);

  Result sendFanet(const uint8_t* data, size_t len);
  // FLARM's first slot is on the lower channel, its second on the upper one.
  Result sendFlarm(const uint8_t* data, size_t len, bool upperChannel);
  // FANET's coding rate, 4/5 to 4/8, for the frames sent from now on. A
  // receiver reads it from each frame's header, so listening is not affected.
  void setFanetCodingRate(uint8_t denominator);

  // Always on the lower channel, which is where receivers listen for FLARM in
  // the first slot of the second.

  // ADS-L uses both channels; which one is right depends on the slot the
  // caller is transmitting in.
  Result sendAdsl(const uint8_t* data, size_t len, bool upperChannel);

  // ADS-L on its low data rate channel in the O-band, 869.525 MHz. Takes the
  // same frame as sendAdsl() and wraps it as that channel wants it. Always at
  // the chip's full power, which is what the channel is for, and outside the
  // airtime account, which belongs to the other band.
  Result sendAdslLdr(const uint8_t* data, size_t len);

  // After Result::Busy: how long to wait before trying again.
  uint32_t retryDelayMs() const { return retryMs_; }

  // ---- receive ----------------------------------------------------------
  // Selects what to listen for: Mode::Fanet, or Mode::FlarmAdsl for those two
  // together. Mode::Flarm and Mode::Adsl listen for the whole sync word of one,
  // for comparison on the bench. Mode::None leaves the radio idle,
  // which is what keeps the current draw down when reception is switched off.
  bool listen(Mode mode);
  // The channel to receive the slotted protocols on, see timing::ReceivePlan.
  // Takes effect at once while receiving.
  void setRxUpper(bool upper);
  // The channel FLARM and ADS-L are listened for on right now: 868.4 MHz
  // when true, 868.2 otherwise. FANET is always on 868.2.
  bool rxUpper() const { return rxUpper_; }
  Mode listening() const { return rxMode_; }

  // Returns the length of a frame that arrived since the last call, or 0, and
  // in `from` which protocol it is: Fanet, Flarm or Adsl.
  size_t poll(uint8_t* buf, size_t cap, Mode& from);
  int16_t lastRssi() const { return rssi_; }
  // The other reading of the last frame received by the shared sync word, for
  // the bench: at the sync word for FLARM, at the end of the capture for ADS-L.
  int16_t lastOtherRssi() const { return otherRssi_; }

  // Puts the chip into its lowest power state and lets go of the bus, for
  // switching the device off. begin() is needed again afterwards.
  void shutdown();

  bool     ready()       const { return ready_; }
  int      lastStatus()  const { return status_; }
  uint32_t fanetCount()  const { return fanetCount_; }
  uint32_t flarmCount()  const { return flarmCount_; }
  uint32_t adslCount()   const { return adslCount_; }
  uint32_t ldrCount()    const { return ldrCount_; }
  uint32_t skippedCount() const { return skipped_; }   // frames over budget
  uint32_t busyCount()    const { return busy_; }      // channel found in use
  uint32_t rxStartFailures() const { return rxStartFailures_; }
  uint32_t rxHops() const { return rxHops_; }   // changes of receive channel
  // What the chip reported for the last frames, for the bench.
  uint32_t rxDoneCount() const { return rxDone_; }
  uint16_t lastReportedLength() const { return lastLen_; }
  // Captures that turned out to be neither FLARM nor ADS-L.
  uint32_t falseSyncCount() const { return falseSyncs_; }
  // Interrupt flags seen while receiving since the last call, OR-ed together.
  uint32_t takeIrqSeen() { const uint32_t f = irqSeen_; irqSeen_ = 0; return f; }
  uint32_t irqFlagsNow() { return ready_ ? chip_->irqFlags() : 0; }
  // Percent of the FLARM and ADS-L frames that found the channel in use
  // lately, see airtime::Load. 0 without listening before talk.
  uint8_t  loadPercent()  const { return lbt_ ? load_.percent() : 0; }

  // How the last frame spent its time, in microseconds: setting the modem up,
  // listening, and the transmit call. The emission begins after the first two
  // and ends a little before the third is over.
  uint32_t lastSetupUs()  const { return setupUs_; }
  uint32_t lastListenUs() const { return listenUs_; }
  uint32_t lastTxUs()     const { return txUs_; }

  // What the airtime account holds, in milliseconds of time on air. Full is
  // 3000 without listening first and 9000 with it; FANET waits when it is low.
  int32_t  airtimeLeftMs() { return int32_t(budget_.levelUs(millis()) / 1000); }

 private:
  bool initChip();
  bool select(Mode mode, float frequencyMhz);
  bool apply(Mode mode, float frequencyMhz);
  Result send(Mode mode, float frequencyMhz, const uint8_t* data, size_t len,
              uint32_t costUs, uint32_t reserveUs);
  Result transmitNow(Mode mode, const uint8_t* data, size_t len, uint32_t& tookUs);
  bool channelClear();
  bool resumeReceive();

  SPIClass    spi_;
  Module      module_;
  ChipDriver* chip_       = nullptr;   // made in begin(), once the board is known
  Mode     mode_       = Mode::None;   // what the modem is configured for
  float    frequency_  = 0.0f;
  int8_t   power_      = 14;
  bool     chipUp_     = false;        // reset and calibrated
  bool     ready_      = false;
  int      status_     = 0;
  uint32_t fanetCount_ = 0;
  uint8_t  fanetCr_    = 5;
  uint32_t flarmCount_ = 0;
  uint32_t adslCount_  = 0;
  uint32_t ldrCount_   = 0;
  Mode     rxMode_     = Mode::None;
  bool     rxUpper_    = false;
  bool     receiving_  = false;
  int16_t  rssi_       = 0;
  int16_t  otherRssi_  = 0;

  airtime::Budget  budget_;
  airtime::OffTime offTime_;
  airtime::Load    load_;
  bool     lbt_        = false;
  uint32_t reserveUs_  = 0;      // what FANET leaves for FLARM and ADS-L
  uint32_t retryMs_    = 0;
  uint32_t skipped_    = 0;
  uint32_t busy_       = 0;
  uint32_t rxStartFailures_ = 0;
  uint32_t rxHops_     = 0;
  uint32_t rxDone_     = 0;
  uint16_t lastLen_    = 0;
  uint32_t falseSyncs_ = 0;
  uint32_t irqSeen_    = 0;
  int16_t  startReceiveFresh();
  uint32_t setupUs_    = 0;
  uint32_t listenUs_   = 0;
  uint32_t txUs_       = 0;
};
