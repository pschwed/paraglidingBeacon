#pragma once
// ===========================================================================
//  Where in the UTC second are we?
//
//  FLARM and ADS-L do not transmit whenever they like. Each second is divided
//  into two slots, 400 to 800 ms and 800 to 1200 ms after the second starts,
//  and in Europe each slot belongs to one of two frequencies:
//
//                 slot 0 (400..800)   slot 1 (800..1200)
//      FLARM         868.2 MHz           868.4 MHz
//      ADS-L, OGN    868.4 MHz           868.2 MHz
//
//  FLARM goes out in both, as dedicated FLARM devices do, its second frame
//  after the second has ended (kFlarmUpperWindow). ADS-L goes out once a
//  second and alternates between the two frequencies with every frame (spec
//  C.2.5), so each second it has one of the two slots. One frame in four uses
//  the slot FLARM has on that frequency instead of its own, for receivers
//  that hop in FLARM's order, see AdslSchedule.
//
//  Receivers hop between the two in step with this, so a frame sent at the
//  right frequency but in the wrong slot is simply not heard. A ground station
//  listening on one frequency all the time does not show the problem, which is
//  how it goes unnoticed.
//
//  ADS-L has a third channel besides, in another band, see kAdslLdrWindow.
//
//  The start of the second is estimated from when the GNSS receiver's report
//  arrives. A board with a pulse-per-second line knows it exactly instead, as
//  long as the pulses are there and agree with the reports. Plain arithmetic,
//  no hardware, so it can be tested on a host.
// ===========================================================================

#include <cstdint>

namespace timing {

// How long after the start of a second the position sentence of the receiver's
// report has arrived in full. Measured on a T1000-E against NTP-corrected time
// (tools/measure_timing.py): with four reports a second, the sentence of the
// full second is complete 37 to 50 ms after it, 45 ms in the middle, and the
// earliest of five, which is what the clock goes by, about 44 ms. One device
// and one receiver firmware, so the windows below still allow for an error of
// kClockToleranceMs either way.
constexpr uint32_t kSentenceLatencyMs = 45;     // T1000-E; the X1 sets its own
constexpr int      kClockToleranceMs  = 35;

// A frame is not on the air the moment it is due. Measured on the same
// device: setting the modem up takes 9 ms, listening 10 ms, and the emission
// begins about 3 ms into the transmit call, so 22 ms after the frame was due
// with listening and 12 ms without. It is over at most 40 ms after it was due,
// and the radio is free again after at most 46 ms, which includes going back
// to receive where that is switched on.
constexpr int kEmissionLeadMinMs = 10;
constexpr int kEmissionEndMaxMs  = 40;
constexpr int kRadioBusyMaxMs    = 46;

// A report can only ever be seen late, never early: the loop may have been
// busy when it came in. The earliest of the last few reports is therefore the
// best estimate. Keeping only a few of them means a genuine shift, such as the
// receiver aligning its output to UTC once it has a fix, is followed within
// seconds rather than held against forever.
constexpr unsigned kReportHistory = 5;

// Without a report for this long the estimate is no longer trusted.
constexpr uint32_t kSyncTimeoutMs = 3000;

// ---- pulse per second -------------------------------------------------------
// The line is only believed while it behaves like one: edges one second apart,
// this many times in a row, the last one recent, and marking a second that
// lies within reach of the one the reports imply. A line that floats, a pin
// that turns out to carry something else, or a receiver that pulses before it
// has aligned itself to UTC all fail one of these, and the estimate from the
// reports is used as if there were no line.
constexpr uint32_t kPulseToleranceMs = 20;    // around the 1000 ms between edges
constexpr uint8_t  kPulsesToTrust    = 2;     // intervals, so three edges
constexpr uint32_t kPulseTimeoutMs   = 2500;
constexpr uint32_t kPulseAgreementMs = 250;

enum class PulseState : uint8_t {
  None,       // no edges, or none lately
  Rejected,   // edges, but irregular or at odds with the reports
  InUse,
};

class SecondClock {
 public:
  // Call when the position sentence of a report has been received in full.
  void onReport(uint32_t nowMs);

  // How long after the second that is, for the receiver of this board. The
  // T1000-E's is kSentenceLatencyMs; the X1's receiver takes longer.
  void setLatencyMs(uint32_t ms) { latencyMs_ = ms; }
  uint32_t latencyMs() const { return latencyMs_; }

  // Call with the local time of each rising edge of the pulse-per-second line.
  void onPulse(uint32_t edgeMs);

  // Reports are needed either way: the pulse says where the second starts,
  // not that the receiver has a fix or which second it is.
  bool synced(uint32_t nowMs) const;

  // Whether the phase comes from the pulse rather than from the reports. The
  // transmit windows may then use the slot up to its edges.
  bool precise(uint32_t nowMs) const { return pulseState(nowMs) == PulseState::InUse; }
  PulseState pulseState(uint32_t nowMs) const;

  // How long after the pulse the last report was complete, which is what
  // kSentenceLatencyMs assumes without being able to measure it. -1 without
  // a steady pulse.
  int32_t reportLagMs() const { return reportLagMs_; }

  // Milliseconds since the start of the current UTC second, 0..999.
  uint32_t msIntoSecond(uint32_t nowMs) const;

  // Local time at which the current UTC second started.
  uint32_t secondStart(uint32_t nowMs) const { return nowMs - msIntoSecond(nowMs); }

  void reset() {
    count_ = 0;
    next_  = 0;
    pulseSeen_ = false;
    pulseSteady_ = 0;
    reportLagMs_ = -1;
  }

 private:
  uint32_t history_[kReportHistory] = {};   // estimated second starts
  unsigned count_  = 0;                     // how many of them are filled
  unsigned next_   = 0;
  uint32_t refMs_  = 0;                     // local time of a second boundary
  uint32_t lastMs_ = 0;                     // when the last report came in

  uint32_t latencyMs_   = kSentenceLatencyMs;
  uint32_t pulseMs_     = 0;                // local time of the last edge
  bool     pulseSeen_   = false;
  uint8_t  pulseSteady_ = 0;                // intervals of one second in a row
  int32_t  reportLagMs_ = -1;
};

// A stretch of the second in which one transmission is allowed to start.
// A moment between `begin` and `end` is picked at random for each second, so
// that devices whose clocks agree do not transmit on top of each other. If the
// radio was busy at that moment the frame may still go out up to `deadline`;
// after that the second is skipped rather than sent in the wrong slot.
struct Window {
  uint16_t begin;
  uint16_t end;
  uint16_t deadline;
};

// When a frame is due, by this device's clock. The emission follows by
// kEmissionLeadMinMs to kEmissionEndMaxMs, and the clock may be off by
// kClockToleranceMs: with both, every emission has to lie inside its slot,
// and a host test holds the windows to that.
//
// ADS-L is kept inside the "Direct" slot, 450 to 1000 ms (spec C.5), so of
// slot 1 only the first 200 ms are open to it. C.5 is written for the HDR
// channel; on these two it is a choice that keeps clear of what receivers
// following the slot convention might not expect, not a requirement.
//
// FLARM's slot 0, 868.2 MHz, from the moment the slot opens. It is as wide as
// the ADS-L window after it allows: the wider, the less often two beacons send
// at once.
constexpr Window kFlarmWindow     {425, 590, 650};

// ADS-L, seen from the change of slots at 800 ms: the low data rate frame in
// the middle, the frame on the main channels before or after it. What mirrors
// is the time on the air, typically 662 to 742, 760 to 840 and 858 to 938 ms;
// a frame starts some 22 ms after it is due, so the windows themselves do not.
//
// Either window is used on either frequency. They are 75 ms wide because a
// beacon is deaf for some 36 ms while it sends: the narrower the window, the
// more often two beacons send at once and miss each other. A busy channel
// costs at least another 37 ms, so only a frame due in the first part of a
// window gets a second attempt.
constexpr Window kAdslEarlyWindow {640, 715, 725};   // slot 0
constexpr Window kAdslLateWindow  {836, 911, 921};   // slot 1

// ADS-L on its low data rate channel, 869.525 MHz, in every second. Nobody
// hops there, so the two slots mean nothing to it; what binds it is the Direct
// slot. The window overlaps both of the above by a little: whichever of the
// two frames finds the radio taken waits for it, and the deadlines leave the
// time for that.
constexpr Window kAdslLdrWindow   {738, 809, 870};

// FLARM's slot 0 frame in a second whose ADS-L frame goes out early on the
// same frequency, 868.2 MHz: over earlier, so that the frequency has had
// its 100 ms of rest (airtime.h) by the time the ADS-L window opens.
constexpr Window kFlarmAheadWindow{425, 505, 580};

// FLARM's second slot, on 868.4 MHz. Devices that also send FANET listen and
// send there only (SoftRF-MB issue 13), so a beacon in slot 0 alone may not be
// seen by them.
//
// The slot runs from 800 to 1200 ms, but 800 to 967 belong to the late ADS-L
// frame. What is left is the time after the second, and this window is given
// in the next second's terms: 0 to 110 ms there is 1000 to 1110 of the slot.
// The frame is keyed with the second the slot began in, as receivers expect
// and as the FANET+ devices do, whose frames were logged up to 1320 ms.
//
// In 0.6.2 the window was 972 to 990 ms, before the second, so that the key
// came out right by itself. Two beacons side by side then sent within a few
// milliseconds of each other in every second, each deaf to the other while
// sending its own: one received the other in 3 % of the seconds in slot 1
// against 55 % in slot 0, and lost 9 % of its own frames to the channel being
// busy (issue 12, measured by its reporter).
constexpr Window kFlarmUpperWindow{0, 110, 125};      // of the next second

// LoRa frames are not slotted, but they occupy the radio for some tens of
// milliseconds, so they are kept clear of the windows above. This one opens
// when FLARM's frame of the slot before is either under way or given up. Due
// inside the window, a frame leaves 868.2 MHz its 100 ms of rest before FLARM
// opens. The deadline is early on purpose: beacons whose five seconds have
// fallen into step meet again every time, and one that finds no gap by then
// goes a second later, out of step with the others.
constexpr Window kFanetWindow     {125, 250, 330};

// ---- receiving -----------------------------------------------------------------
// FLARM has two slots a second in Europe: 400 to 800 ms on 868.2 MHz and 800
// to 1200 ms on 868.4. Devices that send FANET as well send their FLARM only
// in the second, to keep it off FANET's frequency: Skytraxx 5, Oudie N and the
// current Maxx II were logged between 840 and 1320 ms on 868.4 (SoftRF-MB
// issue 13, October 2026). Listening on 868.2 alone, this beacon never heard
// them. ADS-L is the other way round: 868.4 in its first slot, 450 to 800 ms, and
// 868.2 in its second, though not every sender keeps to that order. Which of the
// two frequencies is listened on in a slot is decided by ReceivePlan.
//
// These two moments are the only ones at which the receiver changes frequency.
// Slot 1 lasts until the next slot 0 opens, for the late ones. The change itself takes the radio some milliseconds, so
// a frame at the very start of a slot is missed.
constexpr uint32_t kRxSlot0FromMs = 400;
constexpr uint32_t kRxSlot1FromMs = 800;         // to 400 of the next second

constexpr bool rxInSlot0(uint32_t msIntoSecond) {
  return msIntoSecond >= kRxSlot0FromMs && msIntoSecond < kRxSlot1FromMs;
}

// Notices when a new UTC second has begun.
class SecondWatch {
 public:
  // True on the first call in a second that starts at `start`.
  bool isNew(uint32_t start);
  bool started() const { return seen_; }
  void reset() { seen_ = false; }

 private:
  uint32_t second_ = 0;
  bool     seen_   = false;
};

// Decides, once per UTC second, when a transmission is due.
class SlotTimer {
 public:
  // True exactly once per second, at the moment picked for it. `entropy` is
  // any random number; it is only consumed when a new second begins.
  bool due(const SecondClock& clock, const Window& window, uint32_t nowMs,
           uint32_t entropy);

  // For a frame that was due but could not go out, because the channel was in
  // use or the frequency still had to rest: picks a new moment `delayMs` from
  // now, still in this second. Returns false, and leaves the second skipped,
  // when that moment would be past the deadline.
  bool defer(const SecondClock& clock, const Window& window, uint32_t nowMs,
             uint32_t delayMs);

 private:
  SecondWatch second_;        // the second the state belongs to
  uint16_t offset_ = 0;       // chosen moment within it
  bool     armed_  = false;   // a moment was chosen and not yet used
};

// ---- which ADS-L frame goes where --------------------------------------------
// The frequency changes with every frame. The slot that goes with it is 868.4
// early and 868.2 late, which is what SoftRF and this beacon hop by. Others
// hop in FLARM's order: GATAS (countryregulations_v2.hpp) and, going by the
// one test there is, XC Tracer, which picked up ADS-L on 868.2 MHz before 800
// ms (SoftRF-MB issue 26). To them the usual slots are never there. So one
// frame in every kAdslSwapBlock is swapped into the other slot.
//
// Which of the block it is is random, so that nobody hopping in some rhythm of
// seconds misses every one of them; the frequency that is swapped alternates
// from block to block, so that each comes round at least every ten frames or
// so. With blocks of five the swaps on one frequency fell into step with
// GATAS's own cycle (simulated).
constexpr unsigned kAdslSwapBlock = 4;

class AdslSchedule {
 public:
  // Call before anything that asks where this second's frame goes, with the
  // time that is then also given to SlotTimer::due(). What is chosen for a
  // second holds until it is over, for the frames that make way as well.
  void follow(const SecondClock& clock, uint32_t nowMs);

  // This second's frame is through, sent or lost: choose the next one.
  void done(uint32_t entropy);

  bool upper() const { return current_.upper; }      // 868.4 MHz
  bool early() const { return current_.early; }      // before 800 ms
  bool swapped() const { return current_.upper != current_.early; }

  const Window& window() const { return current_.early ? kAdslEarlyWindow : kAdslLateWindow; }
  const Window& flarmWindow() const {
    return current_.early && !current_.upper ? kFlarmAheadWindow : kFlarmWindow;
  }

 private:
  struct Slot { bool upper; bool early; };
  Slot        current_{false, false};   // this second's
  Slot        next_{false, false};      // from the next second on
  SecondWatch second_;
  uint8_t     inBlock_     = 1;         // frames of the block chosen; the first is above
  bool        swapUpper_   = true;      // the frequency this block swaps
  bool        swappedOnce_ = false;     // and whether it has
};

// ---- which channel is received on -------------------------------------------------
// FLARM and ADS-L are received at the same time (proto/fsk_sync.h), but on one
// frequency at a time, and in each slot they are on different ones. FLARM comes
// first: three slots in four are spent on its frequency, 868.2 MHz in slot 0
// and 868.4 in slot 1, and one in four on the other, which is where ADS-L is.
// ADS-L sent in FLARM's order is heard in the three.
//
// The two slots of a second are drawn separately, each in blocks of four with
// the one that is swapped at a random place. Nothing is assumed about how many
// devices send in one slot only, so both give up the same share. Random,
// because a fixed rhythm would fall into step with a sender's and then never
// hear it; in blocks, so that the wait for the next one has an end.
constexpr unsigned kRxSwapBlock = 4;

class ReceivePlan {
 public:
  // Whether to listen on 868.4 MHz now. `entropy` is any random number; it is
  // only consumed when a slot opens.
  bool upper(const SecondClock& clock, uint32_t nowMs, uint32_t entropy);

 private:
  struct Slot {
    SecondWatch watch;             // the slot the choice belongs to
    uint8_t     inBlock     = 0;   // slots of the block chosen
    bool        swappedOnce = false;
    bool        swap        = false;
  };
  Slot slots_[2];
};

}  // namespace timing
