#include "slot_clock.h"

namespace timing {

// ---------------------------------------------------------------------------
void SecondClock::onReport(uint32_t nowMs) {
  const uint32_t estimate = nowMs - latencyMs_;

  // After a gap the old reports say nothing about the present.
  if (count_ && nowMs - lastMs_ > kSyncTimeoutMs) {
    count_ = 0;
    next_  = 0;
  }

  history_[next_] = estimate;
  next_ = (next_ + 1) % kReportHistory;
  if (count_ < kReportHistory) ++count_;
  lastMs_ = nowMs;

  // Each stored report implies a second boundary. Measured against the newest
  // one, pick the earliest: -500..499 ms, wrapping within the second. The
  // stored values are older than the estimate, so the subtraction is done that
  // way round to stay clear of unsigned wrap-around.
  int32_t earliest = 0;
  for (unsigned i = 0; i < count_; ++i) {
    int32_t offset = -int32_t((estimate - history_[i]) % 1000U);
    if (offset < -500) offset += 1000;
    if (offset < earliest) earliest = offset;
  }
  refMs_ = estimate + uint32_t(earliest);

  // With a steady pulse, how long this report took is no longer a guess.
  const bool steady = pulseSeen_ && pulseSteady_ >= kPulsesToTrust &&
                      (nowMs - pulseMs_) < kPulseTimeoutMs;
  reportLagMs_ = steady ? int32_t((nowMs - pulseMs_) % 1000U) : -1;
}

void SecondClock::onPulse(uint32_t edgeMs) {
  if (pulseSeen_) {
    const uint32_t gap = edgeMs - pulseMs_;
    const bool oneSecond = gap >= 1000U - kPulseToleranceMs && gap <= 1000U + kPulseToleranceMs;
    if (!oneSecond)              pulseSteady_ = 0;
    else if (pulseSteady_ < 255) ++pulseSteady_;
  }
  pulseMs_   = edgeMs;
  pulseSeen_ = true;
}

bool SecondClock::synced(uint32_t nowMs) const {
  return count_ > 0 && (nowMs - lastMs_) < kSyncTimeoutMs;
}

PulseState SecondClock::pulseState(uint32_t nowMs) const {
  if (!pulseSeen_ || (nowMs - pulseMs_) >= kPulseTimeoutMs) return PulseState::None;
  if (pulseSteady_ < kPulsesToTrust || !synced(nowMs)) return PulseState::Rejected;

  // How far the second the pulse marks lies from the one the reports imply,
  // the short way round. Either may be the later of the two, and the
  // subtraction has to be done from the later one to survive the millisecond
  // counter wrapping.
  uint32_t apart = (int32_t(pulseMs_ - refMs_) >= 0) ? (pulseMs_ - refMs_) % 1000U
                                                     : (refMs_ - pulseMs_) % 1000U;
  if (apart > 500U) apart = 1000U - apart;
  return apart <= kPulseAgreementMs ? PulseState::InUse : PulseState::Rejected;
}

uint32_t SecondClock::msIntoSecond(uint32_t nowMs) const {
  if (precise(nowMs)) return (nowMs - pulseMs_) % 1000U;
  return (nowMs - refMs_) % 1000U;
}

// ---------------------------------------------------------------------------
bool SecondWatch::isNew(uint32_t start) {
  // The reference moves by a few milliseconds from report to report, so two
  // readings belong to the same second when they are close, not when they are
  // equal. The subtraction wraps in either direction.
  const uint32_t apart = start - second_;
  if (seen_ && (apart < 500U || apart > 0xFFFFFFFFU - 500U)) return false;
  second_ = start;
  seen_   = true;
  return true;
}

// ---------------------------------------------------------------------------
bool SlotTimer::due(const SecondClock& clock, const Window& window,
                    uint32_t nowMs, uint32_t entropy) {
  if (!clock.synced(nowMs)) {
    armed_ = false;
    second_.reset();
    return false;
  }

  if (second_.isNew(clock.secondStart(nowMs))) {
    const uint32_t span = uint32_t(window.end) - uint32_t(window.begin);
    armed_  = true;
    offset_ = uint16_t(window.begin + (span ? entropy % span : 0U));
  }

  if (!armed_) return false;

  const uint32_t ms = clock.msIntoSecond(nowMs);
  if (ms < offset_) return false;

  // One chance per second. Past the deadline the frame would leave in the
  // wrong slot, where it helps nobody and may collide with someone else.
  armed_ = false;
  return ms < window.deadline;
}

bool SlotTimer::defer(const SecondClock& clock, const Window& window,
                      uint32_t nowMs, uint32_t delayMs) {
  if (!clock.synced(nowMs) || !second_.started()) return false;
  const uint32_t target = clock.msIntoSecond(nowMs) + delayMs;
  if (target >= window.deadline) return false;
  offset_ = uint16_t(target);
  armed_  = true;
  return true;
}

// ---------------------------------------------------------------------------
void AdslSchedule::follow(const SecondClock& clock, uint32_t nowMs) {
  if (!clock.synced(nowMs)) {
    second_.reset();
    return;
  }
  if (second_.isNew(clock.secondStart(nowMs))) current_ = next_;
}

void AdslSchedule::done(uint32_t entropy) {
  if (inBlock_ == kAdslSwapBlock) {
    inBlock_     = 0;
    swapUpper_   = !swapUpper_;
    swappedOnce_ = false;
  }

  // Every other frame of the block is on the frequency to be swapped. Each of
  // those still to come, this one included, is as likely as the others.
  next_.upper = !current_.upper;
  const unsigned candidates = (kAdslSwapBlock - inBlock_ + 1) / 2;
  const bool swap = !swappedOnce_ && next_.upper == swapUpper_ && entropy % candidates == 0;
  if (swap) swappedOnce_ = true;
  next_.early = next_.upper != swap;
  ++inBlock_;
}

// ---------------------------------------------------------------------------
bool ReceivePlan::upper(const SecondClock& clock, uint32_t nowMs, uint32_t entropy) {
  const uint32_t ms    = clock.msIntoSecond(nowMs);
  const bool     slot0 = rxInSlot0(ms);
  // Slot 1 runs on into the next second and still belongs to the one before.
  const uint32_t start = nowMs - ms - (ms < kRxSlot0FromMs ? 1000U : 0U);

  Slot& slot = slots_[slot0 ? 0 : 1];
  if (slot.watch.isNew(start)) {
    if (slot.inBlock == kRxSwapBlock) {
      slot.inBlock     = 0;
      slot.swappedOnce = false;
    }
    // Each slot still to come in the block is as likely as the others.
    slot.swap = !slot.swappedOnce && entropy % (kRxSwapBlock - slot.inBlock) == 0;
    slot.swappedOnce |= slot.swap;
    ++slot.inBlock;
  }
  return slot0 == slot.swap;
}

}  // namespace timing
