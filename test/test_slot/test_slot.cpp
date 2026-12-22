// Host tests for the UTC second estimate and the transmit slot timing.

#include <initializer_list>

#include <unity.h>

#include "slot_clock.h"

using timing::SecondClock;
using timing::SlotTimer;
using timing::Window;

namespace {

// Local time at which UTC seconds start in these tests, and the moment the
// report of second n is seen when nothing delays it.
constexpr uint32_t kOrigin = 100000;

uint32_t reportAt(uint32_t second, uint32_t delay = 0) {
  return kOrigin + second * 1000 + timing::kSentenceLatencyMs + delay;
}

}  // namespace

// ---------------------------------------------------------------------------
void test_unsynced_without_a_report() {
  SecondClock c;
  TEST_ASSERT_FALSE(c.synced(5000));
}

void test_phase_follows_the_report() {
  SecondClock c;
  c.onReport(reportAt(0));
  TEST_ASSERT_TRUE(c.synced(reportAt(0)));
  TEST_ASSERT_EQUAL_UINT32(0,   c.msIntoSecond(kOrigin));
  TEST_ASSERT_EQUAL_UINT32(500, c.msIntoSecond(kOrigin + 500));
  TEST_ASSERT_EQUAL_UINT32(250, c.msIntoSecond(kOrigin + 3250));
  TEST_ASSERT_EQUAL_UINT32(kOrigin + 3000, c.secondStart(kOrigin + 3250));
}

void test_a_late_report_does_not_move_the_phase() {
  SecondClock c;
  c.onReport(reportAt(0));
  c.onReport(reportAt(1));
  // The loop was busy: this one is seen 300 ms after it arrived.
  c.onReport(reportAt(2, 300));
  TEST_ASSERT_EQUAL_UINT32(400, c.msIntoSecond(kOrigin + 2400));
}

void test_an_earlier_report_is_taken_at_once() {
  SecondClock c;
  // The first reports were all seen late, so the estimate starts out wrong.
  c.onReport(reportAt(0, 200));
  c.onReport(reportAt(1, 200));
  TEST_ASSERT_EQUAL_UINT32(200, c.msIntoSecond(kOrigin + 1400));
  // One undelayed report is enough to correct it.
  c.onReport(reportAt(2));
  TEST_ASSERT_EQUAL_UINT32(400, c.msIntoSecond(kOrigin + 2400));
}

void test_a_lasting_shift_later_is_followed() {
  SecondClock c;
  for (uint32_t s = 0; s < 5; ++s) c.onReport(reportAt(s));
  // The receiver moves its output by 150 ms and keeps it there, as happens
  // when it aligns to UTC after the first fix.
  for (uint32_t s = 5; s < 5 + timing::kReportHistory; ++s) c.onReport(reportAt(s, 150));
  const uint32_t now = kOrigin + (5 + timing::kReportHistory) * 1000 + 500;
  TEST_ASSERT_EQUAL_UINT32(350, c.msIntoSecond(now));
}

void test_sync_expires() {
  SecondClock c;
  c.onReport(reportAt(0));
  TEST_ASSERT_TRUE(c.synced(reportAt(0) + timing::kSyncTimeoutMs - 1));
  TEST_ASSERT_FALSE(c.synced(reportAt(0) + timing::kSyncTimeoutMs));
}

void test_history_is_dropped_after_a_gap() {
  SecondClock c;
  c.onReport(reportAt(0));
  // Ten seconds of silence, then reports at a completely different phase.
  c.onReport(reportAt(10, 400));
  TEST_ASSERT_EQUAL_UINT32(100, c.msIntoSecond(kOrigin + 10500));
}

void test_survives_the_millisecond_counter_wrapping() {
  SecondClock c;
  const uint32_t nearEnd = 0xFFFFFFFFu - 1500;
  c.onReport(nearEnd + timing::kSentenceLatencyMs);
  c.onReport(nearEnd + 1000 + timing::kSentenceLatencyMs);
  c.onReport(nearEnd + 2000 + timing::kSentenceLatencyMs);     // wrapped
  TEST_ASSERT_EQUAL_UINT32(300, c.msIntoSecond(nearEnd + 2300));
}

// ---------------------------------------------------------------------------
//  Pulse per second
// ---------------------------------------------------------------------------
//  In these tests the reports arrive 50 ms later than the clock assumes, so
//  the estimate from the reports is 50 ms late and a pulse that is used shows
//  up as a phase 50 ms further on.
namespace {
constexpr uint32_t kRealLag = timing::kSentenceLatencyMs + 50;

// Seconds 0..n-1 with a pulse at the start of each and a report after it.
void runWithPulse(SecondClock& c, uint32_t seconds, uint32_t pulseOffset = 0) {
  for (uint32_t s = 0; s < seconds; ++s) {
    c.onPulse(kOrigin + s * 1000 + pulseOffset);
    c.onReport(kOrigin + s * 1000 + kRealLag);
  }
}
}  // namespace

void test_without_a_pulse_the_reports_are_used() {
  SecondClock c;
  for (uint32_t s = 0; s < 4; ++s) c.onReport(kOrigin + s * 1000 + kRealLag);
  const uint32_t now = kOrigin + 3500;
  TEST_ASSERT_TRUE(timing::PulseState::None == c.pulseState(now));
  TEST_ASSERT_FALSE(c.precise(now));
  TEST_ASSERT_EQUAL_UINT32(450, c.msIntoSecond(now));      // 50 ms late
  TEST_ASSERT_EQUAL_INT32(-1, c.reportLagMs());
}

void test_a_steady_pulse_sets_the_phase() {
  SecondClock c;
  runWithPulse(c, 2);
  // Two edges are one interval: not believed yet.
  TEST_ASSERT_TRUE(timing::PulseState::Rejected == c.pulseState(kOrigin + 1500));
  TEST_ASSERT_EQUAL_UINT32(450, c.msIntoSecond(kOrigin + 1500));

  c.onPulse(kOrigin + 2000);
  c.onReport(kOrigin + 2000 + kRealLag);
  const uint32_t now = kOrigin + 2500;
  TEST_ASSERT_TRUE(c.precise(now));
  TEST_ASSERT_EQUAL_UINT32(500, c.msIntoSecond(now));
  TEST_ASSERT_EQUAL_UINT32(kOrigin + 2000, c.secondStart(now));
  // And what the reports really take is now known.
  TEST_ASSERT_EQUAL_INT32(int32_t(kRealLag), c.reportLagMs());
}

void test_a_pulse_needs_reports_as_well() {
  SecondClock c;
  for (uint32_t s = 0; s < 4; ++s) c.onPulse(kOrigin + s * 1000);
  TEST_ASSERT_FALSE(c.synced(kOrigin + 3500));
  TEST_ASSERT_FALSE(c.precise(kOrigin + 3500));
}

void test_an_irregular_pulse_is_not_believed() {
  SecondClock c;
  runWithPulse(c, 4);
  TEST_ASSERT_TRUE(c.precise(kOrigin + 3500));

  // A stray edge in between, as noise on the line would give.
  c.onPulse(kOrigin + 3700);
  TEST_ASSERT_FALSE(c.precise(kOrigin + 3800));
  TEST_ASSERT_EQUAL_UINT32(750, c.msIntoSecond(kOrigin + 3800));   // reports again

  // Believed again after two clean intervals.
  for (uint32_t s = 4; s < 7; ++s) {
    c.onPulse(kOrigin + s * 1000);
    c.onReport(kOrigin + s * 1000 + kRealLag);
  }
  TEST_ASSERT_TRUE(c.precise(kOrigin + 6500));
}

void test_a_pulse_at_odds_with_the_reports_is_not_believed() {
  SecondClock c;
  // Steady, but 400 ms away from where the reports put the second: a line
  // that carries something else, or a receiver not yet aligned to UTC.
  runWithPulse(c, 5, 400);
  const uint32_t now = kOrigin + 4700;
  TEST_ASSERT_TRUE(timing::PulseState::Rejected == c.pulseState(now));
  TEST_ASSERT_EQUAL_UINT32(650, c.msIntoSecond(now));
}

void test_a_pulse_a_little_before_the_estimate_is_believed() {
  SecondClock c;
  // The reports are quicker than assumed, so the estimate is early and the
  // pulse comes after it.
  for (uint32_t s = 0; s < 4; ++s) {
    c.onPulse(kOrigin + s * 1000);
    c.onReport(kOrigin + s * 1000 + timing::kSentenceLatencyMs - 30);
  }
  const uint32_t now = kOrigin + 3500;
  TEST_ASSERT_TRUE(c.precise(now));
  TEST_ASSERT_EQUAL_UINT32(500, c.msIntoSecond(now));
}

void test_a_pulse_that_stops_gives_way_to_the_reports() {
  SecondClock c;
  runWithPulse(c, 4);
  // The reports carry on, the pulse does not.
  for (uint32_t s = 4; s < 8; ++s) c.onReport(kOrigin + s * 1000 + kRealLag);
  const uint32_t now = kOrigin + 7500;
  TEST_ASSERT_TRUE(timing::PulseState::None == c.pulseState(now));
  TEST_ASSERT_EQUAL_UINT32(450, c.msIntoSecond(now));
  TEST_ASSERT_EQUAL_INT32(-1, c.reportLagMs());
}

void test_the_pulse_survives_the_millisecond_counter_wrapping() {
  SecondClock c;
  const uint32_t nearEnd = 0xFFFFFFFFu - 2500;
  for (uint32_t s = 0; s < 5; ++s) {
    c.onPulse(nearEnd + s * 1000);
    c.onReport(nearEnd + s * 1000 + kRealLag);
  }
  // The last edges and reports lie past the wrap, the earlier ones before it.
  const uint32_t now = nearEnd + 4300;
  TEST_ASSERT_TRUE(c.precise(now));
  TEST_ASSERT_EQUAL_UINT32(300, c.msIntoSecond(now));
}

// ---------------------------------------------------------------------------
void test_slot_fires_once_per_second_inside_the_window() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};

  for (uint32_t s = 0; s < 20; ++s) {
    c.onReport(reportAt(s));
    unsigned fired = 0;
    uint32_t at = 0;
    for (uint32_t ms = 100; ms < 1000; ++ms) {
      if (t.due(c, w, kOrigin + s * 1000 + ms, s * 7919u)) { ++fired; at = ms; }
    }
    TEST_ASSERT_EQUAL_UINT32(1, fired);
    TEST_ASSERT_TRUE(at >= w.begin && at < w.end);
  }
}

void test_slot_moment_varies_between_seconds() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};
  uint32_t first = 0;
  bool differs = false;

  for (uint32_t s = 0; s < 10; ++s) {
    c.onReport(reportAt(s));
    for (uint32_t ms = 100; ms < 1000; ++ms) {
      if (t.due(c, w, kOrigin + s * 1000 + ms, s * 7919u + 13)) {
        if (s == 0) first = ms; else if (ms != first) differs = true;
      }
    }
  }
  TEST_ASSERT_TRUE(differs);
}

void test_slot_is_skipped_when_the_radio_was_busy_too_long() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};
  c.onReport(reportAt(0));

  // First asked after the deadline: nothing goes out in this second at all.
  bool fired = false;
  for (uint32_t ms = 650; ms < 1000; ++ms) fired |= t.due(c, w, kOrigin + ms, 5);
  TEST_ASSERT_FALSE(fired);

  // The next second is unaffected.
  c.onReport(reportAt(1));
  fired = false;
  for (uint32_t ms = 100; ms < 1000; ++ms) fired |= t.due(c, w, kOrigin + 1000 + ms, 5);
  TEST_ASSERT_TRUE(fired);
}

void test_slot_goes_out_late_but_before_the_deadline() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};
  c.onReport(reportAt(0));
  // Busy until 580 ms: still inside the slot, so it is sent rather than lost.
  TEST_ASSERT_TRUE(t.due(c, w, kOrigin + 580, 0));
  TEST_ASSERT_FALSE(t.due(c, w, kOrigin + 590, 0));
}

void test_a_deferred_slot_fires_again_later() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};
  c.onReport(reportAt(0));
  TEST_ASSERT_TRUE(t.due(c, w, kOrigin + 470, 0));
  // The channel was busy: try again 20 ms later, and only then.
  TEST_ASSERT_TRUE(t.defer(c, w, kOrigin + 470, 20));
  TEST_ASSERT_FALSE(t.due(c, w, kOrigin + 480, 0));
  TEST_ASSERT_TRUE(t.due(c, w, kOrigin + 490, 0));
  TEST_ASSERT_FALSE(t.due(c, w, kOrigin + 495, 0));
}

void test_a_deferral_past_the_deadline_skips_the_second() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};
  c.onReport(reportAt(0));
  TEST_ASSERT_TRUE(t.due(c, w, kOrigin + 590, 0));
  TEST_ASSERT_FALSE(t.defer(c, w, kOrigin + 590, 20));
  bool fired = false;
  for (uint32_t ms = 590; ms < 1000; ++ms) fired |= t.due(c, w, kOrigin + ms, 0);
  TEST_ASSERT_FALSE(fired);
  // The next second is unaffected.
  c.onReport(reportAt(1));
  fired = false;
  for (uint32_t ms = 100; ms < 1000; ++ms) fired |= t.due(c, w, kOrigin + 1000 + ms, 5);
  TEST_ASSERT_TRUE(fired);
}

void test_slot_never_fires_without_sync() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};
  bool fired = false;
  for (uint32_t ms = 0; ms < 3000; ++ms) fired |= t.due(c, w, ms, ms);
  TEST_ASSERT_FALSE(fired);
}

void test_slot_does_not_fire_twice_when_the_phase_is_corrected() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};

  c.onReport(reportAt(0, 200));              // estimate 200 ms late
  unsigned fired = 0;
  // By the late estimate this is the window.
  for (uint32_t ms = 600; ms < 800; ++ms) fired += t.due(c, w, kOrigin + ms, 0);
  TEST_ASSERT_EQUAL_UINT32(1, fired);

  // Now the estimate snaps 200 ms earlier. The rest of this second must not
  // produce a second frame.
  c.onReport(kOrigin + 800 + 0);             // seen as early as it can be
  for (uint32_t ms = 800; ms < 1000; ++ms) fired += t.due(c, w, kOrigin + ms, 0);
  TEST_ASSERT_EQUAL_UINT32(1, fired);
}

void test_the_windows_stay_inside_their_slots() {
  // A frame due at `t` by this device's clock is on the air somewhere between
  // `first` and `last` of the true second: the clock may be off either way,
  // and the emission follows the moment it was due.
  using namespace timing;
  const auto first = [](const Window& w) {
    return int(w.begin) - kClockToleranceMs + kEmissionLeadMinMs;
  };
  const auto last = [](const Window& w) {
    return int(w.deadline) + kClockToleranceMs + kEmissionEndMaxMs;
  };

  // Slot 0, 400 to 800 ms.
  TEST_ASSERT_TRUE(first(kFlarmWindow) >= 400);
  TEST_ASSERT_TRUE(last(kFlarmWindow) <= 800);
  TEST_ASSERT_TRUE(first(kFlarmAheadWindow) >= 400);
  TEST_ASSERT_TRUE(last(kFlarmAheadWindow) <= 800);
  TEST_ASSERT_TRUE(first(kAdslEarlyWindow) >= 400);
  TEST_ASSERT_TRUE(last(kAdslEarlyWindow) <= 800);

  // Slot 1, 800 to 1200 ms.
  TEST_ASSERT_TRUE(first(kAdslLateWindow) >= 800);
  TEST_ASSERT_TRUE(last(kAdslLateWindow) <= 1200);
  // FLARM's slot 1 frame goes by the next second's clock.
  TEST_ASSERT_TRUE(1000 + first(kFlarmUpperWindow) >= 800);
  TEST_ASSERT_TRUE(1000 + last(kFlarmUpperWindow) <= 1200);
  // wide enough that two beacons side by side do not send at the same moment
  TEST_ASSERT_TRUE(kFlarmUpperWindow.end - kFlarmUpperWindow.begin >= 100);
  TEST_ASSERT_TRUE(kAdslEarlyWindow.end - kAdslEarlyWindow.begin >= 75);
  TEST_ASSERT_TRUE(kAdslLateWindow.end - kAdslLateWindow.begin >= 75);

  // Every ADS-L frame also has to lie inside the Direct slot, 450 to 1000 ms.
  // The low data rate channel has no other slot than that.
  TEST_ASSERT_TRUE(first(kAdslEarlyWindow) >= 450);
  TEST_ASSERT_TRUE(last(kAdslLateWindow) <= 1000);
  TEST_ASSERT_TRUE(first(kAdslLdrWindow) >= 450);
  TEST_ASSERT_TRUE(last(kAdslLdrWindow) <= 1000);
}

void test_adsl_on_the_air_mirrors_at_the_change_of_slots() {
  // What a frame takes from being due to being on the air when all goes
  // normally: setting up, listening, and the transmit call.
  using namespace timing;
  constexpr int kLead = 22, kAdslAir = 5, kLdrAir = 9;
  const auto begin = [](const Window& w) { return int(w.begin) + kLead; };
  const auto end   = [](const Window& w, int air) { return int(w.end) + kLead + air; };
  TEST_ASSERT_EQUAL_INT(1600, begin(kAdslEarlyWindow) + end(kAdslLateWindow, kAdslAir));
  TEST_ASSERT_EQUAL_INT(1600, end(kAdslEarlyWindow, kAdslAir) + begin(kAdslLateWindow));
  TEST_ASSERT_EQUAL_INT(1600, begin(kAdslLdrWindow) + end(kAdslLdrWindow, kLdrAir));
}

void test_a_frame_due_while_the_radio_is_taken_waits_for_it() {
  // How the low data rate frame gives way to an early ADS-L frame, and a late
  // one to it: nobody asks the timer until the radio is free again.
  const Window& w = timing::kAdslLdrWindow;
  SecondClock c;
  SlotTimer t;
  c.onReport(reportAt(0));
  TEST_ASSERT_FALSE(t.due(c, w, kOrigin + w.begin - 1, 0));
  TEST_ASSERT_TRUE(t.due(c, w, kOrigin + w.deadline - 1, 0));
  c.onReport(reportAt(1));
  TEST_ASSERT_FALSE(t.due(c, w, kOrigin + 1000 + w.begin - 1, 0));
  TEST_ASSERT_FALSE(t.due(c, w, kOrigin + 1000 + w.deadline, 0));
}

namespace {

// The order of the frames in the four kinds of second there are, by the
// schedule itself.
struct SecondOfFrames { const char* what; bool upper, early; };
constexpr SecondOfFrames kSeconds[] = {
  {"868.4 early", true, true}, {"868.2 late", false, false},
  {"868.4 late", true, false}, {"868.2 early", false, true},
};

// Runs a schedule until its frame is the wanted one.
void bringTo(timing::AdslSchedule& a, SecondClock& c, bool upper, bool early) {
  for (uint32_t s = 0; s < 1000; ++s) {
    c.onReport(reportAt(s));
    a.follow(c, kOrigin + s * 1000 + 100);
    if (a.upper() == upper && a.early() == early) return;
    a.done(s * 7919u);
  }
  TEST_FAIL_MESSAGE("this kind of second never comes");
}

}  // namespace

void test_the_frames_of_a_second_leave_each_other_room() {
  using namespace timing;
  // One radio: a frame that was due at the end of its window has let go of it
  // before the next window opens, and one that had to wait for the channel
  // until its deadline still leaves the next one time before its own.
  const auto roomFor = [](const Window& before, const Window& after, int afterOffset, const char* what) {
    TEST_ASSERT_TRUE_MESSAGE(before.end + kRadioBusyMaxMs <= after.begin + afterOffset, what);
    TEST_ASSERT_TRUE_MESSAGE(before.deadline + kRadioBusyMaxMs <= after.deadline + afterOffset, what);
  };
  // With listening before talk a frequency rests for 100 ms after each frame
  // (airtime.h). The next frame on the same one may then have to wait, but
  // has to fit before its own deadline even when the one before went out at
  // its latest.
  static constexpr int kRest = 100;
  const auto rested = [](const Window& before, const Window& after, int afterOffset, const char* what) {
    TEST_ASSERT_TRUE_MESSAGE(int(before.deadline) + kEmissionEndMaxMs + kRest <=
                             int(after.deadline) + afterOffset, what);
  };

  // Two windows that overlap: the later frame waits for the radio, and still
  // gets it in time when the one before went out at its latest.
  const auto waitsFor = [](const Window& before, const Window& after, const char* what) {
    TEST_ASSERT_TRUE_MESSAGE(before.deadline + kRadioBusyMaxMs <= after.deadline, what);
  };
  // From due to back in receive for the longest FANET frame, the name.
  static constexpr int kFanetBusyMaxMs = 60;

  for (const auto& second : kSeconds) {
    SecondClock c;
    AdslSchedule a;
    bringTo(a, c, second.upper, second.early);
    const Window& flarm = a.flarmWindow();
    const Window& adsl  = a.window();
    const char* what = second.what;

    if (second.early) {
      roomFor(flarm, adsl, 0, what);
      waitsFor(adsl, kAdslLdrWindow, what);
      roomFor(kAdslLdrWindow, kFlarmUpperWindow, 1000, what);
    } else {
      roomFor(flarm, kAdslLdrWindow, 0, what);
      waitsFor(kAdslLdrWindow, adsl, what);
      roomFor(adsl, kFlarmUpperWindow, 1000, what);
    }

    // 868.2: FANET, FLARM in slot 0, the lower ADS-L frame, and FANET of the
    // next second; 868.4: the upper ADS-L frame and FLARM in slot 1, of the
    // second before and of this one.
    if (second.upper) {
      rested(kFlarmUpperWindow, adsl, 0, what);
      rested(adsl, kFlarmUpperWindow, 1000, what);
    } else {
      rested(flarm, adsl, 0, what);
      rested(adsl, kFanetWindow, 1000, what);
    }

    // LoRa stays clear of FLARM: due inside its window it is over, and the
    // frequency has rested, before FLARM's opens; one that had to wait has let
    // go of the radio by then and still leaves FLARM time to wait for the rest.
    TEST_ASSERT_TRUE_MESSAGE(kFanetWindow.end + kFanetBusyMaxMs + kRest <= flarm.begin, what);
    TEST_ASSERT_TRUE_MESSAGE(kFanetWindow.deadline + kFanetBusyMaxMs <= flarm.begin, what);
    TEST_ASSERT_TRUE_MESSAGE(kFanetWindow.deadline + kFanetBusyMaxMs + kRest <= flarm.deadline, what);
  }
  // Where FLARM makes way for ADS-L on its own frequency, the rest is over
  // within 5 ms of the ADS-L window opening, for a frame due inside its window.
  TEST_ASSERT_TRUE(kFlarmAheadWindow.end + kEmissionEndMaxMs + kRest <= kAdslEarlyWindow.begin + 5);

  // FANET cannot get in ahead of FLARM's frame of the slot before, and has
  // time left when it has to wait for it.
  TEST_ASSERT_TRUE(kFlarmUpperWindow.deadline <= kFanetWindow.begin);
  waitsFor(kFlarmUpperWindow, kFanetWindow, "FLARM slot 1, FANET");
}

// ---------------------------------------------------------------------------
//  Which ADS-L frame goes where
// ---------------------------------------------------------------------------
void test_adsl_changes_frequency_with_every_frame_and_swaps_one_in_four() {
  SecondClock c;
  timing::AdslSchedule a;
  uint32_t random = 1;
  bool     lastUpper = true;
  unsigned swapsInBlock = 0, swaps[2] = {}, position[4] = {};
  uint32_t lastSwap[2] = {0, 0};
  bool     lastSwapUpper = false;

  constexpr uint32_t kFrames = 4000;
  for (uint32_t s = 0; s < kFrames; ++s) {
    c.onReport(reportAt(s));
    a.follow(c, kOrigin + s * 1000 + 100);
    TEST_ASSERT_TRUE(a.upper() != lastUpper);
    lastUpper = a.upper();

    if (a.swapped()) {
      ++swapsInBlock;
      ++swaps[a.upper()];
      ++position[s % 4];
      // Block by block the other frequency, and neither is gone for long.
      if (s >= 4) TEST_ASSERT_TRUE(a.upper() != lastSwapUpper);
      if (lastSwap[a.upper()]) TEST_ASSERT_TRUE(s - lastSwap[a.upper()] <= 10);
      lastSwapUpper = a.upper();
      lastSwap[a.upper()] = s;
    }
    if (s % 4 == 3) {
      TEST_ASSERT_EQUAL_UINT32(1, swapsInBlock);
      swapsInBlock = 0;
    }
    random = random * 1103515245u + 12345u;
    a.done(random >> 16);
  }
  TEST_ASSERT_EQUAL_UINT32(kFrames / 8, swaps[0]);
  TEST_ASSERT_EQUAL_UINT32(kFrames / 8, swaps[1]);
  // Anywhere in the block, about equally often.
  for (unsigned p : position) TEST_ASSERT_UINT32_WITHIN(60, kFrames / 16, p);
}

void test_adsl_keeps_its_slot_until_the_second_is_over() {
  SecondClock c;
  timing::AdslSchedule a;
  bringTo(a, c, true, true);
  // The next second again as this one: nothing went out in between.
  const uint32_t second = kOrigin + 2000000;
  c.onReport(second + timing::kSentenceLatencyMs);
  a.follow(c, second + 100);
  TEST_ASSERT_TRUE(a.upper() && a.early());

  // The frame is out. Whoever asks after it still gets this second's choice.
  a.done(0);
  a.follow(c, second + 850);
  TEST_ASSERT_TRUE(a.upper() && a.early());
  // The next second has the other frequency.
  a.follow(c, second + 1001);
  TEST_ASSERT_FALSE(a.upper());
}

void test_adsl_without_a_frame_the_choice_stands() {
  // On the ground a frame goes out every ten seconds only.
  SecondClock c;
  timing::AdslSchedule a;
  bringTo(a, c, false, true);
  for (uint32_t s = 1000; s < 1010; ++s) {
    c.onReport(reportAt(s));
    a.follow(c, kOrigin + s * 1000 + 100);
    TEST_ASSERT_TRUE(!a.upper() && a.early());
  }
}

void test_adsl_goes_out_once_a_second_in_the_window_of_its_slot() {
  SecondClock c;
  timing::AdslSchedule a;
  SlotTimer t;
  for (uint32_t s = 0; s < 200; ++s) {
    c.onReport(reportAt(s));
    unsigned fired = 0;
    for (uint32_t ms = 60; ms < 1060; ++ms) {
      const uint32_t now = kOrigin + s * 1000 + ms;
      a.follow(c, now);
      if (!t.due(c, a.window(), now, s * 7919u)) continue;
      ++fired;
      const Window& w = a.early() ? timing::kAdslEarlyWindow : timing::kAdslLateWindow;
      TEST_ASSERT_TRUE(ms >= w.begin && ms < w.end);
      a.done(s * 31u);
    }
    TEST_ASSERT_EQUAL_UINT32(1, fired);
  }
}

// ---------------------------------------------------------------------------
// What the receiver does in one plan, from 400 ms to 400 ms of the next second.
struct Listened { bool slot0Upper, slot1Upper; };

// Runs seconds from 0 on and checks on the way that the frequency changes at
// 400 and 800 ms only, while a new random number is offered at every call.
template <class Each>
void listen(uint32_t seconds, uint32_t random, Each each) {
  SecondClock c;
  timing::ReceivePlan p;
  bool last = false;
  for (uint32_t s = 0; s < seconds; ++s) {
    c.onReport(reportAt(s));
    Listened heard{};
    for (uint32_t ms = 400; ms < 1400; ++ms) {
      random = random * 1103515245u + 12345u;
      if (ms == 1050) c.onReport(reportAt(s + 1));
      const bool up = p.upper(c, kOrigin + s * 1000 + ms, random >> 16);
      if ((s > 0 || ms > 400) && up != last) TEST_ASSERT_TRUE(ms == 400 || ms == 800);
      last = up;
      if (ms == 400) heard.slot0Upper = up;
      if (ms == 800) heard.slot1Upper = up;
    }
    each(s, heard);
  }
}

extern "C" void test_three_slots_in_four_are_received_on_the_channel_of_flarm() {
  // FLARM is on 868.2 in slot 0 and on 868.4 in slot 1; each slot has its own
  // blocks of four with one on the other channel.
  unsigned swapped[2] = {}, inBlock[2] = {}, place[2][timing::kRxSwapBlock] = {};
  constexpr uint32_t kSeconds = 4000;
  listen(kSeconds, 1, [&](uint32_t s, const Listened& h) {
    const bool swap[2] = {h.slot0Upper, !h.slot1Upper};
    for (int i = 0; i < 2; ++i) {
      if (s % timing::kRxSwapBlock == 0) inBlock[i] = 0;
      if (swap[i]) {
        ++swapped[i];
        ++inBlock[i];
        ++place[i][s % timing::kRxSwapBlock];
      }
      if (s % timing::kRxSwapBlock == timing::kRxSwapBlock - 1) TEST_ASSERT_EQUAL_UINT(1, inBlock[i]);
    }
  });
  for (int i = 0; i < 2; ++i) {
    TEST_ASSERT_EQUAL_UINT(kSeconds / 4, swapped[i]);
    // and at any place of the block, so that no rhythm comes of it
    for (unsigned n : place[i]) TEST_ASSERT_UINT_WITHIN(kSeconds / 50, kSeconds / 16, n);
  }
}

void test_the_two_slots_are_drawn_separately() {
  // Seconds with both, one or none of the slots swapped.
  unsigned both = 0, none = 0;
  constexpr uint32_t kSeconds = 4000;
  listen(kSeconds, 7, [&](uint32_t, const Listened& h) {
    if (h.slot0Upper && !h.slot1Upper) ++both;
    if (!h.slot0Upper && h.slot1Upper) ++none;
  });
  TEST_ASSERT_UINT_WITHIN(kSeconds / 50, kSeconds / 16, both);
  TEST_ASSERT_UINT_WITHIN(kSeconds / 25, kSeconds * 9 / 16, none);
}

void test_latency_is_set_per_board() {
  timing::SecondClock c;
  c.setLatencyMs(75);
  for (uint32_t s = 0; s < 5; ++s) c.onReport(kOrigin + s * 1000 + 75);
  const uint32_t now = kOrigin + 4 * 1000 + 300;
  TEST_ASSERT_TRUE(c.synced(now));
  TEST_ASSERT_UINT32_WITHIN(1, 300, c.msIntoSecond(now));
}

void setUp() {}
extern "C" void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_unsynced_without_a_report);
  RUN_TEST(test_phase_follows_the_report);
  RUN_TEST(test_a_late_report_does_not_move_the_phase);
  RUN_TEST(test_an_earlier_report_is_taken_at_once);
  RUN_TEST(test_a_lasting_shift_later_is_followed);
  RUN_TEST(test_sync_expires);
  RUN_TEST(test_history_is_dropped_after_a_gap);
  RUN_TEST(test_survives_the_millisecond_counter_wrapping);
  RUN_TEST(test_without_a_pulse_the_reports_are_used);
  RUN_TEST(test_a_steady_pulse_sets_the_phase);
  RUN_TEST(test_a_pulse_needs_reports_as_well);
  RUN_TEST(test_an_irregular_pulse_is_not_believed);
  RUN_TEST(test_a_pulse_at_odds_with_the_reports_is_not_believed);
  RUN_TEST(test_a_pulse_a_little_before_the_estimate_is_believed);
  RUN_TEST(test_a_pulse_that_stops_gives_way_to_the_reports);
  RUN_TEST(test_the_pulse_survives_the_millisecond_counter_wrapping);
  RUN_TEST(test_slot_fires_once_per_second_inside_the_window);
  RUN_TEST(test_slot_moment_varies_between_seconds);
  RUN_TEST(test_slot_is_skipped_when_the_radio_was_busy_too_long);
  RUN_TEST(test_slot_goes_out_late_but_before_the_deadline);
  RUN_TEST(test_a_deferred_slot_fires_again_later);
  RUN_TEST(test_a_deferral_past_the_deadline_skips_the_second);
  RUN_TEST(test_slot_never_fires_without_sync);
  RUN_TEST(test_slot_does_not_fire_twice_when_the_phase_is_corrected);
  RUN_TEST(test_the_windows_stay_inside_their_slots);
  RUN_TEST(test_adsl_on_the_air_mirrors_at_the_change_of_slots);
  RUN_TEST(test_a_frame_due_while_the_radio_is_taken_waits_for_it);
  RUN_TEST(test_the_frames_of_a_second_leave_each_other_room);
  RUN_TEST(test_adsl_changes_frequency_with_every_frame_and_swaps_one_in_four);
  RUN_TEST(test_adsl_keeps_its_slot_until_the_second_is_over);
  RUN_TEST(test_adsl_without_a_frame_the_choice_stands);
  RUN_TEST(test_adsl_goes_out_once_a_second_in_the_window_of_its_slot);
  RUN_TEST(test_three_slots_in_four_are_received_on_the_channel_of_flarm);
  RUN_TEST(test_the_two_slots_are_drawn_separately);
  RUN_TEST(test_latency_is_set_per_board);
  return UNITY_END();
}
