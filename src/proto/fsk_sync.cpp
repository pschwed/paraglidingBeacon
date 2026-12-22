#include "fsk_sync.h"

namespace proto::fsk {

namespace {

// Bits of the capture that differ from the end of `sync`.
unsigned tailErrors(const uint8_t* capture, const uint8_t (&sync)[kSyncBytes]) noexcept {
  unsigned errors = 0;
  for (std::size_t i = 0; i < kTailBits; ++i) {
    const std::size_t s = 8 * kSyncBytes - kTailBits + i;
    const unsigned got  = (capture[i >> 3] >> (7u - (i & 7u))) & 1u;
    const unsigned want = (sync[s >> 3] >> (7u - (s & 7u))) & 1u;
    errors += got ^ want;
  }
  return errors;
}

}  // namespace

std::size_t split(const uint8_t capture[kCaptureBytes], uint8_t frame[kFlarmAirBytes],
                  Kind& kind) noexcept {
  std::size_t len = 0;
  if (tailErrors(capture, kFlarmSyncWord) <= kMaxTailErrors) {
    kind = Kind::Flarm;
    len  = kFlarmAirBytes;
  } else if (tailErrors(capture, kAdslSyncWord) <= kMaxTailErrors) {
    kind = Kind::Adsl;
    len  = kAdslAirBytes;
  } else {
    kind = Kind::None;
  }

  constexpr std::size_t kByte  = kTailBits / 8;
  constexpr unsigned    kShift = kTailBits % 8;
  static_assert(kShift != 0, "the frame does not start on a byte");
  for (std::size_t i = 0; i < len; ++i) {
    frame[i] = uint8_t(capture[kByte + i] << kShift | capture[kByte + i + 1] >> (8u - kShift));
  }
  return len;
}

}  // namespace proto::fsk
