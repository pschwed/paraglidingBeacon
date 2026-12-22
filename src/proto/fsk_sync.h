#pragma once
// ===========================================================================
//  Receiving FLARM and ADS-L with one sync word
// ---------------------------------------------------------------------------
//  Both use the same modulation, and a radio looks for one sync word at a
//  time. Written out in bits, theirs begin alike:
//
//    FLARM  55 99 A5 ..   01 0101011001100110 0101 ...
//    ADS-L  55 99 95 ..   01 0101011001100110 1010 ...
//                            `---- 56 66 ---'
//
//  The 16 bits from the third on are what the receiver is told to look for.
//  What follows them, the rest of the sync word and the frame, arrives as the
//  "payload". The rest of the sync word says which of the two it is, and the
//  frame then has to be moved by six bits to lie on whole bytes again.
//
//  Sixteen bits are few: noise matches them about once in 65536 bits, which
//  at 100 kbit/s is every 0.7 s where the chip does not ask for a preamble
//  first. Such a capture is dropped here; it costs the receiver some 5 ms.
// ===========================================================================

#include <cstddef>
#include <cstdint>

#include "ads_l.h"
#include "flarm.h"

namespace proto::fsk {

inline constexpr std::size_t kSyncBytes = 8;

inline constexpr uint8_t kFlarmSyncWord[kSyncBytes] = {0x55, 0x99, 0xA5, 0xA9,
                                                       0x55, 0x66, 0x65, 0x96};

// The fixed-key plaintext sync word (Manchester of 0xF5 0x72 0x4B 0x18 with
// the length byte forming the tail), same as every reference receiver.
inline constexpr uint8_t kAdslSyncWord[kSyncBytes] = {0x55, 0x99, 0x95, 0xA6,
                                                      0x9A, 0x65, 0xA9, 0x6A};

inline constexpr std::size_t kFlarmAirBytes = flarm::kFrameBytes;
inline constexpr std::size_t kAdslAirBytes  = 2 * ads_l::kFrameBytes;

// The common part: which bits of the sync words it is, and as bytes.
inline constexpr std::size_t kSharedFirstBit   = 2;
inline constexpr uint8_t     kSharedSyncWord[] = {0x56, 0x66};

// What is left of a sync word after it, and what the receiver has to take in
// for the longer of the two frames. Behind an ADS-L frame the last bytes are
// noise.
inline constexpr std::size_t kTailBits =
    8 * kSyncBytes - kSharedFirstBit - 8 * sizeof(kSharedSyncWord);
inline constexpr std::size_t kCaptureBytes = (kTailBits + 8 * kFlarmAirBytes + 7) / 8;

// Wrong bits accepted in the rest of the sync word. The two differ in 24 of
// its 46 bits, and the checksum of the frame has the last word.
inline constexpr unsigned kMaxTailErrors = 3;

enum class Kind : uint8_t { None, Flarm, Adsl };

// Tells what was captured and puts the frame, as it was on the air, into
// `frame`, which takes kFlarmAirBytes. Returns its length, 0 for neither.
std::size_t split(const uint8_t capture[kCaptureBytes], uint8_t frame[kFlarmAirBytes],
                  Kind& kind) noexcept;

}  // namespace proto::fsk
