#pragma once
#include <cstddef>
#include <cstdint>

// Heading packet, sent at 10 Hz on UART0 TX (GP0) and on USB.
//
//   byte  0     0xA5            sync
//   byte  1     0x5A            sync
//   byte  2     type            0x01 = heading
//   byte  3     len             payload length (13)
//   bytes 4..   payload         little-endian, see Heading
//   last 2      CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type, len and payload,
//               little-endian
//
// A receiver scans for A5 5A, reads type/len, and accepts the frame only if the CRC
// matches; anything else on the line (forwarded bytes) is skipped.
namespace link {

constexpr uint8_t kSync0       = 0xA5;
constexpr uint8_t kSync1       = 0x5A;
constexpr uint8_t kTypeHeading = 0x01;
constexpr uint8_t kHeadingLen  = 13;
constexpr size_t  kHeadingPacketSize = 4 + kHeadingLen + 2;   // 19 bytes

// flags
constexpr uint8_t kHasFix   = 0x01;   // at least one good reading so far
constexpr uint8_t kNew      = 0x02;   // a new reading arrived since the previous packet
constexpr uint8_t kLocked   = 0x04;   // beat lock active (and the sound was heard recently)
constexpr uint8_t kMicFault = 0x08;   // mic array / locator failed to start

struct Heading {
    uint16_t seq;            // increments every packet
    uint8_t  flags;
    uint16_t heading_cdeg;   // smoothed heading, 0..35999 = 0..359.99 deg, clockwise from mic 0
    uint16_t instant_cdeg;   // the last good reading on its own (unsmoothed)
    uint8_t  quality;        // 0..255 = 0..1
    uint8_t  snr_db;         // detector level over noise floor, dB
    uint16_t age_ms;         // since the last good reading; 0xFFFF = none yet / over 65 s
    uint16_t compute_us;     // processing time of the last sound (diagnostics)
};

inline uint16_t crc16_ccitt(const uint8_t* d, size_t n, uint16_t crc = 0xFFFF) {
    for (size_t i = 0; i < n; ++i) {
        crc ^= static_cast<uint16_t>(d[i]) << 8;
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
    }
    return crc;
}

inline void put16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
}

// Writes kHeadingPacketSize bytes to out.
inline size_t encode(const Heading& h, uint8_t* out) {
    out[0] = kSync0;
    out[1] = kSync1;
    out[2] = kTypeHeading;
    out[3] = kHeadingLen;
    uint8_t* p = out + 4;
    put16(p + 0, h.seq);
    p[2] = h.flags;
    put16(p + 3, h.heading_cdeg);
    put16(p + 5, h.instant_cdeg);
    p[7] = h.quality;
    p[8] = h.snr_db;
    put16(p + 9, h.age_ms);
    put16(p + 11, h.compute_us);
    put16(out + 4 + kHeadingLen, crc16_ccitt(out + 2, 2 + kHeadingLen));
    return kHeadingPacketSize;
}

}  // namespace link
