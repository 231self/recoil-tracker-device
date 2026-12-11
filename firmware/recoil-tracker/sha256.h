// SHA-256 (FIPS 180-4) for the tracker sync contract contentHash.
// Compact implementation of the standard algorithm; used only for hashing
// canonical JSON bytes (never for security-sensitive secret handling).
#ifndef RECOIL_TRACKER_SHA256_H
#define RECOIL_TRACKER_SHA256_H

#include <stddef.h>
#include <stdint.h>

namespace rt {

struct Sha256 {
  void init();
  void update(const uint8_t* data, size_t len);
  // Writes the 32-byte digest; leaves the context consumed.
  void final(uint8_t out[32]);

  uint32_t state[8];
  uint64_t bitLength;
  uint8_t buffer[64];
  uint32_t bufferLength;
};

// Convenience: SHA-256 of data as lowercase hex (65 bytes incl. NUL).
void sha256Hex(const uint8_t* data, size_t len, char outHex[65]);

// Finalizes ctx in place and writes lowercase hex (65 bytes incl. NUL);
// pass a copy when the context must keep accumulating.
void sha256HexFinal(Sha256& ctx, char outHex[65]);

}  // namespace rt

#endif  // RECOIL_TRACKER_SHA256_H
