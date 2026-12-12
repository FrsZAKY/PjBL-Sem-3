
#include "utils.h"
#include <math.h>

// ============================================================================
// MATHEMATICAL UTILITIES
// ============================================================================

// Membatasi nilai float
float fclamp(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// Membatasi nilai integer
int iclamp(int v, int lo, int hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// Menghitung koefisien low-pass filter
float lpfA(float hz, float dt) {
  return 1.0f - expf(-6.2831853f * hz * dt);
}

// Normalisasi sudut ke rentang [-180, 180)
float wrapAngle(float a) {
  while (a >= 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

// Menghitung CRC32 untuk validasi data NVS
uint32_t crc32Bytes(const void *data, size_t n) {
  const uint8_t *p = static_cast<const uint8_t *>(data);
  uint32_t crc = 0xFFFFFFFFu;

  for (size_t i = 0; i < n; ++i) {
    crc ^= p[i];

    for (int b = 0; b < 8; ++b) {
      crc = (crc >> 1) ^
            (0xEDB88320u & (0u - (crc & 1u)));
    }
  }

  return ~crc;
}
