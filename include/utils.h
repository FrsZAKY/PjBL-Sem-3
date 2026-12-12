
#pragma once

#include <Arduino.h>
#include <stddef.h>

// ============================================================================
// MATHEMATICAL UTILITIES
// ============================================================================

// Membatasi nilai float
float fclamp(float v, float lo, float hi);

// Membatasi nilai integer
int iclamp(int v, int lo, int hi);

// Menghitung koefisien low-pass filter
float lpfA(float hz, float dt);

// Normalisasi sudut ke rentang [-180, 180)
float wrapAngle(float a);

// Menghitung CRC32 untuk validasi data NVS
uint32_t crc32Bytes(const void *data, size_t n);
