
#pragma once

#include <Arduino.h>
#include <driver/pulse_cnt.h>

#include "types.h"

// ============================================================================
// IP570 V9 HARDWARE OPTIMIZED
// MOTOR, ADC DMA, ENCODER
// ============================================================================

// ============================================================================
// 01. HARDWARE ENCODER - PCNT
// ============================================================================

extern pcnt_unit_handle_t encoder;

// Inisialisasi hardware quadrature encoder.
void setupEncoder();

// ============================================================================
// 02. MOTOR OUTPUT DIAGNOSTICS
// ============================================================================

struct MotorOutput {

  // Perintah awal dari controller.
  float command = 0.0f;

  // PWM yang diterapkan dalam satuan kontrol.
  // Range: -1023 sampai +1023.
  float applied = 0.0f;

  // PWM hardware LEDC bertanda.
  // Range: -2047 sampai +2047.
  int hardware = 0;

  // Duty cycle aktual.
  float dutyPct = 0.0f;

  // Status output motor.
  bool enabled = false;

  // Status pengereman aktif.
  bool braking = false;

  // Status keberhasilan output PWM.
  bool valid = false;
};

// ============================================================================
// 03. MOTOR CONTROL - LEDC 11 BIT
// ============================================================================

// Motor bebas / EN LOW.
void motorCoast();

// Mengirim PWM ke motor.
//
// Input menggunakan satuan kontrol legacy.
// Nilai dikonversi menjadi PWM hardware 11-bit.
//
// Positif = kanan.
// Negatif = kiri.
// Nol     = active brake.
//
// Return false apabila output gagal.
bool motorDrive(float pwm);

// Mengambil informasi output motor terakhir.
// Dipanggil dari task kontrol Core 1.
MotorOutput getMotorOutput();

// ============================================================================
// 04. ADC CONTINUOUS DMA
// ============================================================================

// Inisialisasi ADC Continuous DMA.
//
// GPIO34 menggunakan ADC1.
// Resolusi 12-bit.
// Sampling mengikuti ADC_SAMPLE_HZ pada config.h.
bool setupADC();

// Mengaktifkan akuisisi ADC DMA.
bool startADC();

// Menghentikan akuisisi ADC DMA.
bool stopADC();

// Memeriksa status driver ADC.
bool adcRunning();

// Mengambil sampel ADC terbaru tanpa menunggu
// konversi analogRead secara berurutan.
//
// Menghasilkan trimmed mean dan informasi:
// - validitas data
// - umur data
// - data baru
// - overflow
// - jumlah sampel
// - kesalahan pembacaan
AdcReading readADCContinuous();

// ============================================================================
// 05. LEGACY ADC INTERFACE
// ============================================================================

// Dipertahankan untuk kompatibilitas fungsi lama.
// Implementasi menggunakan hasil ADC DMA.
// Return -1 apabila data tidak valid.
int readADC();

// ============================================================================
// 06. ADC BUFFER MANAGEMENT
// ============================================================================

// Mengosongkan data ADC lama dan mereset filter.
// Dipanggil oleh pemilik driver saat motor OFF,
// misalnya setelah operasi NVS.
bool resetADCBuffer();
