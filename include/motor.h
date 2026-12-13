
#pragma once

#include <Arduino.h>
#include <driver/pulse_cnt.h>

// ============================================================================
// HARDWARE ENCODER
// ============================================================================

extern pcnt_unit_handle_t encoder;

// ============================================================================
// MOTOR CONTROL
// ============================================================================

// Motor bebas, EN LOW
void motorCoast();

// Motor aktif dengan PWM 11-bit
// Input float menggunakan skala kontrol -1023 hingga +1023
// Return true jika PWM berhasil diterapkan
bool motorDrive(float pwm);

// ============================================================================
// ADC - ANGLE SENSOR
// ============================================================================

// 16 sampel dengan metode trimmed mean
int readADC();

// ============================================================================
// HARDWARE PCNT ENCODER
// ============================================================================

void setupEncoder();
