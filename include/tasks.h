
#pragma once

#include <Arduino.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

#include <driver/gptimer.h>

#include "types.h"

// ============================================================================
// IP570 V9 HARDWARE OPTIMIZED
// DUAL CORE TASK + HARDWARE TIMER
// ============================================================================

// ============================================================================
// 01. COMMUNICATION QUEUES
// ============================================================================

// Data controller dari Core 1 ke Core 0.
extern QueueHandle_t telemetry;

// Perintah dari Serial dan interface.
extern QueueHandle_t commands;

// Data kalibrasi dan parameter saat boot.
extern QueueHandle_t bootQueue;

// ============================================================================
// 02. CALIBRATION AND NVS QUEUES
// ============================================================================

// Permintaan penyimpanan kalibrasi.
extern QueueHandle_t saveQueue;

// Hasil penyimpanan kalibrasi.
extern QueueHandle_t saveResultQueue;

// Update parameter controller.
extern QueueHandle_t paramQueue;

// ============================================================================
// 03. SERIAL TELEMETRY QUEUE
// ============================================================================

// Data monitoring real-time 200 Hz.
extern QueueHandle_t telemQueue;

// ============================================================================
// 04. PID TUNING QUEUES
// ============================================================================

// Permintaan penyimpanan PID ke NVS.
extern QueueHandle_t pidSaveQueue;

// Hasil penyimpanan PID dari Core 0.
extern QueueHandle_t pidSaveResultQueue;

// ============================================================================
// 05. TASK HANDLES
// ============================================================================

// Core 1: real-time controller.
extern TaskHandle_t controlHandle;

// Core 0: OLED, Serial dan NVS.
extern TaskHandle_t monitorHandle;

// ============================================================================
// 06. FLASH MUTEX
// ============================================================================

// Mencegah operasi flash NVS ketika
// motor sedang bergerak.

extern SemaphoreHandle_t flashLock;

// ============================================================================
// 07. HARDWARE CONTROL TIMER
// ============================================================================

// GPTimer hardware ESP32.
extern gptimer_handle_t controlTimer;

// Semaphore khusus trigger timer.
//
// Dipisahkan dari task notification STOP
// agar trigger sampling tidak dianggap
// sebagai perintah emergency STOP.

extern SemaphoreHandle_t controlTickSemaphore;

// ============================================================================
// 08. HARDWARE TIMER INTERFACE
// ============================================================================

// Inisialisasi GPTimer dan interrupt.
// Dipanggil oleh task kontrol Core 1.
bool setupControlTimer();

// Mengaktifkan timer periodik.
bool startControlTimer();

// Menghentikan timer ketika motor OFF.
bool stopControlTimer();

// ============================================================================
// 09. TASK INITIALIZATION
// ============================================================================

// Inisialisasi controller, sensor,
// scheduler dan data boot.
void controlInit(ControlCtx &x);

// Inisialisasi OLED, NVS dan Serial.
void monitorInit(MonitorCtx &m);

// ============================================================================
// 10. TASK EXECUTION
// ============================================================================

// Menjalankan satu siklus kontrol.
//
// Dipicu oleh GPTimer pada frekuensi
// yang ditentukan di config.h.
void controlStep(ControlCtx &x);

// Menjalankan monitoring Core 0.
void monitorStep(MonitorCtx &m);

// ============================================================================
// 11. FREERTOS TASK ENTRY
// ============================================================================

// CORE 1
// - ADC DMA processing
// - Encoder PCNT
// - PID Balance
// - Swing Up
// - Homing
// - Safety protection
// - PWM output

void controlTask(void *);

// CORE 0
// - OLED
// - Serial telemetry
// - PID Tuning
// - Parameter management
// - NVS storage

void monitorTask(void *);
