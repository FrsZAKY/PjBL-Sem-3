
#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

// ============================================================================
// FREERTOS QUEUE - INTER-CORE COMMUNICATION
// ============================================================================

extern QueueHandle_t telemetry, commands, bootQueue;

extern QueueHandle_t saveQueue, saveResultQueue;
extern QueueHandle_t telemQueue, paramQueue;

// ============================================================================
// NEW - PID TUNING QUEUE
// ============================================================================

// Permintaan penyimpanan PID dari Core 1 ke Core 0
extern QueueHandle_t pidSaveQueue;

// Hasil penyimpanan PID dari Core 0 ke Core 1
extern QueueHandle_t pidSaveResultQueue;

// ============================================================================
// TASK HANDLE
// ============================================================================

extern TaskHandle_t controlHandle;

// ============================================================================
// FLASH & NVS MUTEX
// ============================================================================

extern SemaphoreHandle_t flashLock;

// ============================================================================
// CORE 1 - REAL-TIME CONTROL
// ============================================================================

void controlTask(void *);

// ============================================================================
// CORE 0 - MONITORING & COMMUNICATION
// ============================================================================

void monitorTask(void *);
