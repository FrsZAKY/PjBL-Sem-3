
#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

// ============================================================================
// FREERTOS QUEUES
// ============================================================================

extern QueueHandle_t telemetry;
extern QueueHandle_t commands;
extern QueueHandle_t bootQueue;

extern QueueHandle_t saveQueue;
extern QueueHandle_t saveResultQueue;
extern QueueHandle_t telemQueue;
extern QueueHandle_t paramQueue;

// ============================================================================
// TASK HANDLE
// ============================================================================

extern TaskHandle_t controlHandle;

// ============================================================================
// DUAL CORE TASKS
// ============================================================================

// Core 1 - Real-time Control
void controlTask(void *);

// Core 0 - Monitoring, OLED, Serial, NVS
void monitorTask(void *);
