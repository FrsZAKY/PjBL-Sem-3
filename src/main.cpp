
#include "config.h"
#include "types.h"
#include "motor.h"
#include "tasks.h"
#include "status_led.h"

#include <Arduino.h>

#include <esp32-hal-cpu.h>
#include <esp32-hal-ledc.h>

#include <driver/ledc.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

// ============================================================================
// IP570 V9.1 - OPTIMIZED ORIGINAL LOGIC
// REVISION: PWM FREQUENCY VALIDATION FIX
//
// ESP32-WROOM-32E
//
// Algorithm : Original V8
// Hardware  : V9 Optimized
//
// CPU            : 240 MHz
// APB            : 80 MHz
// Control Core   : Core 1
// Monitor Core   : Core 0
// Scheduler      : GPTimer
// ADC            : Continuous DMA 32 kHz
// PWM            : LEDC 11-bit / 20 kHz
// Encoder        : Hardware PCNT x4
//
// Initial control validation : 200 Hz
// Final control target       : 500 Hz
// ============================================================================


// ============================================================================
// 01. SAFE INITIALIZATION FAILURE
// ============================================================================

static void startupFail(const char *reason) {

  digitalWrite(EN, LOW);
  statusLedStartupFault();

  Serial.printf(
      "I,STARTUP FAIL: %s - MOTOR OFF\n",
      reason
  );
}


// ============================================================================
// 02. GPIO INITIALIZATION
// ============================================================================

static void setupGPIO() {

  // Motor enable - first priority.

  pinMode(EN, OUTPUT);
  digitalWrite(EN, LOW);

  // Motor PWM.

  pinMode(RPWM, OUTPUT);
  digitalWrite(RPWM, LOW);

  pinMode(LPWM, OUTPUT);
  digitalWrite(LPWM, LOW);

  // Current sense - belum digunakan.

  pinMode(R_IS, INPUT);
  pinMode(L_IS, INPUT);

  // Angle potentiometer.
  //
  // ADC Continuous DMA dikonfigurasi
  // oleh setupADC() pada Core 1.
  //
  // Jangan menggunakan analogRead()
  // atau konfigurasi ADC one-shot.

  pinMode(ANGLE_PIN, INPUT);

  // Encoder.

  pinMode(ENC_A, INPUT);
  pinMode(ENC_B, INPUT);

  // Push buttons.

  pinMode(BTN_START, INPUT_PULLUP);
  pinMode(BTN_STOP, INPUT_PULLUP);

  // Optional limit switches.

  if (LIMIT_L >= 0)
    pinMode(LIMIT_L, INPUT_PULLUP);

  if (LIMIT_R >= 0)
    pinMode(LIMIT_R, INPUT_PULLUP);
}


// ============================================================================
// 03. CPU AND RTOS CONFIGURATION
// ============================================================================

static bool setupCPU() {

  // Verify dual core.

  if (ESP.getChipCores() != 2) {

    startupFail("DUAL CORE REQUIRED");
    return false;
  }

  // Configure CPU frequency.

  if (getCpuFrequencyMhz() != CPU_FREQ_MHZ) {

    if (!setCpuFrequencyMhz(CPU_FREQ_MHZ)) {

      startupFail("CPU CLOCK CONFIG");
      return false;
    }
  }

  if (getCpuFrequencyMhz() != CPU_FREQ_MHZ) {

    startupFail("CPU CLOCK INVALID");
    return false;
  }

  // Verify APB clock.

  uint32_t apbFrequency = getApbFrequency();

  if (apbFrequency != 80000000UL) {

    startupFail("APB CLOCK INVALID");
    return false;
  }

  // Verify FreeRTOS tick rate.

  if (configTICK_RATE_HZ != 1000) {

    startupFail("RTOS TICK INVALID");
    return false;
  }

  return true;
}


// ============================================================================
// 04. HARDWARE PWM INITIALIZATION - FIXED
// ============================================================================

static bool setupPWM() {

  // Motor harus tetap OFF
  // selama konfigurasi LEDC.

  digitalWrite(EN, LOW);

  // --------------------------------------------------------------------------
  // LEDC CLOCK SOURCE
  // --------------------------------------------------------------------------

  if (!ledcSetClockSource(LEDC_USE_APB_CLK)) {

    startupFail("LEDC APB CLOCK");
    return false;
  }

  // --------------------------------------------------------------------------
  // RIGHT PWM
  // --------------------------------------------------------------------------

  if (!ledcAttach(
          RPWM,
          PWM_FREQ,
          PWM_BITS
      )) {

    startupFail("RPWM INIT");
    return false;
  }

  if (!ledcWrite(RPWM, 0)) {

    startupFail("RPWM ZERO");
    return false;
  }

  // --------------------------------------------------------------------------
  // LEFT PWM
  // --------------------------------------------------------------------------

  if (!ledcAttach(
          LPWM,
          PWM_FREQ,
          PWM_BITS
      )) {

    startupFail("LPWM INIT");
    return false;
  }

  if (!ledcWrite(LPWM, 0)) {

    startupFail("LPWM ZERO");
    return false;
  }

  // --------------------------------------------------------------------------
  // VERIFY PWM FREQUENCY - BUG FIX
  // --------------------------------------------------------------------------
  //
  // Arduino ESP32 Core 3.3.11:
  //
  // ledcReadFreq() dapat mengembalikan
  // 0 Hz ketika duty cycle = 0.
  //
  // Hal tersebut menyebabkan false fault
  // PWM FREQ FAIL pada versi sebelumnya.
  //
  // Gunakan ledcChangeFrequency() untuk
  // konfigurasi sekaligus mendapatkan
  // frekuensi aktual timer LEDC.
  //
  // EN tetap LOW.
  // Motor tidak bergerak.
  // --------------------------------------------------------------------------

  uint32_t freqR = ledcChangeFrequency(
      RPWM,
      PWM_FREQ,
      PWM_BITS
  );

  uint32_t freqL = ledcChangeFrequency(
      LPWM,
      PWM_FREQ,
      PWM_BITS
  );

  // Pastikan kedua duty cycle kembali nol.

  bool zeroR = ledcWrite(RPWM, 0);
  bool zeroL = ledcWrite(LPWM, 0);

  if (!zeroR || !zeroL) {

    motorCoast();

    startupFail("PWM ZERO AFTER CONFIG");
    return false;
  }

  // Frequency tolerance: +/- 1%.

  constexpr uint32_t tolerance =
      PWM_FREQ / 100;

  constexpr uint32_t freqMin =
      PWM_FREQ - tolerance;

  constexpr uint32_t freqMax =
      PWM_FREQ + tolerance;

  if (
      freqR < freqMin ||
      freqR > freqMax ||
      freqL < freqMin ||
      freqL > freqMax
  ) {

    motorCoast();

    Serial.printf(
        "I,PWM FREQ FAIL R=%lu L=%lu\n",
        (unsigned long)freqR,
        (unsigned long)freqL
    );

    startupFail("PWM FREQUENCY");

    return false;
  }

  // --------------------------------------------------------------------------
  // FINAL MOTOR SAFE STATE
  // --------------------------------------------------------------------------

  motorCoast();

  if (!getMotorOutput().valid) {

    startupFail("PWM OUTPUT INVALID");
    return false;
  }

  Serial.printf(
      "I,PWM INIT OK R=%luHz L=%luHz "
      "BITS=%d LOGICAL_MAX=%d HW_MAX=%d\n",

      (unsigned long)freqR,
      (unsigned long)freqL,

      PWM_BITS,
      PWM_LIMIT,
      PWM_HW_LIMIT
  );

  return true;
}


// ============================================================================
// 05. FREERTOS QUEUE INITIALIZATION
// ============================================================================

static bool setupQueues() {

  // Controller telemetry.

  telemetry = xQueueCreate(
      1,
      sizeof(Data)
  );

  // Command queue.

  commands = xQueueCreate(
      CMD_QUEUE_LEN,
      sizeof(char)
  );

  // Boot information.

  bootQueue = xQueueCreate(
      1,
      sizeof(BootInfo)
  );

  // Calibration storage request.

  saveQueue = xQueueCreate(
      1,
      sizeof(AngleCal)
  );

  // Calibration storage result.

  saveResultQueue = xQueueCreate(
      1,
      sizeof(StorageResult)
  );

  // Parameter update.

  paramQueue = xQueueCreate(
      1,
      sizeof(Params)
  );

  // Serial telemetry buffer.

  telemQueue = xQueueCreate(
      TELEM_QUEUE_LEN,
      sizeof(TelemRow)
  );

  // PID tuning save request.

  pidSaveQueue = xQueueCreate(
      1,
      sizeof(Params)
  );

  // PID tuning save result.

  pidSaveResultQueue = xQueueCreate(
      1,
      sizeof(PidTuneResult)
  );

  // Flash access mutex.

  flashLock = xSemaphoreCreateMutex();

  // Verify all queues and mutex.

  if (
      !telemetry ||
      !commands ||
      !bootQueue ||
      !saveQueue ||
      !saveResultQueue ||
      !paramQueue ||
      !telemQueue ||
      !pidSaveQueue ||
      !pidSaveResultQueue ||
      !flashLock
  ) {

    startupFail("QUEUE / MUTEX INIT");
    return false;
  }

  Serial.printf(
      "I,QUEUE INIT OK TELEM=%d ROW_BYTES=%u\n",
      TELEM_QUEUE_LEN,
      unsigned(sizeof(TelemRow))
  );

  return true;
}


// ============================================================================
// 06. HARDWARE CONFIGURATION REPORT
// ============================================================================

static void printHardwareConfig() {

  Serial.println();

  Serial.println(
      "========================================"
  );

  Serial.println(
      " IP570 V9.1 - OPTIMIZED ORIGINAL LOGIC"
  );

  Serial.println(
      " Algorithm V8 + Hardware V9"
  );

  Serial.println(
      " Kelompok C1 - ITS DTEO"
  );

  Serial.println(
      " PWM FREQUENCY VALIDATION FIX"
  );

  Serial.println(
      "========================================"
  );

  Serial.printf(
      "I,CPU=%luMHz APB=%luHz CORES=%u\n",
      (unsigned long)getCpuFrequencyMhz(),
      (unsigned long)getApbFrequency(),
      unsigned(ESP.getChipCores())
  );

  Serial.printf(
      "I,RTOS TICK=%luHz\n",
      (unsigned long)configTICK_RATE_HZ
  );

  Serial.printf(
      "I,CONTROL CORE=%d PRIORITY=%d STACK=%lu\n",
      CONTROL_CORE,
      CONTROL_PRIORITY,
      (unsigned long)CONTROL_STACK_SIZE
  );

  Serial.printf(
      "I,MONITOR CORE=%d PRIORITY=%d STACK=%lu\n",
      MONITOR_CORE,
      MONITOR_PRIORITY,
      (unsigned long)MONITOR_STACK_SIZE
  );

  Serial.printf(
      "I,CONTROL TARGET=%luHz PERIOD=%luus\n",
      (unsigned long)CONTROL_HZ,
      (unsigned long)SAMPLE_US
  );

  Serial.printf(
      "I,GPTIMER=%luHz ALARM=%lu\n",
      (unsigned long)CONTROL_TIMER_HZ,
      (unsigned long)CONTROL_TIMER_ALARM
  );

  Serial.printf(
      "I,ADC DMA TARGET=%luHz BITS=%d "
      "SAMPLES=%d TRIM=%d\n",

      (unsigned long)ADC_SAMPLE_HZ,
      ADC_BITS,
      ADC_SAMPLES,
      ADC_TRIM
  );

  Serial.printf(
      "I,PWM TARGET=%dHz BITS=%d "
      "LOGICAL=%d HW=%d SIGN=%d\n",

      PWM_FREQ,
      PWM_BITS,
      PWM_LIMIT,
      PWM_HW_LIMIT,
      MOTOR_SIGN
  );

  Serial.printf(
      "I,TRACK LENGTH=%.1fmm\n",
      double(TRACK_MM)
  );

  Serial.printf(
      "I,FREE HEAP=%lu\n",
      (unsigned long)ESP.getFreeHeap()
  );

  Serial.println(
      "I,CONTROL LOGIC=V8 CASCADE PID + AUTO TRIM"
  );

  Serial.println(
      "I,FRICTION=CONTINUOUS V8"
  );

  Serial.println(
      "I,FORCED MINIMUM PWM=OFF"
  );

  Serial.println(
      "I,SWING=ENERGY BASED V8"
  );

  Serial.println(
      "I,PRBS DEFAULT=OFF"
  );

  Serial.println(
      "I,MOTOR ENABLE=LOW"
  );

  Serial.println(
      "========================================"
  );
}


// ============================================================================
// 07. DUAL CORE TASK INITIALIZATION
// ============================================================================

static bool setupTasks() {

  // --------------------------------------------------------------------------
  // CORE 1 - REAL-TIME CONTROL
  // --------------------------------------------------------------------------
  //
  // Menunggu bootQueue sampai Core 0
  // selesai membaca NVS dan menampilkan
  // loading screen.
  // --------------------------------------------------------------------------

  BaseType_t controlCreated =
      xTaskCreatePinnedToCore(

          controlTask,
          "Control",
          CONTROL_STACK_SIZE,
          nullptr,
          CONTROL_PRIORITY,
          &controlHandle,
          CONTROL_CORE
      );

  if (controlCreated != pdPASS) {

    startupFail("CONTROL TASK INIT");
    return false;
  }

  // --------------------------------------------------------------------------
  // CORE 0 - MONITORING
  // --------------------------------------------------------------------------
  //
  // OLED
  // Loading screen
  // Serial
  // NVS
  // PID Tuning
  // Hardware diagnostics
  // --------------------------------------------------------------------------

  BaseType_t monitorCreated =
      xTaskCreatePinnedToCore(

          monitorTask,
          "Monitor",
          MONITOR_STACK_SIZE,
          nullptr,
          MONITOR_PRIORITY,
          &monitorHandle,
          MONITOR_CORE
      );

  if (monitorCreated != pdPASS) {

    // Core 1 masih menunggu bootQueue.
    // Hentikan agar tidak berjalan parsial.

    if (controlHandle != nullptr) {

      vTaskDelete(controlHandle);
      controlHandle = nullptr;
    }

    startupFail("MONITOR TASK INIT");
    return false;
  }

  Serial.println(
      "I,DUAL CORE TASK INIT OK"
  );

  return true;
}


// ============================================================================
// 08. MAIN SETUP
// ============================================================================

void setup() {

  // Step 1: Motor safety and GPIO.

  setupGPIO();
  statusLedBegin();

  // Step 2: Serial initialization.

  Serial.setTxBufferSize(4096);
  Serial.begin(SERIAL_BAUD);

  // Step 3: CPU and FreeRTOS.

  if (!setupCPU())
    return;

  // Step 4: Hardware report.

  printHardwareConfig();

  // Step 5: Hardware LEDC PWM.

  if (!setupPWM())
    return;

  // Step 6: Hardware PCNT encoder.

  setupEncoder();

  if (encoder == nullptr) {

    startupFail("PCNT INIT");
    return;
  }

  // Step 7: Queues and mutex.

  if (!setupQueues())
    return;

  // Step 8: Dual core tasks.

  if (!setupTasks())
    return;

  // Step 9: Startup complete.
  //
  // Core 0:
  // - Load NVS
  // - Initialize OLED
  // - Loading screen Kelompok C1
  // - Send BootInfo
  //
  // Core 1:
  // - Receive BootInfo
  // - Setup ADC DMA
  // - Setup GPTimer
  // - Start control cycle
  //
  // Motor tetap OFF sampai
  // syarat START terpenuhi.

  Serial.println(
      "I,MAIN SETUP COMPLETE"
  );
}


// ============================================================================
// 09. ARDUINO LOOP
// ============================================================================

void loop() {

  // Only the status indicator runs here. PID/GPTimer stays unchanged.
  statusLedUpdate(millis());
  vTaskDelay(pdMS_TO_TICKS(5));
}