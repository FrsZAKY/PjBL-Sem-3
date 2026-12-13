
#include "config.h"
#include "types.h"
#include "motor.h"
#include "tasks.h"

#include <Arduino.h>
#include <esp32-hal-cpu.h>
#include <driver/ledc.h>

// ============================================================================
// IP570 V9 HARDWARE OPTIMIZED
//
// Microcontroller : ESP32-WROOM-32E
// CPU             : 240 MHz Dual Core
// Control         : GPTimer 500 Hz
// ADC             : Continuous DMA 32 kHz
// Encoder         : Hardware PCNT
// PWM             : 11-bit / 20 kHz
// Telemetry       : 200 Hz
// ============================================================================

// ============================================================================
// 01. SYSTEM FAILURE HANDLER
// ============================================================================

static void bootFail(const char *reason) {

  // Pastikan driver motor selalu disabled
  // apabila inisialisasi sistem gagal.

  digitalWrite(EN, LOW);

  Serial.printf(
      "I,BOOT FAIL: %s - MOTOR OFF\n",
      reason
  );

  // Tidak menjalankan task kontrol
  // apabila inisialisasi gagal.
}

// ============================================================================
// 02. SAFE GPIO INITIALIZATION
// ============================================================================

static void setupGPIO() {

  // --------------------------------------------------------------------------
  // MOTOR DRIVER
  // --------------------------------------------------------------------------

  pinMode(EN, OUTPUT);

  digitalWrite(EN, LOW);

  pinMode(RPWM, OUTPUT);

  digitalWrite(RPWM, LOW);

  pinMode(LPWM, OUTPUT);

  digitalWrite(LPWM, LOW);

  // --------------------------------------------------------------------------
  // CURRENT SENSE
  // --------------------------------------------------------------------------

  pinMode(R_IS, INPUT);

  pinMode(L_IS, INPUT);

  // --------------------------------------------------------------------------
  // POTENTIOMETER
  // --------------------------------------------------------------------------

  pinMode(ANGLE_PIN, INPUT);

  // Jangan menggunakan analogRead(),
  // analogReadResolution(), atau
  // analogSetPinAttenuation().
  //
  // ADC dikonfigurasi langsung melalui
  // ESP-IDF Continuous DMA pada Core 1.

  // --------------------------------------------------------------------------
  // ENCODER
  // --------------------------------------------------------------------------

  pinMode(ENC_A, INPUT);

  pinMode(ENC_B, INPUT);

  // --------------------------------------------------------------------------
  // PUSH BUTTON
  // --------------------------------------------------------------------------

  pinMode(
      BTN_START,
      INPUT_PULLUP
  );

  pinMode(
      BTN_STOP,
      INPUT_PULLUP
  );

  // --------------------------------------------------------------------------
  // LIMIT SWITCH
  // --------------------------------------------------------------------------

  if (LIMIT_L >= 0) {

    pinMode(
        LIMIT_L,
        INPUT_PULLUP
    );
  }

  if (LIMIT_R >= 0) {

    pinMode(
        LIMIT_R,
        INPUT_PULLUP
    );
  }
}

// ============================================================================
// 03. CPU PERFORMANCE CONFIGURATION
// ============================================================================

static bool setupCPU() {

  // Pastikan ESP32 memiliki dua core.

  if (ESP.getChipCores() != 2) {

    Serial.println(
        "I,DUAL CORE REQUIRED"
    );

    return false;
  }

  // Pastikan CPU bekerja pada 240 MHz.

  if (
      getCpuFrequencyMhz() !=
      CPU_FREQ_MHZ
  ) {

    if (
        !setCpuFrequencyMhz(
            CPU_FREQ_MHZ
        )
    ) {

      Serial.println(
          "I,CPU FREQUENCY SET FAIL"
      );

      return false;
    }
  }

  uint32_t cpuFrequency =
      getCpuFrequencyMhz();

  uint32_t apbFrequency =
      getApbFrequency();

  if (
      cpuFrequency != CPU_FREQ_MHZ
  ) {

    Serial.println(
        "I,CPU FREQUENCY INVALID"
    );

    return false;
  }

  // LEDC memerlukan clock APB 80 MHz
  // untuk konfigurasi PWM 20 kHz 11-bit.

  if (
      apbFrequency != 80000000u
  ) {

    Serial.println(
        "I,APB CLOCK INVALID"
    );

    return false;
  }

  // FreeRTOS tick tetap 1 ms.
  //
  // Sampling PID menggunakan GPTimer,
  // tetapi timeout dan delay task
  // masih menggunakan FreeRTOS.

  if (
      configTICK_RATE_HZ != 1000
  ) {

    Serial.println(
        "I,RTOS TICK INVALID"
    );

    return false;
  }

  Serial.printf(

      "I,CPU=%lu MHz APB=%lu Hz "
      "CORES=%u RTOS=%lu Hz\n",

      (unsigned long)cpuFrequency,

      (unsigned long)apbFrequency,

      unsigned(ESP.getChipCores()),

      (unsigned long)configTICK_RATE_HZ
  );

  return true;
}

// ============================================================================
// 04. PWM HARDWARE INITIALIZATION
// ============================================================================

static bool setupPWM() {

  // Driver tetap disabled selama
  // konfigurasi peripheral LEDC.

  digitalWrite(EN, LOW);

  // --------------------------------------------------------------------------
  // LEDC CLOCK SOURCE
  // --------------------------------------------------------------------------

  if (
      !ledcSetClockSource(
          LEDC_USE_APB_CLK
      )
  ) {

    Serial.println(
        "I,LEDC APB CLOCK FAIL"
    );

    return false;
  }

  // --------------------------------------------------------------------------
  // RIGHT PWM
  // --------------------------------------------------------------------------

  bool rightOK = ledcAttach(

      RPWM,

      PWM_FREQ,

      PWM_BITS
  );

  if (!rightOK) {

    Serial.println(
        "I,RPWM INIT FAIL"
    );

    return false;
  }

  // --------------------------------------------------------------------------
  // LEFT PWM
  // --------------------------------------------------------------------------

  bool leftOK = ledcAttach(

      LPWM,

      PWM_FREQ,

      PWM_BITS
  );

  if (!leftOK) {

    ledcWrite(RPWM, 0);

    Serial.println(
        "I,LPWM INIT FAIL"
    );

    return false;
  }

  motorCoast();

  // --------------------------------------------------------------------------
  // PWM FREQUENCY VALIDATION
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

  motorCoast();

  // Toleransi frekuensi 1%.

  const uint32_t minFreq =

      PWM_FREQ -
      PWM_FREQ / 100;

  const uint32_t maxFreq =

      PWM_FREQ +
      PWM_FREQ / 100;

  if (

      freqR < minFreq ||

      freqR > maxFreq ||

      freqL < minFreq ||

      freqL > maxFreq

  ) {

    Serial.printf(

        "I,PWM FREQ FAIL "
        "R=%lu L=%lu\n",

        (unsigned long)freqR,

        (unsigned long)freqL
    );

    motorCoast();

    return false;
  }

  // Validasi kedua output PWM nol.

  bool zeroR =
      ledcWrite(RPWM, 0);

  bool zeroL =
      ledcWrite(LPWM, 0);

  if (!zeroR || !zeroL) {

    motorCoast();

    Serial.println(
        "I,PWM ZERO FAIL"
    );

    return false;
  }

  digitalWrite(EN, LOW);

  Serial.printf(

      "I,PWM OK "
      "R=%luHz L=%luHz "
      "RES=%d-bit HW_MAX=%d\n",

      (unsigned long)freqR,

      (unsigned long)freqL,

      PWM_BITS,

      PWM_HW_LIMIT
  );

  Serial.printf(

      "I,PWM CONTROL "
      "MIN=%d MAX=%d "
      "SCALE=%.6f SIGN=%d\n",

      PWM_MIN,

      PWM_MAX,

      double(PWM_HW_SCALE),

      MOTOR_SIGN
  );

  return true;
}

// ============================================================================
// 05. COMMUNICATION QUEUE INITIALIZATION
// ============================================================================

static bool setupQueues() {

  // Latest controller data.

  telemetry = xQueueCreate(

      1,

      sizeof(Data)
  );

  // Serial and menu commands.

  commands = xQueueCreate(

      CMD_QUEUE_LEN,

      sizeof(char)
  );

  // Boot data from Core 0.

  bootQueue = xQueueCreate(

      1,

      sizeof(BootInfo)
  );

  // Calibration save request.

  saveQueue = xQueueCreate(

      1,

      sizeof(AngleCal)
  );

  // Calibration save result.

  saveResultQueue = xQueueCreate(

      1,

      sizeof(StorageResult)
  );

  // Live parameter update.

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

  // Flash / NVS interlock.

  flashLock =
      xSemaphoreCreateMutex();

  // --------------------------------------------------------------------------
  // VALIDATE ALL QUEUES
  // --------------------------------------------------------------------------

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

    Serial.println(
        "I,QUEUE OR MUTEX INIT FAIL"
    );

    return false;
  }

  // GPTimer semaphore tidak dibuat di sini.
  //
  // controlTickSemaphore dibuat oleh
  // setupControlTimer() pada Core 1.

  Serial.printf(

      "I,QUEUE OK "
      "TELEM=%d ROWS "
      "ROW_SIZE=%u DATA_SIZE=%u\n",

      TELEM_QUEUE_LEN,

      unsigned(sizeof(TelemRow)),

      unsigned(sizeof(Data))
  );

  return true;
}

// ============================================================================
// 06. START DUAL CORE TASKS
// ============================================================================

static bool setupTasks() {

  // --------------------------------------------------------------------------
  // CORE 1 - REAL TIME CONTROL
  // --------------------------------------------------------------------------

  BaseType_t controlOK =

      xTaskCreatePinnedToCore(

          controlTask,

          "Control",

          CONTROL_STACK_SIZE,

          nullptr,

          CONTROL_PRIORITY,

          &controlHandle,

          CONTROL_CORE
      );

  if (controlOK != pdPASS) {

    controlHandle = nullptr;

    Serial.println(
        "I,CONTROL TASK FAIL"
    );

    return false;
  }

  // Core 1 menunggu bootQueue.
  //
  // ADC DMA dan GPTimer belum berjalan
  // sampai Core 0 selesai memuat NVS.

  // --------------------------------------------------------------------------
  // CORE 0 - MONITORING
  // --------------------------------------------------------------------------

  BaseType_t monitorOK =

      xTaskCreatePinnedToCore(

          monitorTask,

          "Monitor",

          MONITOR_STACK_SIZE,

          nullptr,

          MONITOR_PRIORITY,

          &monitorHandle,

          MONITOR_CORE
      );

  if (monitorOK != pdPASS) {

    monitorHandle = nullptr;

    // Core 1 masih menunggu bootQueue.
    // Hapus task agar tidak ada task
    // yang tertinggal saat boot gagal.

    if (controlHandle) {

      vTaskDelete(controlHandle);

      controlHandle = nullptr;
    }

    Serial.println(
        "I,MONITOR TASK FAIL"
    );

    return false;
  }

  Serial.printf(

      "I,CONTROL TASK CORE=%d "
      "PRIORITY=%d STACK=%lu\n",

      CONTROL_CORE,

      CONTROL_PRIORITY,

      (unsigned long)CONTROL_STACK_SIZE
  );

  Serial.printf(

      "I,MONITOR TASK CORE=%d "
      "PRIORITY=%d STACK=%lu\n",

      MONITOR_CORE,

      MONITOR_PRIORITY,

      (unsigned long)MONITOR_STACK_SIZE
  );

  return true;
}

// ============================================================================
// 07. SYSTEM CONFIGURATION INFORMATION
// ============================================================================

static void printSystemConfig() {

  Serial.println(
      "I,================================"
  );

  Serial.println(
      "I,IP570 V9 HARDWARE OPTIMIZED"
  );

  Serial.println(
      "I,================================"
  );

  Serial.printf(

      "I,CHIP=%s REV=%u CORES=%u\n",

      ESP.getChipModel(),

      unsigned(ESP.getChipRevision()),

      unsigned(ESP.getChipCores())
  );

  Serial.printf(

      "I,CPU=%luMHz APB=%luHz\n",

      (unsigned long)getCpuFrequencyMhz(),

      (unsigned long)getApbFrequency()
  );

  Serial.printf(

      "I,CONTROL TARGET=%luHz "
      "PERIOD=%luus\n",

      (unsigned long)CONTROL_HZ,

      (unsigned long)SAMPLE_US
  );

  Serial.printf(

      "I,GPTIMER TARGET=%luHz "
      "ALARM=%llu ticks\n",

      (unsigned long)CONTROL_TIMER_HZ,

      (unsigned long long)CONTROL_TIMER_ALARM
  );

  Serial.printf(

      "I,ADC DMA TARGET=%lu samples/s "
      "RES=%d-bit WINDOW=%d TRIM=%d\n",

      (unsigned long)ADC_SAMPLE_HZ,

      ADC_BITS,

      ADC_SAMPLES,

      ADC_TRIM
  );

  Serial.printf(

      "I,TELEMETRY=%luHz BAUD=%lu\n",

      (unsigned long)(
          1000000u / TELEM_US
      ),

      (unsigned long)SERIAL_BAUD
  );

  Serial.printf(

      "I,FLASH=%lu bytes "
      "FREE_HEAP=%lu bytes\n",

      (unsigned long)ESP.getFlashChipSize(),

      (unsigned long)ESP.getFreeHeap()
  );

  if (
      LIMIT_L < 0 ||
      LIMIT_R < 0
  ) {

    Serial.println(
        "I,WARNING: LIMIT SWITCH NOT INSTALLED"
    );
  }
}

// ============================================================================
// 08. MAIN SETUP
// ============================================================================

void setup() {

  // --------------------------------------------------------------------------
  // STEP 1: SAFE GPIO
  // --------------------------------------------------------------------------

  setupGPIO();

  // --------------------------------------------------------------------------
  // STEP 2: SERIAL
  // --------------------------------------------------------------------------

  Serial.setTxBufferSize(4096);

  Serial.begin(SERIAL_BAUD);

  delay(500);

  Serial.println(
      "I,BOOT START V9 OPT"
  );

  // --------------------------------------------------------------------------
  // STEP 3: CPU 240 MHz
  // --------------------------------------------------------------------------

  if (!setupCPU()) {

    bootFail("CPU CONFIG");

    return;
  }

  // --------------------------------------------------------------------------
  // STEP 4: HARDWARE PWM
  // --------------------------------------------------------------------------

  if (!setupPWM()) {

    bootFail("PWM CONFIG");

    return;
  }

  // --------------------------------------------------------------------------
  // STEP 5: HARDWARE ENCODER
  // --------------------------------------------------------------------------

  motorCoast();

  Serial.println(
      "I,PCNT INIT START"
  );

  setupEncoder();

  int initialCount = 0;

  if (

      encoder == nullptr ||

      pcnt_unit_get_count(

          encoder,

          &initialCount

      ) != ESP_OK

  ) {

    bootFail("PCNT CONFIG");

    return;
  }

  Serial.printf(

      "I,PCNT OK COUNT=%d\n",

      initialCount
  );

  // --------------------------------------------------------------------------
  // STEP 6: QUEUES AND MUTEX
  // --------------------------------------------------------------------------

  if (!setupQueues()) {

    bootFail("QUEUE CONFIG");

    return;
  }

  // --------------------------------------------------------------------------
  // STEP 7: SYSTEM INFORMATION
  // --------------------------------------------------------------------------

  printSystemConfig();

  // --------------------------------------------------------------------------
  // STEP 8: START TASKS
  // --------------------------------------------------------------------------

  if (!setupTasks()) {

    bootFail("TASK CONFIG");

    return;
  }

  // --------------------------------------------------------------------------
  // STEP 9: SETUP COMPLETE
  // --------------------------------------------------------------------------
  //
  // Core 0:
  // - Load NVS
  // - Send BootInfo
  // - Initialize OLED
  // - Serial monitoring
  //
  // Core 1:
  // - Receive BootInfo
  // - Initialize ADC DMA
  // - Initialize GPTimer
  // - Real-time control
  //
  // Setelah task berjalan, setup() tidak
  // boleh lagi mengubah output motor.
  // --------------------------------------------------------------------------

  Serial.println(
      "I,BOOT TASKS STARTED"
  );

  Serial.println(
      "I,WAIT ADC DMA AND GPTIMER INIT"
  );

  Serial.println(
      "I,V9 SYSTEM SETUP COMPLETE"
  );
}

// ============================================================================
// 09. ARDUINO LOOP
// ============================================================================

void loop() {

  // Seluruh pekerjaan dilakukan
  // oleh Control Task dan Monitor Task.
  //
  // Arduino loop tidak melakukan:
  // - PID
  // - analogRead
  // - PWM
  // - OLED
  // - Serial processing

  vTaskDelay(
      pdMS_TO_TICKS(1000)
  );
}
