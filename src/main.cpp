
#include "config.h"
#include "types.h"
#include "motor.h"
#include "tasks.h"

#include <driver/ledc.h>

// ============================================================================
// INVERTED PENDULUM V8 OPTIMIZED
// ESP32 DUAL CORE
//
// PWM     : 11-bit / 20 kHz
// Control : 500 Hz / 2 ms
// Serial  : 460800 baud
// ============================================================================

void setup() {

  // ==========================================================================
  // SERIAL COMMUNICATION
  // ==========================================================================

  Serial.setTxBufferSize(4096);

  Serial.begin(SERIAL_BAUD);

  // ==========================================================================
  // MOTOR DRIVER - SAFE INITIALIZATION
  // ==========================================================================

  pinMode(EN, OUTPUT);
  digitalWrite(EN, LOW);

  pinMode(RPWM, OUTPUT);
  digitalWrite(RPWM, LOW);

  pinMode(LPWM, OUTPUT);
  digitalWrite(LPWM, LOW);

  // ==========================================================================
  // SENSOR INPUT
  // ==========================================================================

  pinMode(R_IS, INPUT);
  pinMode(L_IS, INPUT);

  pinMode(ANGLE_PIN, INPUT);

  // ==========================================================================
  // PUSHBUTTON
  // ==========================================================================

  pinMode(BTN_START, INPUT_PULLUP);
  pinMode(BTN_STOP, INPUT_PULLUP);

  // Optional limit switch
  if (LIMIT_L >= 0)
    pinMode(LIMIT_L, INPUT_PULLUP);

  if (LIMIT_R >= 0)
    pinMode(LIMIT_R, INPUT_PULLUP);

  // ==========================================================================
  // ADC CONFIGURATION
  // ==========================================================================

  analogReadResolution(12);

  analogSetPinAttenuation(
      ANGLE_PIN,
      ADC_11db
  );

  // ==========================================================================
  // CPU AND FREERTOS VALIDATION
  // ==========================================================================

  if (configTICK_RATE_HZ != 1000 ||
      ESP.getChipCores() != 2) {

    Serial.println(
        "I,RTOS/CPU CONFIG FAIL"
    );

    return;
  }

  // ==========================================================================
  // PWM CLOCK - APB
  // ==========================================================================

  if (!ledcSetClockSource(
          LEDC_USE_APB_CLK
      )) {

    Serial.println(
        "I,APB CLOCK FAIL"
    );

    return;
  }

  // ==========================================================================
  // PWM INITIALIZATION - 11-BIT / 20 kHz
  // ==========================================================================

  if (!ledcAttach(
          RPWM,
          PWM_FREQ,
          PWM_BITS
      ) ||

      !ledcAttach(
          LPWM,
          PWM_FREQ,
          PWM_BITS
      )) {

    Serial.println(
        "I,PWM INIT FAIL - EN LOW"
    );

    return;
  }

  // ==========================================================================
  // PWM FREQUENCY VALIDATION
  // ==========================================================================

  uint32_t freqR = ledcReadFreq(RPWM);
  uint32_t freqL = ledcReadFreq(LPWM);

  // Frequency tolerance: +/- 1%

  if (freqR < 19800 ||
      freqR > 20200 ||

      freqL < 19800 ||
      freqL > 20200) {

    motorCoast();

    Serial.println(
        "I,PWM FREQ FAIL"
    );

    return;
  }

  // ==========================================================================
  // PRINT HARDWARE CONFIGURATION
  // ==========================================================================

  Serial.printf(

      "I,V8 OPT PWM=%d-bit "
      "R=%lu L=%lu Hz "
      "control=%d ms units=0..%d\n",

      PWM_BITS,

      (unsigned long)freqR,
      (unsigned long)freqL,

      SAMPLE_MS,
      PWM_LIMIT
  );

  // ==========================================================================
  // MOTOR OFF AND HARDWARE ENCODER
  // ==========================================================================

  motorCoast();

  setupEncoder();

  // ==========================================================================
  // FREERTOS QUEUE
  // ==========================================================================

  telemetry = xQueueCreate(
      1,
      sizeof(Data)
  );

  commands = xQueueCreate(
      CMD_QUEUE_LEN,
      sizeof(char)
  );

  bootQueue = xQueueCreate(
      1,
      sizeof(BootInfo)
  );

  saveQueue = xQueueCreate(
      1,
      sizeof(AngleCal)
  );

  saveResultQueue = xQueueCreate(
      1,
      sizeof(StorageResult)
  );

  paramQueue = xQueueCreate(
      1,
      sizeof(Params)
  );

  telemQueue = xQueueCreate(
      TELEM_QUEUE_LEN,
      sizeof(TelemRow)
  );

  // ==========================================================================
  // FLASH / NVS MUTEX
  // ==========================================================================

  flashLock = xSemaphoreCreateMutex();

  // ==========================================================================
  // RESOURCE VALIDATION
  // ==========================================================================

  if (!telemetry ||
      !commands ||
      !bootQueue ||
      !saveQueue ||
      !saveResultQueue ||
      !paramQueue ||
      !telemQueue ||
      !flashLock) {

    Serial.println(
        "I,QUEUE FAIL"
    );

    return;
  }

  // ==========================================================================
  // CORE 1 - REAL-TIME CONTROLLER
  //
  // Priority : 4
  // Stack    : 8192 bytes
  //
  // ADC, PCNT, PID, Swing Up,
  // Safety and PWM
  // ==========================================================================

  if (xTaskCreatePinnedToCore(

          controlTask,
          "Control",
          8192,
          nullptr,
          4,
          &controlHandle,
          1

      ) != pdPASS) {

    Serial.println(
        "I,CONTROL TASK FAIL"
    );

    return;
  }

  // ==========================================================================
  // CORE 0 - MONITORING
  //
  // Priority : 1
  // Stack    : 8192 bytes
  //
  // OLED, Serial, Live Tuning,
  // NVS and Telemetry
  // ==========================================================================

  if (xTaskCreatePinnedToCore(

          monitorTask,
          "Monitor",
          8192,
          nullptr,
          1,
          nullptr,
          0

      ) != pdPASS) {

    Serial.println(
        "I,MONITOR TASK FAIL"
    );

    return;
  }
}

// ============================================================================
// ARDUINO LOOP
// ============================================================================

void loop() {

  // Seluruh pekerjaan dijalankan
  // oleh FreeRTOS Task.

  vTaskDelay(pdMS_TO_TICKS(1000));
}
