
#include "config.h"
#include "types.h"
#include "motor.h"
#include "tasks.h"

// ============================================================================
// SETUP
// ============================================================================

void setup() {

  // ==========================================================================
  // SERIAL COMMUNICATION
  // ==========================================================================

  Serial.setTxBufferSize(4096);
  Serial.begin(SERIAL_BAUD);

  // ==========================================================================
  // MOTOR DRIVER GPIO
  // ==========================================================================

  pinMode(EN, OUTPUT);
  digitalWrite(EN, LOW);

  pinMode(RPWM, OUTPUT);
  digitalWrite(RPWM, LOW);

  pinMode(LPWM, OUTPUT);
  digitalWrite(LPWM, LOW);

  pinMode(R_IS, INPUT);
  pinMode(L_IS, INPUT);

  // ==========================================================================
  // SENSOR AND BUTTON GPIO
  // ==========================================================================

  pinMode(ANGLE_PIN, INPUT);

  pinMode(BTN_START, INPUT_PULLUP);
  pinMode(BTN_STOP, INPUT_PULLUP);

  if (LIMIT_L >= 0)
    pinMode(LIMIT_L, INPUT_PULLUP);

  if (LIMIT_R >= 0)
    pinMode(LIMIT_R, INPUT_PULLUP);

  // ==========================================================================
  // ADC INITIALIZATION
  // ==========================================================================

  analogReadResolution(12);

  analogSetPinAttenuation(
      ANGLE_PIN,
      ADC_11db
  );

  // ==========================================================================
  // PWM INITIALIZATION
  // ==========================================================================

  if (!ledcAttach(RPWM, PWM_FREQ, PWM_BITS) ||
      !ledcAttach(LPWM, PWM_FREQ, PWM_BITS)) {

    Serial.println("I,PWM INIT FAIL");

    return;
  }

  // Motor tidak aktif saat boot
  motorCoast();

  // ==========================================================================
  // HARDWARE PCNT ENCODER
  // ==========================================================================

  setupEncoder();

  // ==========================================================================
  // FREERTOS QUEUE INITIALIZATION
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

  // Validasi seluruh Queue
  if (!telemetry ||
      !commands ||
      !bootQueue ||
      !saveQueue ||
      !saveResultQueue ||
      !paramQueue ||
      !telemQueue) {

    Serial.println("I,QUEUE FAIL");

    return;
  }

  // ==========================================================================
  // CORE 1 - REAL-TIME CONTROL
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

    Serial.println("I,CONTROL TASK FAIL");

    return;
  }

  // ==========================================================================
  // CORE 0 - MONITORING, OLED, SERIAL, NVS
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

    Serial.println("I,MONITOR TASK FAIL");

    return;
  }
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {

  // Seluruh pekerjaan dijalankan oleh FreeRTOS Task
  vTaskDelay(pdMS_TO_TICKS(1000));
}
