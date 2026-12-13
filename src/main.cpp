
#include "config.h"
#include "types.h"
#include "motor.h"
#include "tasks.h"

#include <driver/ledc.h>

// ============================================================================
// INVERTED PENDULUM V8 OPTIMIZED + PID TUNING
//
// PWM     : 11-bit / 20 kHz
// Control : 500 Hz / 2 ms
// Serial  : 460800 baud
//
// FIX:
// - ADC initialization
// - PWM frequency validation
// - Boot diagnostics
// ============================================================================

void setup() {

  // ==========================================================================
  // 01. SAFE MOTOR INITIALIZATION
  // ==========================================================================

  pinMode(EN, OUTPUT);
  digitalWrite(EN, LOW);

  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);

  digitalWrite(RPWM, LOW);
  digitalWrite(LPWM, LOW);

  // ==========================================================================
  // 02. SERIAL COMMUNICATION
  // ==========================================================================

  Serial.setTxBufferSize(4096);
  Serial.begin(SERIAL_BAUD);

  delay(500);

  Serial.println();
  Serial.println("========================");
  Serial.println("I,BOOT START V8 OPT");
  Serial.println("========================");

  // ==========================================================================
  // 03. GPIO CONFIGURATION
  // ==========================================================================

  pinMode(R_IS, INPUT);
  pinMode(L_IS, INPUT);

  pinMode(ANGLE_PIN, INPUT);

  pinMode(BTN_START, INPUT_PULLUP);
  pinMode(BTN_STOP, INPUT_PULLUP);

  if (LIMIT_L >= 0)
    pinMode(LIMIT_L, INPUT_PULLUP);

  if (LIMIT_R >= 0)
    pinMode(LIMIT_R, INPUT_PULLUP);

  // ==========================================================================
  // 04. ADC INITIALIZATION - FIXED
  // ==========================================================================

  analogReadResolution(12);

  // Configure attenuation before registering ADC channel
  analogSetAttenuation(ADC_11db);

  // First reading initializes the ADC channel
  int initialADC = analogRead(ANGLE_PIN);

  Serial.printf(
      "I,ADC INIT GPIO=%d VALUE=%d\n",
      ANGLE_PIN,
      initialADC
  );

  // ==========================================================================
  // 05. CPU AND FREERTOS VALIDATION
  // ==========================================================================

  Serial.printf(
      "I,CPU CORES=%d CPU=%luMHz APB=%luHz\n",
      ESP.getChipCores(),
      (unsigned long)getCpuFrequencyMhz(),
      (unsigned long)getApbFrequency()
  );

  if (configTICK_RATE_HZ != 1000 ||
      ESP.getChipCores() != 2) {

    Serial.println("I,RTOS/CPU CONFIG FAIL");
    return;
  }

  Serial.println("I,CPU/RTOS OK");

  // ==========================================================================
  // 06. PWM CLOCK SOURCE
  // ==========================================================================

  if (!ledcSetClockSource(LEDC_USE_APB_CLK)) {

    Serial.println("I,APB CLOCK FAIL");
    return;
  }

  Serial.println("I,APB CLOCK OK");

  // ==========================================================================
  // 07. PWM HARDWARE INITIALIZATION
  // ==========================================================================

  bool pwmR = ledcAttach(
      RPWM,
      PWM_FREQ,
      PWM_BITS
  );

  bool pwmL = ledcAttach(
      LPWM,
      PWM_FREQ,
      PWM_BITS
  );

  if (!pwmR || !pwmL) {

    digitalWrite(EN, LOW);

    Serial.printf(
        "I,PWM INIT FAIL R=%d L=%d\n",
        int(pwmR),
        int(pwmL)
    );

    return;
  }

  motorCoast();

  // ==========================================================================
  // 08. PWM FREQUENCY VALIDATION - FIXED
  // ==========================================================================

  // ledcReadFreq() returns zero when duty is zero.
  // ledcChangeFrequency() returns configured timer frequency.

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

  Serial.printf(
      "I,PWM CHECK R=%lu L=%lu Hz\n",
      (unsigned long)freqR,
      (unsigned long)freqL
  );

  // Frequency tolerance: +/- 1%

  if (freqR < 19800 ||
      freqR > 20200 ||
      freqL < 19800 ||
      freqL > 20200) {

    Serial.println("I,PWM FREQ FAIL");
    return;
  }

  Serial.printf(
      "I,PWM OK: %d-bit / %dHz / MAX=%d\n",
      PWM_BITS,
      PWM_FREQ,
      PWM_HW_LIMIT
  );

  // ==========================================================================
  // 09. HARDWARE PCNT ENCODER
  // ==========================================================================

  setupEncoder();

  Serial.println("I,ENCODER OK");

  // ==========================================================================
  // 10. FREERTOS QUEUES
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
  // 11. PID TUNING QUEUES
  // ==========================================================================

  pidSaveQueue = xQueueCreate(
      1,
      sizeof(Params)
  );

  pidSaveResultQueue = xQueueCreate(
      1,
      sizeof(PidTuneResult)
  );

  // ==========================================================================
  // 12. FLASH / NVS MUTEX
  // ==========================================================================

  flashLock = xSemaphoreCreateMutex();

  // ==========================================================================
  // 13. RESOURCE VALIDATION
  // ==========================================================================

  if (!telemetry ||
      !commands ||
      !bootQueue ||
      !saveQueue ||
      !saveResultQueue ||
      !paramQueue ||
      !telemQueue ||
      !pidSaveQueue ||
      !pidSaveResultQueue ||
      !flashLock) {

    motorCoast();

    Serial.println("I,QUEUE FAIL - MOTOR OFF");

    return;
  }

  Serial.println("I,QUEUE OK");

  Serial.printf(
      "I,FREE HEAP=%lu bytes\n",
      (unsigned long)ESP.getFreeHeap()
  );

  // ==========================================================================
  // 14. CORE 1 - REAL-TIME CONTROL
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

    motorCoast();

    Serial.println("I,CONTROL TASK FAIL");

    return;
  }

  Serial.println("I,CORE 1 OK");

  // ==========================================================================
  // 15. CORE 0 - OLED, SERIAL, NVS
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

    motorCoast();

    Serial.println("I,MONITOR TASK FAIL");

    return;
  }

  Serial.println("I,CORE 0 OK");

  // ==========================================================================
  // 16. BOOT COMPLETE
  // ==========================================================================

  Serial.printf(
      "I,CONTROL PERIOD=%dms\n",
      SAMPLE_MS
  );

  Serial.println("I,BOOT COMPLETE");
}

// ============================================================================
// ARDUINO LOOP
// ============================================================================

void loop() {

  vTaskDelay(pdMS_TO_TICKS(1000));
}
