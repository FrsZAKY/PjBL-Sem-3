
#include "tasks.h"
#include "controller.h"
#include "motor.h"
#include "display.h"
#include "params.h"
#include "calibration.h"
#include "utils.h"

#include <Wire.h>
#include <esp_timer.h>
#include <esp_attr.h>

#include <math.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <stdio.h>

// ============================================================================
// IP570 V9 HARDWARE OPTIMIZED + STARTUP LOADING SCREEN
//
// Core 1 : GPTimer, ADC DMA, PCNT, PID, PWM
// Core 0 : OLED, Serial, NVS, Parameter Management
// ============================================================================

// ============================================================================
// 01. GLOBAL QUEUES AND TASK HANDLES
// ============================================================================

QueueHandle_t telemetry = nullptr;
QueueHandle_t commands = nullptr;
QueueHandle_t bootQueue = nullptr;

QueueHandle_t saveQueue = nullptr;
QueueHandle_t saveResultQueue = nullptr;
QueueHandle_t telemQueue = nullptr;
QueueHandle_t paramQueue = nullptr;

QueueHandle_t pidSaveQueue = nullptr;
QueueHandle_t pidSaveResultQueue = nullptr;

TaskHandle_t controlHandle = nullptr;
TaskHandle_t monitorHandle = nullptr;

SemaphoreHandle_t flashLock = nullptr;

static SemaphoreHandle_t paramGuard = nullptr;

// ============================================================================
// 02. HARDWARE CONTROL TIMER
// ============================================================================

gptimer_handle_t controlTimer = nullptr;

SemaphoreHandle_t controlTickSemaphore = nullptr;

static bool timerRunning = false;

static portMUX_TYPE timerMux =
    portMUX_INITIALIZER_UNLOCKED;

static volatile uint32_t timerSequence = 0;

static volatile uint32_t timerTimestampUs = 0;

// Hanya diakses ketika flashLock dipegang.

static uint32_t flashEpoch = 0;

struct TimerSnapshot {

  uint32_t sequence;
  uint32_t timestampUs;
};

// ============================================================================
// 03. GPTIMER INTERRUPT
// ============================================================================

static bool IRAM_ATTR onControlAlarm(
    gptimer_handle_t timer,
    const gptimer_alarm_event_data_t *edata,
    void *userData
) {

  (void)timer;
  (void)edata;
  (void)userData;

  uint32_t now =
      uint32_t(esp_timer_get_time());

  portENTER_CRITICAL_ISR(&timerMux);

  // FIX: hindari warning volatile increment C++20.

  timerSequence = timerSequence + 1u;

  timerTimestampUs = now;

  portEXIT_CRITICAL_ISR(&timerMux);

  BaseType_t higherPriorityWoken = pdFALSE;

  xSemaphoreGiveFromISR(
      controlTickSemaphore,
      &higherPriorityWoken
  );

  return higherPriorityWoken == pdTRUE;
}

static TimerSnapshot getTimerSnapshot() {

  TimerSnapshot result = {};

  portENTER_CRITICAL(&timerMux);

  result.sequence = timerSequence;
  result.timestampUs = timerTimestampUs;

  portEXIT_CRITICAL(&timerMux);

  return result;
}

// ============================================================================
// 04. HARDWARE TIMER INITIALIZATION
// ============================================================================

bool setupControlTimer() {

  if (controlTimer != nullptr)
    return true;

  controlTickSemaphore =
      xSemaphoreCreateBinary();

  if (!controlTickSemaphore)
    return false;

  gptimer_config_t timerConfig = {};

  timerConfig.clk_src =
      GPTIMER_CLK_SRC_DEFAULT;

  timerConfig.direction =
      GPTIMER_COUNT_UP;

  timerConfig.resolution_hz =
      CONTROL_TIMER_HZ;

  esp_err_t err = gptimer_new_timer(
      &timerConfig,
      &controlTimer
  );

  if (err != ESP_OK) {

    controlTimer = nullptr;

    vSemaphoreDelete(controlTickSemaphore);

    controlTickSemaphore = nullptr;

    return false;
  }

  gptimer_event_callbacks_t callbacks = {};

  callbacks.on_alarm = onControlAlarm;

  err = gptimer_register_event_callbacks(
      controlTimer,
      &callbacks,
      nullptr
  );

  if (err != ESP_OK) {

    gptimer_del_timer(controlTimer);

    controlTimer = nullptr;

    vSemaphoreDelete(controlTickSemaphore);

    controlTickSemaphore = nullptr;

    return false;
  }

  gptimer_alarm_config_t alarmConfig = {};

  alarmConfig.alarm_count =
      CONTROL_TIMER_ALARM;

  alarmConfig.reload_count = 0;

  alarmConfig.flags.auto_reload_on_alarm = true;

  err = gptimer_set_alarm_action(
      controlTimer,
      &alarmConfig
  );

  if (err != ESP_OK) {

    gptimer_del_timer(controlTimer);

    controlTimer = nullptr;

    vSemaphoreDelete(controlTickSemaphore);

    controlTickSemaphore = nullptr;

    return false;
  }

  err = gptimer_enable(controlTimer);

  if (err != ESP_OK) {

    gptimer_del_timer(controlTimer);

    controlTimer = nullptr;

    vSemaphoreDelete(controlTickSemaphore);

    controlTickSemaphore = nullptr;

    return false;
  }

  return true;
}

// ============================================================================
// 05. START AND STOP HARDWARE TIMER
// ============================================================================

bool startControlTimer() {

  if (!controlTimer ||
      !controlTickSemaphore)
    return false;

  if (timerRunning)
    return true;

  xSemaphoreTake(
      controlTickSemaphore,
      0
  );

  portENTER_CRITICAL(&timerMux);

  timerSequence = 0;

  timerTimestampUs = 0;

  portEXIT_CRITICAL(&timerMux);

  if (
      gptimer_set_raw_count(
          controlTimer,
          0
      ) != ESP_OK
  ) {

    return false;
  }

  if (
      gptimer_start(controlTimer)
      != ESP_OK
  ) {

    return false;
  }

  timerRunning = true;

  return true;
}

bool stopControlTimer() {

  if (!controlTimer)
    return false;

  if (!timerRunning)
    return true;

  // Timer hanya boleh dihentikan
  // ketika motor benar-benar OFF.

  if (getMotorOutput().enabled)
    return false;

  if (
      gptimer_stop(controlTimer)
      != ESP_OK
  ) {

    return false;
  }

  timerRunning = false;

  xSemaphoreTake(
      controlTickSemaphore,
      0
  );

  return true;
}

// ============================================================================
// 06. PID TUNING BUTTONS
// ============================================================================

static bool pidPage(Page p) {

  return
      p == PID_TUNE ||
      p == PID_SAVING;
}

static char pidButtons(
    ControlCtx &x,
    bool startRaw,
    bool stopRaw,
    bool serialStop,
    uint32_t ms
) {

  const bool released =
      !startRaw &&
      !stopRaw &&
      !x.startBtn.down &&
      !x.stopBtn.down;

  if (serialStop) {

    x.pidGesture = PID_GESTURE_RELEASE;

    return 'S';
  }

  if (x.pidGesture == PID_GESTURE_RELEASE) {

    if (released)
      x.pidGesture = PID_GESTURE_IDLE;

    return 0;
  }

  // Kedua tombol ditekan = batal.

  if (
      (startRaw && stopRaw) ||
      (x.pidGesture == PID_GESTURE_START && stopRaw) ||
      (x.pidGesture == PID_GESTURE_STOP && startRaw)
  ) {

    x.pidGesture = PID_GESTURE_RELEASE;

    return 'S';
  }

  if (x.pidGesture == PID_GESTURE_IDLE) {

    if (
        x.startBtn.pressed &&
        !stopRaw &&
        !x.stopBtn.down
    ) {

      x.pidGesture = PID_GESTURE_START;

      x.pidPressMs = ms;

    } else if (
        x.stopBtn.pressed &&
        !startRaw &&
        !x.startBtn.down
    ) {

      x.pidGesture = PID_GESTURE_STOP;

      x.pidPressMs = ms;
    }

    return 0;
  }

  // START pendek = tambah nilai.
  // START panjang = pindah parameter.

  if (
      x.pidGesture == PID_GESTURE_START &&
      x.startBtn.released
  ) {

    x.pidGesture = PID_GESTURE_RELEASE;

    return
        uint32_t(ms - x.pidPressMs) >= PID_HOLD_MS
        ? '>'
        : '+';
  }

  // STOP pendek = kurangi nilai.
  // STOP panjang = simpan NVS.

  if (
      x.pidGesture == PID_GESTURE_STOP &&
      x.stopBtn.released
  ) {

    x.pidGesture = PID_GESTURE_RELEASE;

    return
        uint32_t(ms - x.pidPressMs) >= PID_HOLD_MS
        ? 'V'
        : '-';
  }

  return 0;
}

// ============================================================================
// 07. TIMING STABILITY
// ============================================================================

static void resetTimingStability(
    ControlCtx &x
) {

  x.timingStable = false;

  x.timingTracking = false;
}

static void updateTimingStability(
    ControlCtx &x,
    bool valid,
    uint32_t ms
) {

  if (!valid) {

    resetTimingStability(x);

    return;
  }

  if (!x.timingTracking) {

    x.timingTracking = true;

    x.timingStableSinceMs = ms;
  }

  x.timingStable =
      uint32_t(
          ms - x.timingStableSinceMs
      ) >= TIMING_READY_MS;
}

// ============================================================================
// 08. CONTROL DIAGNOSTICS
// ============================================================================

static void publishDiagnostics(
    ControlCtx &x
) {

  Controller &c = *x.c;

  const MotorOutput output =
      getMotorOutput();

  c.d.execMaxUs = x.execMaxUs;

  c.d.jitterMaxUs = x.jitterMaxUs;

  c.d.overruns = x.overruns;

  c.d.timingFaults = x.timingFaults;

  c.d.telemDropped = x.dropped;

  // Hardware timer diagnostics.

  c.d.controlIntervalUs = x.intervalUs;

  c.d.controlExecUs = x.execUs;

  c.d.controlJitterUs = x.jitterUs;

  c.d.timerMissedTicks = x.timerMissedTicks;

  c.d.timerTimeouts = x.timerTimeouts;

  c.d.timingStable = x.timingStable;

  c.d.controlHzActual = x.controlHzActual;

  // ADC diagnostics.

  c.d.adcDataOK = x.adcReading.valid;

  c.d.adcFresh = x.adcReading.fresh;

  c.d.adcOverflow = x.adcReading.overflow;

  c.d.adcAgeUs = x.adcReading.ageUs;

  c.d.adcTotalSamples =
      x.adcReading.totalSamples;

  c.d.adcOverflows =
      x.adcReading.overflowCount;

  c.d.adcReadErrors =
      x.adcReading.readErrors;

  // Motor diagnostics.

  c.d.pwmCommand = x.pwmCommand;

  c.d.pwmApplied = output.applied;

  c.d.pwmHardware = output.hardware;

  c.d.pwmDutyPct = output.dutyPct;

  c.d.motorOn = output.enabled;

  c.d.pwm = int(lroundf(output.applied));

  x.pwmApplied = output.applied;

  x.pwmHardware = output.hardware;
}

// ============================================================================
// 09. INITIALIZATION CORE 1
// ============================================================================

void controlInit(ControlCtx &x) {

  static Controller controller;

  x.c = &controller;

  // Motor OFF selama startup.

  motorCoast();

  BootInfo boot = {};

  // Core 1 menunggu sampai:
  // 1. Core 0 membaca seluruh data NVS.
  // 2. OLED selesai diinisialisasi.
  // 3. Loading screen Kelompok C1 selesai.
  //
  // Selama menunggu bootQueue,
  // ADC DMA dan GPTimer belum berjalan.

  xQueueReceive(
      bootQueue,
      &boot,
      portMAX_DELAY
  );

  x.c->init(boot);

  // ADC DMA dimiliki Core 1.

  if (!setupADC() || !startADC()) {

    x.c->d.status = "ADC INIT FAIL";

    x.c->d.reason = "MOTOR OFF";

    x.c->d.motorOn = false;

    x.c->d.adcDataOK = false;

    motorCoast();

    xQueueOverwrite(
        telemetry,
        &x.c->d
    );

    return;
  }

  // GPTimer juga diinisialisasi pada Core 1.

  if (
      !setupControlTimer() ||
      !startControlTimer()
  ) {

    x.c->d.status = "TIMER INIT FAIL";

    x.c->d.reason = "MOTOR OFF";

    x.c->d.timerOK = false;

    motorCoast();

    stopADC();

    xQueueOverwrite(
        telemetry,
        &x.c->d
    );

    return;
  }

  x.timerStarted = true;

  x.prevUs = micros();

  x.nextTelemUs = x.prevUs;

  x.perfWindowStartUs = x.prevUs;

  x.lastTimerSequence = 0;

  resetTimingStability(x);
}

// ============================================================================
// 10. TIMER TIMEOUT PROTECTION
// ============================================================================

static void handleTimerTimeout(
    ControlCtx &x
) {

  Controller &c = *x.c;

  ++x.timerTimeouts;

  ++x.timingFaults;

  resetTimingStability(x);

  // Jangan mempertahankan PWM terakhir
  // apabila trigger timer hilang.

  motorCoast();

  if (
      xSemaphoreTake(
          flashLock,
          0
      ) != pdTRUE
  ) {

    return;
  }

  c.nowMs = millis();

  if (
      c.motionPage() ||
      c.d.page == SETTLING
  ) {

    c.fail(
        "TIMER TIMEOUT",
        true
    );
  }

  c.brakeUntil = 0;

  c.d.pwm = 0;

  c.d.motorOn = false;

  c.d.timerOK = false;

  c.d.ready = false;

  c.readyTracking = false;

  c.d.status = "TIMER TIMEOUT";

  c.d.reason = "WAIT TIMER";

  c.d.thetaOK = false;

  c.d.rawOK = false;

  x.adcReading.valid = false;

  x.adcReading.fresh = false;

  x.adcReading.ageUs = UINT32_MAX;

  x.pwmCommand = 0;

  x.controlHzActual = 0;

  x.blocked = true;

  x.startPending = false;

  x.stopPending = false;

  xQueueReset(commands);

  publishDiagnostics(x);

  xQueueOverwrite(
      telemetry,
      &c.d
  );

  xSemaphoreGive(flashLock);
}

// ============================================================================
// 11. CONTROL CYCLE
// ============================================================================

void controlStep(ControlCtx &x) {

  Controller &c = *x.c;

  if (!x.timerStarted) {

    motorCoast();

    vTaskDelay(
        pdMS_TO_TICKS(100)
    );

    return;
  }

  // --------------------------------------------------------------------------
  // WAIT HARDWARE TIMER
  // --------------------------------------------------------------------------

  if (
      xSemaphoreTake(
          controlTickSemaphore,
          pdMS_TO_TICKS(
              CONTROL_WAKE_TIMEOUT_MS
          )
      ) != pdTRUE
  ) {

    handleTimerTimeout(x);

    return;
  }

  TimerSnapshot trigger =
      getTimerSnapshot();

  uint32_t elapsedTicks =
      trigger.sequence -
      x.lastTimerSequence;

  // Jangan melakukan catch-up PID
  // berturut-turut.

  if (elapsedTicks == 0)
    return;

  x.lastTimerSequence =
      trigger.sequence;

  if (elapsedTicks > 1) {

    x.timerMissedTicks +=
        elapsedTicks - 1;
  }

  uint32_t now = micros();

  uint32_t ms = millis();

  uint32_t interval =
      now - x.prevUs;

  x.prevUs = now;

  float dt =
      interval * 1e-6f;

  x.intervalUs = interval;

  x.jitterUs =
      interval > SAMPLE_US
      ? interval - SAMPLE_US
      : SAMPLE_US - interval;

  if (x.jitterUs > x.jitterMaxUs)
    x.jitterMaxUs = x.jitterUs;

  // --------------------------------------------------------------------------
  // FLASH INTERLOCK
  // --------------------------------------------------------------------------

  if (
      xSemaphoreTake(
          flashLock,
          0
      ) != pdTRUE
  ) {

    resetTimingStability(x);

    x.startPending = false;

    x.stopPending = false;

    x.blocked = true;

    return;
  }

  // --------------------------------------------------------------------------
  // RECOVERY AFTER NVS WRITE
  // --------------------------------------------------------------------------

  static uint32_t lastFlashEpoch = 0;

  bool adcRestarted = false;

  if (lastFlashEpoch != flashEpoch) {

    lastFlashEpoch = flashEpoch;

    motorCoast();

    adcRestarted = true;

    bool ok = resetADCBuffer();

    if (ok && !adcRunning())
      ok = startADC();

    if (!ok)
      c.d.status = "ADC RESET FAIL";

    resetTimingStability(x);

    c.est.reset(ms);

    c.posPrevOK = false;

    c.readyTracking = false;

    c.d.ready = false;

    x.startPending = false;

    x.stopPending = false;

    x.blocked = true;

    xQueueReset(commands);
  }

  // --------------------------------------------------------------------------
  // BUTTON AND SERIAL STOP
  // --------------------------------------------------------------------------

  bool startRaw =
      digitalRead(BTN_START) == LOW;

  bool stopRaw =
      digitalRead(BTN_STOP) == LOW;

  bool serialStop =
      ulTaskNotifyTake(
          pdTRUE,
          0
      ) > 0;

  if (
      (stopRaw || serialStop) &&
      c.motionPage()
  ) {

    if (!motorDrive(0)) {

      c.nowMs = ms;

      c.fail("PWM BRAKE FAIL");

      motorCoast();
    }
  }

  x.startBtn.update(startRaw, ms);

  x.stopBtn.update(stopRaw, ms);

  if (
      !x.armed &&
      !startRaw &&
      !stopRaw &&
      !x.startBtn.down &&
      !x.stopBtn.down &&
      ms >= DEBOUNCE_MS
  ) {

    x.armed = true;
  }

  char cmd = 0;

  xQueueReceive(
      commands,
      &cmd,
      0
  );

  const Page before = c.d.page;

  // --------------------------------------------------------------------------
  // PID TUNING GESTURES
  // --------------------------------------------------------------------------

  if (pidPage(before)) {

    cmd =
        before == PID_TUNE
        ? pidButtons(
            x,
            startRaw,
            stopRaw,
            serialStop,
            ms
          )
        : 0;

    x.startPending = false;

    x.stopPending = false;

    xQueueReset(commands);

  } else if (

      serialStop ||

      (
          stopRaw &&
          c.d.page != MENU &&
          !x.blocked
      ) ||

      (
          stopRaw &&
          startRaw &&
          !x.blocked
      )

  ) {

    cmd = 'S';

    x.blocked = true;

    x.startPending = false;

    x.stopPending = false;

    xQueueReset(commands);

  } else if (x.blocked) {

    if (cmd != 'S')
      cmd = 0;

    x.startPending = false;

    x.stopPending = false;

    if (
        !startRaw &&
        !stopRaw &&
        !x.startBtn.down &&
        !x.stopBtn.down
    ) {

      x.blocked = false;
    }

  } else if (x.armed) {

    if (
        x.startBtn.pressed &&
        !stopRaw &&
        !x.stopBtn.down
    ) {

      x.startPending = true;
    }

    if (
        x.stopBtn.pressed &&
        c.d.page == MENU &&
        !startRaw &&
        !x.startBtn.down
    ) {

      x.stopPending = true;
    }

    if (
        x.stopBtn.released &&
        x.stopPending
    ) {

      x.stopPending = false;

      cmd = 'N';
    }

    if (
        x.startBtn.released &&
        x.startPending
    ) {

      x.startPending = false;

      if (
          !stopRaw &&
          !x.stopBtn.down
      ) {

        cmd = 'A';
      }
    }

    if (
        stopRaw ||
        x.stopBtn.down
    ) {

      x.startPending = false;

      if (cmd != 'S')
        cmd = 0;
    }

  } else if (cmd != 'S') {

    cmd = 0;
  }

  // --------------------------------------------------------------------------
  // ADC DMA ACQUISITION
  // --------------------------------------------------------------------------

  x.adcReading =
      readADCContinuous();

  if (x.adcReading.valid) {

    x.adcInvalidCycles = 0;

    x.adcStaleCycles = 0;

  } else {

    ++x.adcInvalidCycles;

    if (!x.adcReading.fresh)
      ++x.adcStaleCycles;
  }

  // Reset ADC hanya ketika motor OFF.

  if (
      (
          x.adcReading.overflow ||
          !adcRunning() ||
          x.adcInvalidCycles >= 4
      ) &&
      !c.motorActive(ms) &&
      !getMotorOutput().enabled &&
      !adcRestarted
  ) {

    adcRestarted = true;

    bool ok = resetADCBuffer();

    if (ok && !adcRunning())
      ok = startADC();

    if (!ok)
      c.d.status = "ADC RECOVERY FAIL";

    x.adcInvalidCycles = 0;

    x.adcReading.valid = false;

    x.adcReading.fresh = false;

    resetTimingStability(x);

    c.est.reset(ms);

    c.readyTracking = false;
  }

  // --------------------------------------------------------------------------
  // BUILD CONTROLLER SAMPLE
  // --------------------------------------------------------------------------

  Sample s = {};

  s.adc =
      x.adcReading.valid
      ? x.adcReading.value
      : -1;

  s.encOK =
      encoder != nullptr &&
      pcnt_unit_get_count(
          encoder,
          &s.count
      ) == ESP_OK;

  s.dt = dt;

  s.ms = ms;

  s.us = now;

  s.adcDataOK = x.adcReading.valid;

  s.adcFresh = x.adcReading.fresh;

  s.adcOverflow = x.adcReading.overflow;

  s.adcAgeUs = x.adcReading.ageUs;

  s.missedTicks = x.timerMissedTicks;

  s.limitL =
      LIMIT_L >= 0 &&
      digitalRead(LIMIT_L) == LOW;

  s.limitR =
      LIMIT_R >= 0 &&
      digitalRead(LIMIT_R) == LOW;

  // --------------------------------------------------------------------------
  // TIMING VALIDATION
  // --------------------------------------------------------------------------

  bool intervalOK =
      dt >= DT_MIN &&
      dt <= DT_MAX;

  bool alarmOK =
      elapsedTicks == 1 &&
      uint32_t(
          now - trigger.timestampUs
      ) < CONTROL_DEADLINE_US;

  s.timerOK = alarmOK;

  s.timingOK =
      intervalOK &&
      alarmOK &&
      !adcRestarted;

  if (!intervalOK || !alarmOK)
    ++x.timingFaults;

  updateTimingStability(
      x,
      s.timingOK &&
      s.adcDataOK &&
      s.encOK,
      ms
  );

  s.timingStable = x.timingStable;

  c.d.timerOK = s.timerOK;

  // --------------------------------------------------------------------------
  // PARAMETER UPDATE INTERLOCK
  // --------------------------------------------------------------------------

  Params np;

  bool guard =
      xSemaphoreTake(
          paramGuard,
          0
      ) == pdTRUE;

  if (guard) {

    if (
        xQueueReceive(
            paramQueue,
            &np,
            0
        ) == pdTRUE
    ) {

      c.setParams(np);
    }

  } else if (

      cmd == 'P' ||

      (
          cmd == 'A' &&
          c.d.page == MENU &&
          c.d.menu == MODE_PID
      )

  ) {

    cmd = 0;

    c.d.status = "PARAM BUSY - RETRY";
  }

  // --------------------------------------------------------------------------
  // PID SAVE RESULT
  // --------------------------------------------------------------------------

  PidTuneResult pidResult = {};

  if (
      xQueueReceive(
          pidSaveResultQueue,
          &pidResult,
          0
      ) == pdTRUE &&
      c.d.page == PID_SAVING
  ) {

    if (
        pidResult.ok &&
        paramsValid(pidResult.params)
    ) {

      c.setParams(pidResult.params);

      c.d.pidKp = c.P.kp;

      c.d.pidKi = c.P.ki;

      c.d.pidKd = c.P.kd;

      c.d.page = MENU;

      c.d.menu = MODE_PID;

      c.d.status = "PID SAVED";

    } else {

      c.d.page = PID_TUNE;

      c.d.status = "PID SAVE FAIL";
    }

    cmd = 0;

    x.pidGesture = PID_GESTURE_RELEASE;

    x.blocked = true;

    xQueueReset(commands);
  }

  // --------------------------------------------------------------------------
  // CALIBRATION SAVE RESULT
  // --------------------------------------------------------------------------

  StorageResult result = {};

  if (
      xQueueReceive(
          saveResultQueue,
          &result,
          0
      ) == pdTRUE
  ) {

    c.saved(result);

    cmd = 0;
  }

  // --------------------------------------------------------------------------
  // HARDWARE SAFETY BEFORE CONTROLLER
  // --------------------------------------------------------------------------

  c.nowMs = ms;

  if (
      c.motionPage() &&
      !s.adcDataOK
  ) {

    c.fail(
        s.adcOverflow
        ? "ADC DMA OVERFLOW"
        : "ADC DATA INVALID"
    );

    cmd = 0;

    x.blocked = true;

    xQueueReset(commands);
  }

  // START yang menyebabkan gerakan
  // harus menunggu timing stabil.

  const char *startBlocked = nullptr;

  if (
      cmd == 'A' &&
      (
          c.d.page == CONFIRM ||
          c.d.page == LIVE
      )
  ) {

    if (!s.timingStable) {

      startBlocked =
          !s.adcDataOK
          ? "WAIT ADC DMA"
          : "WAIT TIMING";

      cmd = 0;

    } else if (!s.encOK) {

      startBlocked = "ENC ERROR";

      cmd = 0;
    }
  }

  // Jangan merekam data kalibrasi
  // dari ADC yang tidak valid.

  if (
      cmd == 'A' &&
      c.d.page == CAL_ANGLE &&
      !s.adcDataOK
  ) {

    cmd = 0;

    startBlocked = "WAIT ADC DMA";
  }

  // --------------------------------------------------------------------------
  // EXECUTE CONTROLLER
  // --------------------------------------------------------------------------

  c.tick(s, cmd);

  if (startBlocked) {

    c.d.status = startBlocked;

    c.d.reason = startBlocked;

    c.d.ready = false;
  }

  if (c.motionPage()) {

    if (!s.adcDataOK) {

      c.fail("ADC DATA INVALID");

    } else if (!s.timingOK) {

      c.fail("TIMING FAULT");

    } else if (!s.timingStable) {

      c.fail("TIMING NOT STABLE");

    } else if (!s.encOK) {

      c.fail("ENC ERROR", true);
    }
  }

  // --------------------------------------------------------------------------
  // PID SAVE REQUEST
  // --------------------------------------------------------------------------

  if (
      before != PID_SAVING &&
      c.d.page == PID_SAVING
  ) {

    Params candidate = c.P;

    candidate.kp = c.d.pidKp;

    candidate.ki = c.d.pidKi;

    candidate.kd = c.d.pidKd;

    if (
        !paramsValid(candidate) ||

        xQueueSend(
            pidSaveQueue,
            &candidate,
            0
        ) != pdTRUE
    ) {

      c.d.page = PID_TUNE;

      c.d.status = "PID SAVE FAIL";
    }
  }

  if (
      before != c.d.page &&
      (
          pidPage(before) ||
          pidPage(c.d.page)
      )
  ) {

    x.pidGesture = PID_GESTURE_RELEASE;

    x.startPending = false;

    x.stopPending = false;

    x.blocked = true;

    xQueueReset(commands);
  }

  // --------------------------------------------------------------------------
  // CALIBRATION SAVE REQUEST
  // --------------------------------------------------------------------------

  if (c.saveRequested) {

    c.saveRequested = false;

    if (
        xQueueSend(
            saveQueue,
            &c.d.draft,
            0
        ) != pdTRUE
    ) {

      c.d.page = MENU;

      c.d.status = "SAVE QUEUE ERROR";
    }
  }

  // --------------------------------------------------------------------------
  // IMMEDIATE STOP CHECK
  // --------------------------------------------------------------------------

  bool stopHeld =

      stopRaw ||

      serialStop ||

      digitalRead(BTN_STOP) == LOW ||

      ulTaskNotifyTake(
          pdTRUE,
          0
      ) > 0;

  if (
      stopHeld &&
      c.motionPage()
  ) {

    c.stop();
  }

  // --------------------------------------------------------------------------
  // DEADLINE CHECK BEFORE PWM
  // --------------------------------------------------------------------------

  bool deadlineMissed =

      uint32_t(
          micros() -
          trigger.timestampUs
      ) >= CONTROL_DEADLINE_US ||

      getTimerSnapshot().sequence !=
      trigger.sequence;

  if (deadlineMissed) {

    ++x.overruns;

    resetTimingStability(x);

    if (c.motionPage())
      c.fail("CONTROL DEADLINE");

    c.d.ready = false;
  }

  // --------------------------------------------------------------------------
  // MOTOR OUTPUT
  // --------------------------------------------------------------------------

  x.pwmCommand =
      c.preciseValid
      ? c.precisePwm
      : float(c.d.pwm);

  bool active =
      c.motorActive(ms);

  if (!active) {

    c.d.pwm = 0;

    motorCoast();

  } else if (

      stopHeld ||

      deadlineMissed ||

      !c.motionPage()

  ) {

    c.d.pwm = 0;

    if (!motorDrive(0)) {

      c.fail("PWM BRAKE FAIL");

      motorCoast();
    }

  } else {

    // Minimum PWM dan proteksi arah
    // ditangani controller.cpp.

    if (!motorDrive(x.pwmCommand)) {

      c.fail("PWM OUTPUT FAIL");

      motorCoast();
    }
  }

  // --------------------------------------------------------------------------
  // DEADLINE CHECK AFTER PWM
  // --------------------------------------------------------------------------

  bool lateAfterOutput =

      uint32_t(
          micros() -
          trigger.timestampUs
      ) >= CONTROL_DEADLINE_US ||

      getTimerSnapshot().sequence !=
      trigger.sequence;

  if (
      lateAfterOutput &&
      !deadlineMissed
  ) {

    ++x.overruns;

    resetTimingStability(x);

    if (c.motionPage()) {

      c.fail("OUTPUT DEADLINE");

      if (!motorDrive(0))
        motorCoast();
    }

    c.d.ready = false;
  }

  // --------------------------------------------------------------------------
  // CONTROL FREQUENCY MEASUREMENT
  // --------------------------------------------------------------------------

  ++x.perfWindowCycles;

  uint32_t perfElapsed =
      now - x.perfWindowStartUs;

  if (perfElapsed >= 1000000u) {

    x.controlHzActual =

        float(x.perfWindowCycles) *
        1000000.0f /
        float(perfElapsed);

    x.perfWindowStartUs = now;

    x.perfWindowCycles = 0;
  }

  x.execUs =
      micros() - now;

  if (x.execUs > x.execMaxUs)
    x.execMaxUs = x.execUs;

  publishDiagnostics(x);

  // --------------------------------------------------------------------------
  // SERIAL TELEMETRY - 200 HZ
  // --------------------------------------------------------------------------

  if (
      telemQueue &&
      int32_t(
          now - x.nextTelemUs
      ) >= 0
  ) {

    uint32_t behind =
        now - x.nextTelemUs;

    x.nextTelemUs +=

        (
            behind / TELEM_US + 1u
        ) * TELEM_US;

    TelemRow r = {};

    r.seq = x.seq;

    r.us = now;

    r.page = c.d.page;

    r.menu = c.d.menu;

    r.phase = c.d.swPhase;

    r.flags =

        (c.d.thetaOK ? F_THETA : 0) |

        (c.d.rawOK ? F_RAW : 0) |

        (c.d.referenced ? F_REF : 0) |

        (s.encOK ? F_ENC : 0) |

        (
            s.timingOK &&
            !deadlineMissed &&
            !lateAfterOutput
            ? F_TIME
            : 0
        ) |

        (c.d.calibrated ? F_CAL : 0) |

        (c.d.trackOK ? F_TRACK : 0) |

        (c.d.motorOn ? F_MOTOR : 0);

    r.adc = s.adc;

    r.count = s.count;

    r.pwm = c.d.pwm;

    r.exc = c.d.exc;

    r.theta =
        c.d.thetaOK
        ? c.d.theta
        : NAN;

    r.omega = c.d.omega;

    r.raw =
        c.d.rawOK
        ? c.d.rawTheta
        : NAN;

    r.pos = c.d.pos;

    r.vel = c.d.vel;

    r.u = c.d.rawPWM;

    r.target = c.d.angleTarget;

    r.energy = c.d.energy;

    r.dtMs = c.d.dtMs;

    if (
        xQueueSend(
            telemQueue,
            &r,
            0
        ) != pdTRUE
    ) {

      ++x.dropped;
    }

    ++x.seq;
  }

  // --------------------------------------------------------------------------
  // FINAL PERFORMANCE DIAGNOSTICS
  // --------------------------------------------------------------------------

  x.execUs = micros() - now;

  if (x.execUs > x.execMaxUs)
    x.execMaxUs = x.execUs;

  // Cek overhead telemetri.

  if (
      !deadlineMissed &&
      !lateAfterOutput &&
      (
          uint32_t(
              micros() -
              trigger.timestampUs
          ) >= CONTROL_DEADLINE_US ||

          getTimerSnapshot().sequence !=
          trigger.sequence
      )
  ) {

    ++x.overruns;

    resetTimingStability(x);

    if (c.motionPage()) {

      c.fail("TELEMETRY DEADLINE");

      if (!motorDrive(0))
        motorCoast();
    }
  }

  publishDiagnostics(x);

  xQueueOverwrite(
      telemetry,
      &c.d
  );

  if (guard)
    xSemaphoreGive(paramGuard);

  xSemaphoreGive(flashLock);

  // Siklus berikutnya menunggu GPTimer.
}

// ============================================================================
// 12. CONTROL TASK ENTRY - CORE 1
// ============================================================================

void controlTask(void *) {

  static ControlCtx x;

  controlInit(x);

  for (;;) {

    controlStep(x);
  }
}

// ============================================================================
// 13. CORE 0 - PARAMETER AND SERIAL INTERFACE
// ============================================================================

void printParams(const Params &p) {

  char b[640];

  int n = snprintf(
      b,
      sizeof(b),
      "P"
  );

  for (
      int i = 0;
      i < PTAB_N &&
      n < int(sizeof(b)) - 24;
      ++i
  ) {

    n += snprintf(

        b + n,

        sizeof(b) - n,

        ",%s=%.4g",

        PTAB[i].name,

        double(
            p.*(PTAB[i].field)
        )
    );
  }

  Serial.println(b);
}

void printHelp() {

  Serial.println(
      "I,A=START N=NEXT S=STOP"
  );

  Serial.println(
      "I,GO BAL|SWING|TRACK|TRACKM|CAL|PID|MENU"
  );

  Serial.println(
      "I,SET <NAMA> <NILAI> | GET | SAVE | DEFAULT"
  );

  Serial.println(
      "I,ZERO | TRIM | SPAN | SPAN HAPUS | HELP"
  );

  Serial.println(
      "I,D,seq,t_us,page,menu,phase,flags,adc,count,"
      "theta_deg,omega_dps,raw_deg,pos_pct,vel_pcts,"
      "pwm,u,target_deg,energy,dt_ms,exc"
  );
}

void sendCommand(char c) {

  if (commands) {

    xQueueSend(
        commands,
        &c,
        0
    );
  }
}

// ============================================================================
// 14. SAFE NVS WRITE
// ============================================================================

static bool beginIdleWrite(
    bool calibration = false,
    bool pid = false
) {

  if (
      xSemaphoreTake(
          flashLock,
          0
      ) != pdTRUE
  ) {

    return false;
  }

  Data d = {};

  bool ok =

      xQueuePeek(
          telemetry,
          &d,
          0
      ) == pdTRUE &&

      !d.motorOn &&

      (
          pid

          ? d.page == PID_SAVING

          : calibration

            ? d.page == SAVING

            : (
                d.page == MENU ||
                d.page == LIVE ||
                d.page == CONFIRM ||
                d.page == TRACKM
              )
      );

  if (!ok)
    xSemaphoreGive(flashLock);

  return ok;
}

static void endIdleWrite() {

  // Core 1 akan reset buffer ADC
  // setelah operasi flash selesai.

  ++flashEpoch;

  xSemaphoreGive(flashLock);
}

// ============================================================================
// 15. SAFE PARAMETER PUBLICATION
// ============================================================================

static bool publishParams(
    MonitorCtx &m,
    const Params &np,
    bool requireIdle = false
) {

  if (!paramsValid(np))
    return false;

  if (
      xSemaphoreTake(
          paramGuard,
          0
      ) != pdTRUE
  ) {

    return false;
  }

  Data latest = {};

  bool ok =

      xQueuePeek(
          telemetry,
          &latest,
          0
      ) == pdTRUE &&

      !pidPage(latest.page);

  if (requireIdle) {

    ok =

        ok &&

        !latest.motorOn &&

        (
            latest.page == MENU ||
            latest.page == LIVE ||
            latest.page == CONFIRM
        );
  }

  if (ok) {

    ok =

        xQueueOverwrite(
            paramQueue,
            &np
        ) == pdTRUE;

    if (ok)
      m.params = np;
  }

  xSemaphoreGive(paramGuard);

  return ok;
}

// ============================================================================
// 16. SERIAL COMMAND HANDLER
// ============================================================================

void handleLine(
    MonitorCtx &m,
    char *line
) {

  while (*line == ' ')
    ++line;

  for (char *p = line; *p; ++p) {

    if (*p >= 'a' && *p <= 'z')
      *p -= 32;
  }

  char *tok =
      strtok(line, " \t");

  if (!tok)
    return;

  // --------------------------------------------------------------------------
  // STOP
  // --------------------------------------------------------------------------

  if (
      !strcmp(tok, "S") ||
      !strcmp(tok, "STOP")
  ) {

    if (controlHandle) {

      xQueueReset(commands);

      xTaskNotifyGive(controlHandle);
    }

    return;
  }

  // --------------------------------------------------------------------------
  // START / NEXT
  // --------------------------------------------------------------------------

  if (
      !strcmp(tok, "A") ||
      !strcmp(tok, "START")
  ) {

    sendCommand('A');

    return;
  }

  if (
      !strcmp(tok, "N") ||
      !strcmp(tok, "NEXT")
  ) {

    sendCommand('N');

    return;
  }

  // --------------------------------------------------------------------------
  // GO MODE
  // --------------------------------------------------------------------------

  if (!strcmp(tok, "GO")) {

    char *w =
        strtok(nullptr, " \t");

    if (!w)
      return;

    if (
        !strcmp(w, "BAL") ||
        !strcmp(w, "BALANCE")
    )
      sendCommand('B');

    else if (!strcmp(w, "SWING"))
      sendCommand('W');

    else if (!strcmp(w, "TRACK"))
      sendCommand('T');

    else if (
        !strcmp(w, "TRACKM") ||
        !strcmp(w, "MANUAL")
    )
      sendCommand('K');

    else if (!strcmp(w, "CAL"))
      sendCommand('C');

    else if (!strcmp(w, "PID"))
      sendCommand('P');

    else if (!strcmp(w, "MENU"))
      sendCommand('M');

    return;
  }

  // --------------------------------------------------------------------------
  // ZERO ANGLE
  // --------------------------------------------------------------------------

  if (!strcmp(tok, "ZERO")) {

    bool idle =

        !m.d.motorOn &&

        (
            m.d.page == MENU ||
            m.d.page == LIVE ||
            m.d.page == CONFIRM
        );

    if (!idle) {

      Serial.println(
          "I,ZERO DITOLAK: STOP MOTOR DULU"
      );

      return;
    }

    if (
        !m.d.adcDataOK ||
        !m.d.thetaOK ||
        fabsf(m.d.theta) > 15.0f
    ) {

      Serial.println(
          "I,ZERO DITOLAK: SUDUT INVALID"
      );

      return;
    }

    if (fabsf(m.d.omega) > 25.0f) {

      Serial.println(
          "I,ZERO DITOLAK: TAHAN PENDULUM DIAM"
      );

      return;
    }

    Params np = m.params;

    np.zoff = fclamp(

        np.zoff + m.d.theta,

        -15.0f,

        15.0f
    );

    if (!paramsValid(np)) {

      Serial.println("I,ZERO GAGAL");

      return;
    }

    if (!publishParams(m, np, true)) {

      Serial.println(
          "I,PARAM BUSY / PID TUNING"
      );

      return;
    }

    Serial.printf(

        "I,ZERO OK: ZOFF=%.2f deg (SAVE)\n",

        double(np.zoff)
    );

    return;
  }

  // --------------------------------------------------------------------------
  // SAVE AUTOMATIC TRIM
  // --------------------------------------------------------------------------

  if (!strcmp(tok, "TRIM")) {

    bool idle =

        !m.d.motorOn &&

        (
            m.d.page == MENU ||
            m.d.page == LIVE ||
            m.d.page == CONFIRM
        );

    if (!idle) {

      Serial.println(
          "I,TRIM DITOLAK: STOP MOTOR DULU"
      );

      return;
    }

    if (fabsf(m.d.trim) < 0.05f) {

      Serial.println(
          "I,TRIM = 0: BALANCE DULU"
      );

      return;
    }

    Params np = m.params;

    np.zoff = fclamp(

        np.zoff + m.d.trim,

        -15.0f,

        15.0f
    );

    if (
        !paramsValid(np) ||
        !publishParams(m, np, true)
    ) {

      Serial.println(
          "I,TRIM GAGAL / PARAM BUSY"
      );

      return;
    }

    Serial.printf(

        "I,TRIM OK: ZOFF=%.2f deg (SAVE)\n",

        double(np.zoff)
    );

    return;
  }

  // --------------------------------------------------------------------------
  // TRACK SPAN
  // --------------------------------------------------------------------------

  if (!strcmp(tok, "SPAN")) {

    char *w =
        strtok(nullptr, " \t");

    if (
        w &&

        (
            !strcmp(w, "HAPUS") ||
            !strcmp(w, "RESET") ||
            !strcmp(w, "0")
        )
    ) {

      sendCommand('X');

      Serial.println(
          "I,PERMINTAAN HAPUS SPAN DIKIRIM"
      );

      return;
    }

    if (m.d.savedSpan > 0) {

      Serial.printf(

          "I,SPAN=%ld count arah=%ld\n",

          long(m.d.savedSpan),

          long(m.d.savedSign)
      );

    } else {

      Serial.println(
          "I,BELUM ADA SPAN: TRACK MANUAL"
      );
    }

    return;
  }

  // --------------------------------------------------------------------------
  // GET PARAMETERS
  // --------------------------------------------------------------------------

  if (!strcmp(tok, "GET")) {

    printParams(m.params);

    return;
  }

  if (
      !strcmp(tok, "HELP") ||
      !strcmp(tok, "?")
  ) {

    printHelp();

    return;
  }

  // --------------------------------------------------------------------------
  // DEFAULT PARAMETERS
  // --------------------------------------------------------------------------

  if (!strcmp(tok, "DEFAULT")) {

    if (
        !publishParams(
            m,
            defaultParams()
        )
    ) {

      Serial.println(
          "I,PARAM BUSY / PID TUNING"
      );

      return;
    }

    Serial.println(
        "I,PARAM DEFAULT (BELUM DISIMPAN)"
    );

    printParams(m.params);

    return;
  }

  // --------------------------------------------------------------------------
  // SAVE PARAMETERS TO NVS
  // --------------------------------------------------------------------------

  if (!strcmp(tok, "SAVE")) {

    bool idle =

        m.d.page == MENU ||

        m.d.page == LIVE ||

        m.d.page == CONFIRM;

    if (!idle || m.d.motorOn) {

      Serial.println(
          "I,SAVE DITOLAK: STOP MOTOR DULU"
      );

      return;
    }

    if (!beginIdleWrite()) {

      Serial.println(
          "I,SAVE BUSY - TRY AGAIN"
      );

      return;
    }

    bool ok =
        saveParams(m.params);

    endIdleWrite();

    Serial.println(

        ok

        ? "I,PARAM SAVED"

        : "I,PARAM SAVE FAIL"
    );

    return;
  }

  // --------------------------------------------------------------------------
  // SET PARAMETER
  // --------------------------------------------------------------------------

  if (!strcmp(tok, "SET")) {

    char *name =
        strtok(nullptr, " \t=");

    char *val =
        strtok(nullptr, " \t=");

    int i =
        name
        ? findParam(name)
        : -1;

    if (i < 0 || !val) {

      Serial.println(
          "I,SET GAGAL: NAMA INVALID"
      );

      return;
    }

    char *end = nullptr;

    float v =
        strtof(val, &end);

    if (

        end == val ||

        *end != '\0' ||

        !isfinite(v) ||

        v < PTAB[i].lo ||

        v > PTAB[i].hi

    ) {

      Serial.printf(

          "I,SET GAGAL: %s harus %.4g..%.4g\n",

          PTAB[i].name,

          double(PTAB[i].lo),

          double(PTAB[i].hi)
      );

      return;
    }

    bool zoff =
        !strcasecmp(
            PTAB[i].name,
            "ZOFF"
        );

    if (zoff && m.d.motorOn) {

      Serial.println(
          "I,ZOFF HANYA SAAT MOTOR OFF"
      );

      return;
    }

    Params np = m.params;

    np.*(PTAB[i].field) = v;

    if (!paramsValid(np)) {

      Serial.println(
          "I,SET GAGAL: KOMBINASI INVALID"
      );

      return;
    }

    if (!publishParams(m, np, zoff)) {

      Serial.println(
          "I,PARAM BUSY / PID TUNING"
      );

      return;
    }

    printParams(m.params);

    return;
  }

  Serial.println(
      "I,PERINTAH TIDAK DIKENAL (HELP)"
  );
}

// ============================================================================
// 17. STATUS TELEMETRY
// ============================================================================

void printStatus(const Data &d) {

  char out[192];

  int len = snprintf(

      out,

      sizeof(out),

      "S,%u,%u,%d,%d,%d,%d,%d,%d,"
      "%.0f,%.1f,%.1f,%.1f,%s,%s,%s\n",

      unsigned(d.page),

      unsigned(d.menu),

      int(d.calibrated),

      int(d.trackOK),

      int(d.ready),

      int(d.mapOK),

      int(d.swingMapOK),

      int(d.bottomVisible),

      double(d.span),

      double(TRACK_MM),

      double(d.edgeLo),

      double(d.edgeHi),

      d.status ? d.status : "-",

      d.reason ? d.reason : "-",

      d.mapWhy ? d.mapWhy : "-"
  );

  if (len > 0) {

    Serial.write(

        reinterpret_cast<const uint8_t *>(out),

        size_t(

            len < int(sizeof(out))

            ? len

            : int(sizeof(out)) - 1
        )
    );
  }
}

// ============================================================================
// 18. V9 PERFORMANCE MONITOR
// ============================================================================

static void printPerformance(
    const Data &d
) {

  // Format PERF lama dipertahankan.

  Serial.printf(

      "I,PERF target=%luus dt=%.3fms "
      "execMax=%luus jitterMax=%luus "
      "overruns=%lu timingFaults=%lu "
      "drop=%lu heap=%lu\n",

      (unsigned long)SAMPLE_US,

      double(d.dtMs),

      (unsigned long)d.execMaxUs,

      (unsigned long)d.jitterMaxUs,

      (unsigned long)d.overruns,

      (unsigned long)d.timingFaults,

      (unsigned long)d.telemDropped,

      (unsigned long)ESP.getFreeHeap()
  );

  // Hardware timer diagnostics.

  Serial.printf(

      "I,V9 hz=%.1f interval=%luus "
      "exec=%luus jitter=%luus "
      "timer=%d stable=%d "
      "missed=%lu timeout=%lu\n",

      double(d.controlHzActual),

      (unsigned long)d.controlIntervalUs,

      (unsigned long)d.controlExecUs,

      (unsigned long)d.controlJitterUs,

      int(d.timerOK),

      int(d.timingStable),

      (unsigned long)d.timerMissedTicks,

      (unsigned long)d.timerTimeouts
  );

  // ADC diagnostics.

  Serial.printf(

      "I,ADC valid=%d fresh=%d "
      "age=%luus samples=%lu "
      "overflow=%lu errors=%lu\n",

      int(d.adcDataOK),

      int(d.adcFresh),

      (unsigned long)d.adcAgeUs,

      (unsigned long)d.adcTotalSamples,

      (unsigned long)d.adcOverflows,

      (unsigned long)d.adcReadErrors
  );

  // PWM diagnostics.

  Serial.printf(

      "I,PWM cmd=%.2f applied=%.2f "
      "hw=%d duty=%.2f%% EN=%d\n",

      double(d.pwmCommand),

      double(d.pwmApplied),

      d.pwmHardware,

      double(d.pwmDutyPct),

      int(d.motorOn)
  );
}

// ============================================================================
// 19. MONITOR INITIALIZATION - CORE 0
//
// REVISI STARTUP LOADING SCREEN
// ============================================================================

void monitorInit(MonitorCtx &m) {

  paramGuard =
      xSemaphoreCreateMutex();

  if (!paramGuard) {

    Serial.println(
        "I,PARAM MUTEX FAIL - MOTOR OFF"
    );

    for (;;) {

      vTaskDelay(
          pdMS_TO_TICKS(1000)
      );
    }
  }

  // --------------------------------------------------------------------------
  // STEP 1: LOAD NVS
  // --------------------------------------------------------------------------

  BootInfo boot = {};

  bool migrated = false;

  boot.calOK =
      loadAngleCal(
          boot.cal,
          migrated
      );

  boot.params =
      defaultParams();

  boot.paramsNVS =
      loadParams(
          boot.params
      );

  bool spanOK =
      loadSpan(
          boot.span,
          boot.spanSign
      );

  m.nvsSpan = boot.span;

  m.nvsSign = boot.spanSign;

  m.params = boot.params;

  m.d = {};

  m.d.status = "INIT";

  m.d.reason = "INIT";

  // --------------------------------------------------------------------------
  // STEP 2: OLED INITIALIZATION
  // --------------------------------------------------------------------------

  Wire.begin(
      SDA_PIN,
      SCL_PIN
  );

  oled.setI2CAddress(
      0x3C << 1
  );

  oled.setBusClock(
      400000
  );

  oled.begin();

  oled.setPowerSave(0);

  oled.clearBuffer();

  oled.sendBuffer();

  // --------------------------------------------------------------------------
  // STEP 3: STARTUP LOADING SCREEN
  // --------------------------------------------------------------------------
  //
  // Menampilkan:
  // - Logo ITS
  // - Logo DTEO
  // - Tulisan Kelompok C1
  // - Animasi progress bar
  //
  // Core 1 masih menunggu bootQueue.
  // Motor OFF, ADC DMA dan GPTimer
  // belum dijalankan.
  // --------------------------------------------------------------------------

  Serial.println(
      "I,SPLASH SCREEN START"
  );

  showSplashScreen();

  Serial.println(
      "I,SPLASH SCREEN COMPLETE"
  );

  // --------------------------------------------------------------------------
  // STEP 4: SEND BOOT DATA TO CORE 1
  // --------------------------------------------------------------------------
  //
  // Controller baru mulai setelah
  // loading screen selesai.
  // --------------------------------------------------------------------------

  xQueueSend(
      bootQueue,
      &boot,
      portMAX_DELAY
  );

  // --------------------------------------------------------------------------
  // STEP 5: NVS DIAGNOSTICS
  // --------------------------------------------------------------------------

  Serial.println(

      boot.calOK

      ? (
          migrated
          ? "I,KALIBRASI V1 DIMIGRASI"
          : "I,KALIBRASI DIMUAT"
        )

      : "I,BELUM ADA KALIBRASI"
  );

  Serial.println(

      boot.paramsNVS

      ? "I,PARAMETER DIMUAT DARI NVS"

      : "I,PARAMETER DEFAULT"
  );

  if (spanOK) {

    Serial.printf(

        "I,SPAN TERSIMPAN=%ld count\n",

        long(boot.span)
    );

    Serial.println(
        "I,REFERENSI ULANG DARI UJUNG KANAN"
    );

  } else {

    Serial.println(
        "I,BELUM ADA SPAN: TRACK MANUAL"
    );
  }

  // --------------------------------------------------------------------------
  // STEP 6: SERIAL INTERFACE
  // --------------------------------------------------------------------------

  printHelp();

  printParams(m.params);
}

// ============================================================================
// 20. MONITOR CYCLE - CORE 0
// ============================================================================

void monitorStep(MonitorCtx &m) {

  // --------------------------------------------------------------------------
  // PID SAVE REQUEST
  // --------------------------------------------------------------------------

  Params pidRequest = {};

  if (

      xQueuePeek(
          pidSaveQueue,
          &pidRequest,
          0
      ) == pdTRUE &&

      beginIdleWrite(false, true)

  ) {

    xQueueReceive(
        pidSaveQueue,
        &pidRequest,
        0
    );

    PidTuneResult result = {};

    result.params = pidRequest;

    result.ok =

        paramsValid(pidRequest) &&

        saveParams(pidRequest);

    if (result.ok)
      m.params = pidRequest;

    xQueueOverwrite(
        pidSaveResultQueue,
        &result
    );

    endIdleWrite();

    Serial.println(

        result.ok

        ? "I,PID SAVED TO NVS"

        : "I,PID SAVE FAIL - OLD PID KEPT"
    );

    if (result.ok)
      printParams(m.params);
  }

  // --------------------------------------------------------------------------
  // CALIBRATION SAVE REQUEST
  // --------------------------------------------------------------------------

  AngleCal request = {};

  if (

      xQueuePeek(
          saveQueue,
          &request,
          0
      ) == pdTRUE &&

      beginIdleWrite(true)

  ) {

    xQueueReceive(
        saveQueue,
        &request,
        0
    );

    StorageResult result =
        saveAngleCal(request);

    xQueueOverwrite(
        saveResultQueue,
        &result
    );

    endIdleWrite();

    Serial.println(

        result.ok

        ? "I,NVS CAL SAVE OK"

        : "I,NVS CAL SAVE FAIL"
    );
  }

  // --------------------------------------------------------------------------
  // READ LATEST CONTROLLER DATA
  // --------------------------------------------------------------------------

  if (

      xQueuePeek(
          telemetry,
          &m.d,
          0
      ) == pdTRUE

  ) {

    m.gotData = true;
  }

  uint32_t ms = millis();

  // --------------------------------------------------------------------------
  // SERIAL COMMAND ACQUISITION
  // --------------------------------------------------------------------------

  for (
      int i = 0;
      i < 128 &&
      Serial.available();
      ++i
  ) {

    char ch =
        char(Serial.read());

    m.lastCharMs = ms;

    if (
        ch == '\n' ||
        ch == '\r'
    ) {

      if (m.lineLen > 0) {

        m.line[m.lineLen] = 0;

        handleLine(m, m.line);

        m.lineLen = 0;
      }

    } else if (

        m.lineLen <
        int(sizeof(m.line)) - 1

    ) {

      m.line[m.lineLen++] = ch;
    }
  }

  // Serial Monitor tanpa newline.

  if (

      m.lineLen == 1 &&

      uint32_t(
          ms - m.lastCharMs
      ) > 40

  ) {

    m.line[1] = 0;

    handleLine(m, m.line);

    m.lineLen = 0;
  }

  // --------------------------------------------------------------------------
  // SERIAL DATA TELEMETRY
  // --------------------------------------------------------------------------

  TelemRow r;

  char out[192];

  for (

      int n = 0;

      n < TELEM_DRAIN &&

      xQueueReceive(
          telemQueue,
          &r,
          0
      ) == pdTRUE;

      ++n

  ) {

    int len = snprintf(

        out,

        sizeof(out),

        "D,%lu,%lu,%u,%u,%u,%u,%d,%d,"
        "%.2f,%.1f,%.2f,%.2f,%.1f,%d,"
        "%.1f,%.2f,%.3f,%.2f,%d\n",

        (unsigned long)r.seq,

        (unsigned long)r.us,

        unsigned(r.page),

        unsigned(r.menu),

        unsigned(r.phase),

        unsigned(r.flags),

        r.adc,

        r.count,

        double(r.theta),

        double(r.omega),

        double(r.raw),

        double(r.pos),

        double(r.vel),

        r.pwm,

        double(r.u),

        double(r.target),

        double(r.energy),

        double(r.dtMs),

        r.exc
    );

    if (len > 0) {

      Serial.write(

          reinterpret_cast<const uint8_t *>(out),

          size_t(

              len < int(sizeof(out))

              ? len

              : int(sizeof(out)) - 1
          )
      );
    }
  }

  // --------------------------------------------------------------------------
  // LATEST DATA
  // --------------------------------------------------------------------------

  if (

      xQueuePeek(
          telemetry,
          &m.d,
          0
      ) == pdTRUE

  ) {

    m.gotData = true;
  }

  const Data &d = m.d;

  if (d.page != MENU) {

    m.lastMenu = -1;

  } else if (
      m.lastMenu != d.menu
  ) {

    m.lastMenu = d.menu;

    m.menuSince = ms;
  }

  // --------------------------------------------------------------------------
  // STATUS AND PERFORMANCE
  // --------------------------------------------------------------------------

  if (

      uint32_t(
          ms - m.lastStatus
      ) >= STATUS_MS

  ) {

    m.lastStatus = ms;

    printStatus(d);
  }

  if (

      m.gotData &&

      uint32_t(
          ms - m.lastPerf
      ) >= PERF_MS

  ) {

    m.lastPerf = ms;

    printPerformance(d);
  }

  // --------------------------------------------------------------------------
  // FAULT MONITOR
  // --------------------------------------------------------------------------

  if (
      d.faultSeq !=
      m.lastFaultSeq
  ) {

    m.lastFaultSeq =
        d.faultSeq;

    Serial.printf(

        "E,%lu,%lu,%s,%u,%u,"
        "%.1f,%.1f,%.1f,%.0f,%.3f,%d,%.3f\n",

        (unsigned long)d.faultSeq,

        (unsigned long)d.faultAtMs,

        d.faultWhy
        ? d.faultWhy
        : "-",

        unsigned(d.fMenu),

        unsigned(d.fPhase),

        double(d.fPos),

        double(d.fVel),

        double(d.fTheta),

        double(d.fOmega),

        double(d.fEnergy),

        d.fPwm,

        double(d.swMaxE)
    );

    if (

        d.faultWhy &&

        !strncmp(
            d.faultWhy,
            "TRACK",
            5
        )

    ) {

      Serial.println(
          "I,TIP: PERIKSA TRACK DAN SPAN"
      );
    }
  }

  // --------------------------------------------------------------------------
  // SWING RETRY MONITOR
  // --------------------------------------------------------------------------

  if (

      d.swAttempts !=
      m.lastAttempts

  ) {

    m.lastAttempts =
        d.swAttempts;

    if (d.swAttempts) {

      Serial.printf(

          "I,SWING COBA LAGI #%u: %s "
          "(pos=%.1f%% sudut=%.1f)\n",

          unsigned(d.swAttempts),

          d.swRetryWhy
          ? d.swRetryWhy
          : "-",

          double(d.rPos),

          double(d.rTheta)
      );
    }
  }

  // --------------------------------------------------------------------------
  // TRACK END MONITOR
  // --------------------------------------------------------------------------

  if (
      d.tEndSeq !=
      m.lastTEndSeq
  ) {

    m.lastTEndSeq =
        d.tEndSeq;

    Serial.printf(

        "I,UJUNG %s: %s count=%d "
        "gerak=%d laju=%.0f\n",

        d.tEndStep == T_LEFT
        ? "KIRI"
        : "KANAN",

        d.tEndWhy
        ? d.tEndWhy
        : "-",

        d.tEndCount,

        d.tEndMoved,

        double(d.tEndCruise)
    );
  }

  // --------------------------------------------------------------------------
  // AUTOMATIC TRIM MONITOR
  // --------------------------------------------------------------------------

  if (

      m.lastPage == BALANCING &&

      d.page != BALANCING &&

      d.page != SWINGING &&

      fabsf(d.trim) >= 0.3f

  ) {

    Serial.printf(

        "I,TRIM OTOMATIS=%+.2f deg "
        "(TRIM lalu SAVE)\n",

        double(d.trim)
    );
  }

  m.lastPage = d.page;

  // --------------------------------------------------------------------------
  // SAVE TRACK SPAN TO NVS
  // --------------------------------------------------------------------------

  if (

      m.gotData &&

      uint32_t(
          ms - m.lastSpanTryMs
      ) >= 1000 &&

      (
          d.savedSpan != m.nvsSpan ||
          d.savedSign != m.nvsSign
      ) &&

      !d.motorOn &&

      (
          d.page == MENU ||
          d.page == LIVE ||
          d.page == CONFIRM ||
          d.page == TRACKM
      )

  ) {

    if (beginIdleWrite()) {

      Data latest = {};

      bool haveData =

          xQueuePeek(
              telemetry,
              &latest,
              0
          ) == pdTRUE;

      m.lastSpanTryMs = ms;

      bool ok = false;

      if (haveData) {

        ok = saveSpan(
            latest.savedSpan,
            latest.savedSign
        );
      }

      endIdleWrite();

      if (ok) {

        m.nvsSpan =
            latest.savedSpan;

        m.nvsSign =
            latest.savedSign;
      }

      if (haveData) {

        if (latest.savedSpan > 0) {

          Serial.printf(

              ok

              ? "I,LEBAR TRACK DISIMPAN: %ld\n"

              : "I,GAGAL SIMPAN TRACK: %ld\n",

              long(latest.savedSpan)
          );

        } else {

          Serial.println(

              ok

              ? "I,SPAN DIHAPUS DARI NVS"

              : "I,GAGAL HAPUS SPAN"
          );
        }
      }
    }
  }

  // --------------------------------------------------------------------------
  // CALIBRATION DIAGNOSTICS
  // --------------------------------------------------------------------------

  if (

      d.calFailSeq !=
      m.lastCalFailSeq

  ) {

    m.lastCalFailSeq =
        d.calFailSeq;

    const AngleCal &a =
        d.draft;

    Serial.printf(

        "I,CAL DITOLAK (langkah %u): %s "
        "| ADC=%d | 0=%ld +30=%ld -30=%ld "
        "+60=%ld -60=%ld\n",

        unsigned(d.step),

        d.calWhy
        ? d.calWhy
        : "-",

        d.adc,

        long(a.adc[0]),

        long(a.adc[1]),

        long(a.adc[2]),

        long(a.adc[3]),

        long(a.adc[4])
    );
  }

  if (

      m.lastStep != d.step ||

      m.lastGeneration !=
      d.active.generation

  ) {

    m.lastStep = d.step;

    m.lastGeneration =
        d.active.generation;

    const AngleCal &a =

        d.page == CAL_ANGLE ||
        d.page == SAVING

        ? d.draft

        : d.active;

    Serial.printf(

        "C,%u,%ld,%ld,%ld,%ld,"
        "%ld,%ld,%ld,%ld,%lu\n",

        unsigned(d.step),

        long(a.adc[0]),

        long(a.adc[1]),

        long(a.adc[2]),

        long(a.adc[3]),

        long(a.adc[4]),

        long(a.adc[5]),

        long(a.adc[6]),

        long(a.adc[7]),

        (unsigned long)a.generation
    );
  }

  // --------------------------------------------------------------------------
  // TRACK REFERENCE MONITOR
  // --------------------------------------------------------------------------

  if (

      m.lastTrackOK !=
      d.trackOK

  ) {

    m.lastTrackOK =
        d.trackOK;

    if (d.trackOK) {

      Serial.printf(

          "T,%d,%d,%.0f,%d,%.4f\n",

          d.trackLeft,

          d.trackRight,

          double(d.span),

          d.trackSign,

          double(

              d.span > 0

              ? TRACK_MM / d.span

              : 0.0f
          )
      );

      if (d.spanUsed) {

        if (

            d.menu == MODE_BAL ||

            d.menu == MODE_SWING

        ) {

          Serial.println(
              "I,REFERENSI KANAN + SPAN NVS"
          );

        } else {

          Serial.println(
              "I,TRACK MENGGUNAKAN SPAN NVS"
          );
        }
      }
    }
  }

  // --------------------------------------------------------------------------
  // OLED UPDATE
  // --------------------------------------------------------------------------

  uint32_t oledPeriod =

      d.page == MENU

      ? OLED_MENU_MS

      : OLED_LIVE_MS;

  if (

      uint32_t(
          ms - m.lastOLED
      ) >= oledPeriod

  ) {

    m.lastOLED = ms;

    drawDisplay(

        d,

        m.params,

        ms,

        ms - m.menuSince
    );
  }

  // Delay hanya pada Core 0.
  // Tidak menentukan periode PID.

  vTaskDelay(
      pdMS_TO_TICKS(10)
  );
}

// ============================================================================
// 21. MONITOR TASK ENTRY - CORE 0
// ============================================================================

void monitorTask(void *) {

  static MonitorCtx m;

  monitorInit(m);

  for (;;) {

    monitorStep(m);
  }
}
