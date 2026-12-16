
#include "tasks.h"
#include "status_led.h"
#include "controller.h"
#include "motor.h"
#include "display.h"
#include "params.h"
#include "calibration.h"
#include "utils.h"

#include <Arduino.h>
#include <Wire.h>

#include <driver/gptimer.h>
#include <esp_timer.h>
#include <esp_attr.h>

#include <math.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <stdio.h>
#include <atomic>
#include "sysid_guard.h"

// ============================================================================
// IP570 V9.1 - OPTIMIZED ORIGINAL LOGIC
// Algorithm V8 + Hardware V9
//
// Core 1 : Real-Time Control 500 Hz
// Core 0 : Monitoring, OLED, Serial, NVS
//
// GPTimer    : 500 Hz / 2 ms
// ADC DMA    : 32 kHz
// PWM        : 20 kHz / 11-bit
// Telemetry  : 500 Hz target
// Serial     : 921600 baud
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
static uint32_t flashEpoch = 0;

// V9.6 experimental acquisition only. Core 1 owns state and motor output.
struct SidRequest { int pwm; uint32_t duration, sent; bool tog; };
struct SidEvent { const char *kind; const char *why; uint32_t seq, us; int pwm; uint32_t duration; };
static QueueHandle_t sidRequests = nullptr, sidEvents = nullptr;
static std::atomic<bool> sidBusy(false);
static std::atomic<uint32_t> sidLease(0);
static SidRequest sidReq = {};
static bool sidArmed = false, sidRunning = false;
static uint32_t sidStarted = 0, sidArmedAt = 0;
static int sidStartCount = 0;
static bool sidMoved = false;
static void sidEmit(ControlCtx &x, const char *kind, const char *why) {
  SidEvent e = {kind, why, x.seq, uint32_t(micros()), sidReq.pwm, sidReq.duration};
  if (sidEvents) xQueueSend(sidEvents, &e, 0);
}
static void sidEnd(ControlCtx &x, const char *why) {
  if (!sidBusy.load()) return;
  motorCoast();
  sidEmit(x, sidRunning ? "END" : "REJECT", why);
  sidRunning = sidArmed = false;
  if (sidRequests) xQueueReset(sidRequests);
  xQueueReset(commands);
  x.startPending = x.stopPending = false;
  x.blocked = true;
  x.pwmCommand = 0;
  sidBusy.store(false);
}


// ============================================================================
// 02. HARDWARE GPTIMER
// ============================================================================

gptimer_handle_t controlTimer = nullptr;
SemaphoreHandle_t controlTickSemaphore = nullptr;

static bool timerRunning = false;

static portMUX_TYPE timerMux =
    portMUX_INITIALIZER_UNLOCKED;

static volatile uint32_t timerSequence = 0;
static volatile uint32_t timerTimestampUs = 0;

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

  uint32_t now = uint32_t(esp_timer_get_time());

  portENTER_CRITICAL_ISR(&timerMux);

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
// 04. INITIALIZE GPTIMER
// ============================================================================

bool setupControlTimer() {
  if (controlTimer != nullptr)
    return true;

  controlTickSemaphore = xSemaphoreCreateBinary();

  if (!controlTickSemaphore)
    return false;

  gptimer_config_t cfg = {};

  cfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
  cfg.direction = GPTIMER_COUNT_UP;
  cfg.resolution_hz = CONTROL_TIMER_HZ;

  esp_err_t err = gptimer_new_timer(
      &cfg, &controlTimer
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

  gptimer_alarm_config_t alarm = {};

  alarm.alarm_count = CONTROL_TIMER_ALARM;
  alarm.reload_count = 0;
  alarm.flags.auto_reload_on_alarm = true;

  err = gptimer_set_alarm_action(
      controlTimer, &alarm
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
// 05. START AND STOP GPTIMER
// ============================================================================

bool startControlTimer() {
  if (!controlTimer || !controlTickSemaphore)
    return false;

  if (timerRunning)
    return true;

  xSemaphoreTake(controlTickSemaphore, 0);

  portENTER_CRITICAL(&timerMux);

  timerSequence = 0;
  timerTimestampUs = 0;

  portEXIT_CRITICAL(&timerMux);

  if (gptimer_set_raw_count(controlTimer, 0) != ESP_OK)
    return false;

  if (gptimer_start(controlTimer) != ESP_OK)
    return false;

  timerRunning = true;

  return true;
}

bool stopControlTimer() {
  if (!controlTimer)
    return false;

  if (!timerRunning)
    return true;

  if (getMotorOutput().enabled)
    return false;

  if (gptimer_stop(controlTimer) != ESP_OK)
    return false;

  timerRunning = false;

  xSemaphoreTake(controlTickSemaphore, 0);

  return true;
}

// ============================================================================
// 06. PID TUNING BUTTONS
// ============================================================================

static bool pidPage(Page p) {
  return p == PID_TUNE || p == PID_SAVING;
}

static char pidButtons(
    ControlCtx &x,
    bool startRaw,
    bool stopRaw,
    bool serialStop,
    uint32_t ms
) {
  const bool released =
      !startRaw && !stopRaw &&
      !x.startBtn.down && !x.stopBtn.down;

  if (serialStop) {
    x.pidGesture = PID_GESTURE_RELEASE;
    return 'S';
  }

  if (x.pidGesture == PID_GESTURE_RELEASE) {
    if (released)
      x.pidGesture = PID_GESTURE_IDLE;

    return 0;
  }

  // Kedua tombol: batal.

  if ((startRaw && stopRaw) ||
      (x.pidGesture == PID_GESTURE_START && stopRaw) ||
      (x.pidGesture == PID_GESTURE_STOP && startRaw)) {

    x.pidGesture = PID_GESTURE_RELEASE;
    return 'S';
  }

  if (x.pidGesture == PID_GESTURE_IDLE) {
    if (x.startBtn.pressed &&
        !stopRaw && !x.stopBtn.down) {

      x.pidGesture = PID_GESTURE_START;
      x.pidPressMs = ms;

    } else if (x.stopBtn.pressed &&
               !startRaw && !x.startBtn.down) {

      x.pidGesture = PID_GESTURE_STOP;
      x.pidPressMs = ms;
    }

    return 0;
  }

  // START pendek: tambah.
  // START panjang: parameter berikutnya.

  if (x.pidGesture == PID_GESTURE_START &&
      x.startBtn.released) {

    x.pidGesture = PID_GESTURE_RELEASE;

    return uint32_t(ms - x.pidPressMs) >= PID_HOLD_MS
        ? '>' : '+';
  }

  // STOP pendek: kurangi.
  // STOP panjang: simpan.

  if (x.pidGesture == PID_GESTURE_STOP &&
      x.stopBtn.released) {

    x.pidGesture = PID_GESTURE_RELEASE;

    return uint32_t(ms - x.pidPressMs) >= PID_HOLD_MS
        ? 'V' : '-';
  }

  return 0;
}

// ============================================================================
// 07. TIMING STABILITY
// ============================================================================

static void resetTimingStability(ControlCtx &x) {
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
      uint32_t(ms - x.timingStableSinceMs)
      >= TIMING_READY_MS;
}

// ============================================================================
// 08. HARDWARE PERFORMANCE DIAGNOSTICS
// ============================================================================

static void publishDiagnostics(ControlCtx &x) {
  Controller &c = *x.c;

  MotorOutput motor = getMotorOutput();

  c.d.execMaxUs = x.execMaxUs;
  c.d.jitterMaxUs = x.jitterMaxUs;
  c.d.overruns = x.overruns;
  c.d.timingFaults = x.timingFaults;
  c.d.telemDropped = x.dropped;

  // GPTimer.

  c.d.controlIntervalUs = x.intervalUs;
  c.d.controlExecUs = x.execUs;
  c.d.controlJitterUs = x.jitterUs;

  c.d.timerMissedTicks = x.timerMissedTicks;
  c.d.timerTimeouts = x.timerTimeouts;

  c.d.timingStable = x.timingStable;
  c.d.controlHzActual = x.controlHzActual;

  // ADC DMA.

  c.d.adcDataOK = x.adcReading.valid;
  c.d.adcFresh = x.adcReading.fresh;
  c.d.adcOverflow = x.adcReading.overflow;
  c.d.adcAgeUs = x.adcReading.ageUs;

  c.d.adcTotalSamples = x.adcReading.totalSamples;
  c.d.adcOverflows = x.adcReading.overflowCount;
  c.d.adcReadErrors = x.adcReading.readErrors;

  // PWM hardware.

  c.d.pwmCommand = x.pwmCommand;
  c.d.pwmApplied = motor.applied;
  c.d.pwmHardware = motor.hardware;
  c.d.pwmDutyPct = motor.dutyPct;

  c.d.motorOn = motor.enabled;
  c.d.pwm = int(lroundf(motor.applied));

  x.pwmApplied = motor.applied;
  x.pwmHardware = motor.hardware;
}

// ============================================================================
// 09. CORE 1 INITIALIZATION
// ============================================================================

void controlInit(ControlCtx &x) {
  static Controller controller;

  x.c = &controller;

  motorCoast();

  BootInfo boot = {};

  // Tunggu loading screen dan NVS selesai.

  xQueueReceive(
      bootQueue,
      &boot,
      portMAX_DELAY
  );

  x.c->init(boot);

  // ADC DMA di Core 1.

  if (!setupADC() || !startADC()) {
    motorCoast();

    statusLedStartupFault();
    x.c->d.status = "ADC INIT FAIL";
    x.c->d.reason = "MOTOR OFF";
    x.c->d.motorOn = false;
    x.c->d.adcDataOK = false;

    xQueueOverwrite(telemetry, &x.c->d);
    return;
  }

  // Hardware timer di Core 1.

  if (!setupControlTimer() ||
      !startControlTimer()) {

    motorCoast();
    stopADC();

    statusLedStartupFault();
    x.c->d.status = "TIMER INIT FAIL";
    x.c->d.reason = "MOTOR OFF";
    x.c->d.timerOK = false;

    xQueueOverwrite(telemetry, &x.c->d);
    return;
  }

  x.timerStarted = true;

  x.prevUs = micros();
  x.nextTelemUs = x.prevUs;

  x.perfWindowStartUs = x.prevUs;
  x.perfWindowCycles = 0;

  x.lastTimerSequence = 0;

  resetTimingStability(x);
}

// ============================================================================
// 10. HARDWARE TIMER TIMEOUT
// ============================================================================

static void handleTimerTimeout(ControlCtx &x) {
  Controller &c = *x.c;

  sidEnd(x, "TIMER_TIMEOUT");
  ++x.timerTimeouts;
  ++x.timingFaults;

  resetTimingStability(x);

  x.startPending = false;
  x.stopPending = false;
  x.blocked = true;

  if (xSemaphoreTake(flashLock, 0) != pdTRUE)
    return;

  motorCoast();

  c.nowMs = millis();

  if (c.motionPage() || c.d.page == SETTLING)
    c.fail("TIMER TIMEOUT", true);

  c.brakeUntil = 0;

  c.d.pwm = 0;
  c.d.motorOn = false;
  c.d.timerOK = false;
  c.d.ready = false;

  c.readyTracking = false;

  c.d.status = "TIMER TIMEOUT";
  statusLedObserve(false, false, false, false, false, c.d.faultSeq, true);
  c.d.reason = "WAIT TIMER";

  c.est.reset(c.nowMs);
  c.est.rawOK = false;

  c.d.thetaOK = false;
  c.d.rawOK = false;

  x.adcReading.valid = false;
  x.adcReading.fresh = false;
  x.adcReading.ageUs = UINT32_MAX;

  x.pwmCommand = 0;

  x.controlHzActual = 0;
  x.perfWindowStartUs = micros();
  x.perfWindowCycles = 0;

  xQueueReset(commands);

  publishDiagnostics(x);
  xQueueOverwrite(telemetry, &c.d);

  xSemaphoreGive(flashLock);
}

// ============================================================================
// 11. RECOVERY AFTER NVS WRITE
// ============================================================================

static bool recoverAfterFlash(ControlCtx &x) {
  static uint32_t lastFlashEpoch = 0;

  if (lastFlashEpoch == flashEpoch)
    return false;

  lastFlashEpoch = flashEpoch;

  Controller &c = *x.c;

  motorCoast();

  bool ok = resetADCBuffer();

  if (ok && !adcRunning())
    ok = startADC();

  if (!ok)
    c.d.status = "ADC RESET FAIL";

  resetTimingStability(x);

  c.est.reset(millis());
  c.est.rawOK = false;

  c.posPrevOK = false;
  c.readyTracking = false;

  c.d.ready = false;
  c.d.thetaOK = false;
  c.d.rawOK = false;
  c.d.timerOK = false;

  x.adcReading = {};
  x.pwmCommand = 0;

  x.adcInvalidCycles = 0;
  x.adcStaleCycles = 0;

  x.startPending = false;
  x.stopPending = false;
  x.blocked = true;

  xQueueReset(commands);

  // Sinkronisasi ulang scheduler.

  xSemaphoreTake(controlTickSemaphore, 0);

  TimerSnapshot trigger = getTimerSnapshot();

  x.lastTimerSequence = trigger.sequence;
  x.prevUs = micros();

  x.nextTelemUs = x.prevUs;

  x.perfWindowStartUs = x.prevUs;
  x.perfWindowCycles = 0;
  x.controlHzActual = 0;

  publishDiagnostics(x);

  xQueueOverwrite(telemetry, &c.d);

  return true;
}

// ============================================================================
// 12. NORMAL BUTTON PROCESSING
// ============================================================================

static char processButtons(
    ControlCtx &x,
    bool startRaw,
    bool stopRaw,
    bool serialStop,
    uint32_t ms
) {
  Controller &c = *x.c;

  x.startBtn.update(startRaw, ms);
  x.stopBtn.update(stopRaw, ms);

  if (!x.armed &&
      !startRaw && !stopRaw &&
      !x.startBtn.down && !x.stopBtn.down &&
      ms >= DEBOUNCE_MS) {

    x.armed = true;
  }

  char cmd = 0;

  xQueueReceive(commands, &cmd, 0);

  if (pidPage(c.d.page)) {
    cmd = c.d.page == PID_TUNE
        ? pidButtons(x, startRaw, stopRaw, serialStop, ms)
        : 0;

    x.startPending = false;
    x.stopPending = false;

    xQueueReset(commands);

  } else if (
      serialStop ||
      (stopRaw && c.d.page != MENU && !x.blocked) ||
      (stopRaw && startRaw && !x.blocked)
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

    if (!startRaw && !stopRaw &&
        !x.startBtn.down && !x.stopBtn.down) {

      x.blocked = false;
    }

  } else if (x.armed) {
    if (x.startBtn.pressed &&
        !stopRaw && !x.stopBtn.down) {

      x.startPending = true;
    }

    if (x.stopBtn.pressed &&
        c.d.page == MENU &&
        !startRaw && !x.startBtn.down) {

      x.stopPending = true;
    }

    if (x.stopBtn.released && x.stopPending) {
      x.stopPending = false;
      cmd = 'N';
    }

    if (x.startBtn.released && x.startPending) {
      x.startPending = false;

      if (!stopRaw && !x.stopBtn.down)
        cmd = 'A';
    }

    if (stopRaw || x.stopBtn.down) {
      x.startPending = false;

      if (cmd != 'S')
        cmd = 0;
    }

  } else if (cmd != 'S') {
    cmd = 0;
  }

  return cmd;
}

// ============================================================================
// 13. TELEMETRY PUBLICATION - 500 Hz
// ============================================================================

static void publishTelemetry(
    ControlCtx &x,
    const Sample &s,
    uint32_t now
) {
  Controller &c = *x.c;

  if (!telemQueue)
    return;

  // Jika TELEM_US == SAMPLE_US:
  // satu baris data untuk setiap siklus kontrol.
  //
  // Tidak menggunakan timestamp sebagai syarat
  // tambahan agar jitter kecil tidak melewatkan
  // satu baris telemetri.

  if (TELEM_US > SAMPLE_US) {
    if (int32_t(now - x.nextTelemUs) < 0)
      return;

    uint32_t behind = now - x.nextTelemUs;

    x.nextTelemUs +=
        (behind / TELEM_US + 1u) * TELEM_US;
  }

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
      (s.timingOK && c.d.timerOK ? F_TIME : 0) |
      (c.d.calibrated ? F_CAL : 0) |
      (c.d.trackOK ? F_TRACK : 0) |
      (c.d.motorOn ? F_MOTOR : 0);

  r.adc = s.adc;
  r.count = s.count;

  r.pwm = c.d.pwm;
  r.exc = c.d.exc;

  r.theta = c.d.thetaOK ? c.d.theta : NAN;
  r.omega = c.d.omega;

  r.raw = c.d.rawOK ? c.d.rawTheta : NAN;

  r.pos = c.d.pos;
  r.vel = c.d.vel;

  r.u = c.d.rawPWM;

  r.target = c.d.angleTarget;
  r.energy = c.d.energy;
  r.dtMs = c.d.dtMs;

  // Non-blocking:
  // Core 1 tidak menunggu Core 0 mengirim Serial.

  if (xQueueSend(telemQueue, &r, 0) != pdTRUE)
    ++x.dropped;

  ++x.seq;
}

// ============================================================================
// 14. REAL-TIME CONTROL CYCLE - CORE 1
// ============================================================================

void controlStep(ControlCtx &x) {
  Controller &c = *x.c;

  if (!x.timerStarted) {
    motorCoast();
    vTaskDelay(pdMS_TO_TICKS(100));
    return;
  }

  // --------------------------------------------------------------------------
  // WAIT GPTIMER
  // --------------------------------------------------------------------------

  if (xSemaphoreTake(
          controlTickSemaphore,
          pdMS_TO_TICKS(CONTROL_WAKE_TIMEOUT_MS)
      ) != pdTRUE) {

    handleTimerTimeout(x);
    return;
  }

  TimerSnapshot trigger = getTimerSnapshot();

  uint32_t elapsedTicks =
      trigger.sequence - x.lastTimerSequence;

  if (elapsedTicks == 0)
    return;

  x.lastTimerSequence = trigger.sequence;

  if (elapsedTicks > 1)
    x.timerMissedTicks += elapsedTicks - 1;

  uint32_t now = micros();
  uint32_t ms = millis();

  uint32_t interval = now - x.prevUs;

  x.prevUs = now;

  float dt = interval * 1e-6f;

  x.intervalUs = interval;

  x.jitterUs = interval > SAMPLE_US
      ? interval - SAMPLE_US
      : SAMPLE_US - interval;

  if (x.jitterUs > x.jitterMaxUs)
    x.jitterMaxUs = x.jitterUs;

  // --------------------------------------------------------------------------
  // FLASH INTERLOCK
  // --------------------------------------------------------------------------

  if (xSemaphoreTake(flashLock, 0) != pdTRUE) {
    sidEnd(x, "FLASH_LOCK");
    resetTimingStability(x);

    x.startPending = false;
    x.stopPending = false;
    x.blocked = true;

    return;
  }

  if (recoverAfterFlash(x)) {
    sidEnd(x, "FLASH_RECOVERY");
    xSemaphoreGive(flashLock);
    return;
  }

  // --------------------------------------------------------------------------
  // IMMEDIATE STOP
  // --------------------------------------------------------------------------

  bool startRaw = digitalRead(BTN_START) == LOW;
  bool stopRaw = digitalRead(BTN_STOP) == LOW;

  bool serialStop =
      ulTaskNotifyTake(pdTRUE, 0) > 0;

  if ((stopRaw || serialStop) && c.motionPage()) {
    if (!motorDrive(0)) {
      c.nowMs = ms;
      c.fail("PWM BRAKE FAIL");
      motorCoast();
    }
  }

  const bool sidCycle = sidBusy.load();
  if (sidCycle && (stopRaw || serialStop)) sidEnd(x, "STOP");
  const Page before = c.d.page;

  char cmd = processButtons(
      x, startRaw, stopRaw, serialStop, ms
  );
  if (sidCycle || sidBusy.load()) {
    cmd = 0; x.startPending = x.stopPending = false; xQueueReset(commands);
  }

  // --------------------------------------------------------------------------
  // ADC CONTINUOUS DMA
  // --------------------------------------------------------------------------

  x.adcReading = readADCContinuous();

  if (x.adcReading.valid) {
    x.adcInvalidCycles = 0;
    x.adcStaleCycles = 0;

  } else {
    ++x.adcInvalidCycles;

    if (!x.adcReading.fresh)
      ++x.adcStaleCycles;
  }

  // --------------------------------------------------------------------------
  // ADC RECOVERY
  // --------------------------------------------------------------------------

  bool adcRestarted = false;

  if ((x.adcReading.overflow ||
       !adcRunning() ||
       x.adcInvalidCycles >= 4) &&
      !c.motorActive(ms) &&
      !getMotorOutput().enabled) {

    adcRestarted = true;

    motorCoast();

    bool ok = resetADCBuffer();

    if (ok && !adcRunning())
      ok = startADC();

    if (!ok)
      c.d.status = "ADC RECOVERY FAIL";

    x.adcInvalidCycles = 0;
    x.adcStaleCycles = 0;

    x.adcReading.valid = false;
    x.adcReading.fresh = false;
    x.adcReading.ageUs = UINT32_MAX;

    resetTimingStability(x);

    c.est.reset(ms);
    c.est.rawOK = false;

    c.posPrevOK = false;
    c.readyTracking = false;

    if (cmd == 'A')
      cmd = 0;
  }

  // --------------------------------------------------------------------------
  // BUILD CONTROLLER SAMPLE
  // --------------------------------------------------------------------------

  Sample s = {};

  s.adc = x.adcReading.valid
      ? x.adcReading.value : -1;

  s.encOK =
      encoder != nullptr &&
      pcnt_unit_get_count(encoder, &s.count) == ESP_OK;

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
      isfinite(dt) &&
      dt >= DT_MIN &&
      dt <= DT_MAX;

  bool alarmOK =
      elapsedTicks == 1 &&
      uint32_t(now - trigger.timestampUs)
      < CONTROL_DEADLINE_US;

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
      s.adcFresh &&
      !s.adcOverflow &&
      s.encOK,
      ms
  );

  s.timingStable = x.timingStable;

  c.d.timerOK = s.timerOK;

  // --------------------------------------------------------------------------
  // PARAMETER UPDATE
  // --------------------------------------------------------------------------

  Params np = {};

  bool guard =
      xSemaphoreTake(paramGuard, 0) == pdTRUE;

  if (guard) {
    if (xQueueReceive(paramQueue, &np, 0) == pdTRUE)
      c.setParams(np);

  } else if (
      cmd == 'P' ||
      (cmd == 'A' &&
       c.d.page == MENU &&
       c.d.menu == MODE_PID)
  ) {
    cmd = 0;
    c.d.status = "PARAM BUSY - RETRY";
  }

  // --------------------------------------------------------------------------
  // PID SAVE RESULT
  // --------------------------------------------------------------------------

  PidTuneResult pidResult = {};

  if (xQueueReceive(
          pidSaveResultQueue, &pidResult, 0
      ) == pdTRUE &&
      c.d.page == PID_SAVING) {

    if (pidResult.ok &&
        paramsValid(pidResult.params)) {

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

  if (xQueueReceive(
          saveResultQueue, &result, 0
      ) == pdTRUE) {

    c.saved(result);
    cmd = 0;
  }

  // --------------------------------------------------------------------------
  // ORIGINAL V8 CONTROLLER
  // --------------------------------------------------------------------------
  //
  // Tidak ada perubahan rumus PID atau Swing.
  // Controller menerima dt aktual.
  // --------------------------------------------------------------------------

  c.tick(s, cmd);

  // --------------------------------------------------------------------------
  // PID SAVE REQUEST
  // --------------------------------------------------------------------------

  if (before != PID_SAVING &&
      c.d.page == PID_SAVING) {

    Params candidate = c.P;

    candidate.kp = c.d.pidKp;
    candidate.ki = c.d.pidKi;
    candidate.kd = c.d.pidKd;

    if (!paramsValid(candidate) ||
        xQueueSend(pidSaveQueue, &candidate, 0) != pdTRUE) {

      c.d.page = PID_TUNE;
      c.d.status = "PID SAVE FAIL";
    }
  }

  if (before != c.d.page &&
      (pidPage(before) || pidPage(c.d.page))) {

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

    if (xQueueSend(
            saveQueue, &c.d.draft, 0
        ) != pdTRUE) {

      c.d.page = MENU;
      c.d.status = "SAVE QUEUE ERROR";
    }
  }

  // --------------------------------------------------------------------------
  // FINAL STOP CHECK
  // --------------------------------------------------------------------------

  bool lateSerialStop =
      ulTaskNotifyTake(pdTRUE, 0) > 0;

  bool stopHeld =
      stopRaw ||
      serialStop ||
      lateSerialStop ||
      digitalRead(BTN_STOP) == LOW;

  if (lateSerialStop) {
    x.blocked = true;
    x.startPending = false;
    x.stopPending = false;
    xQueueReset(commands);
  }

  if (stopHeld && c.motionPage())
    c.stop();

  // --------------------------------------------------------------------------
  // CONTROL DEADLINE
  // --------------------------------------------------------------------------

  bool deadlineMissed =
      uint32_t(micros() - trigger.timestampUs)
      >= CONTROL_DEADLINE_US ||
      getTimerSnapshot().sequence != trigger.sequence;

  if (deadlineMissed) {
    ++x.overruns;

    resetTimingStability(x);

    c.d.timerOK = false;

    if (c.motionPage() || c.d.page == SETTLING)
      c.fail("CONTROL DEADLINE");

    c.readyTracking = false;
    c.d.ready = false;
  }

  // --------------------------------------------------------------------------
  // MOTOR OUTPUT - ORIGINAL V8 LOGIC
  // --------------------------------------------------------------------------

  x.pwmCommand = 0;

  // Isolated one-shot acquisition. Never enters BALANCING/SWINGING.
  // All motor commands go through existing motorDrive() and final deadline checks.
  bool sidOwnsOutput = sidCycle || sidBusy.load();
  if (sidOwnsOutput) {
    if (sidBusy.load() && !sidArmed && !sidRunning) {
      SidRequest req = {};
      if (sidRequests && xQueueReceive(sidRequests, &req, 0) == pdTRUE) {
        sidReq = req;
        const bool safe = c.d.page == LIVE && c.d.menu == MODE_BAL &&
            !c.motorActive(ms) && !getMotorOutput().enabled &&
            c.d.calibrated && c.d.trackOK && c.d.referenced && c.d.span > 0 &&
            !c.hardwareReason(s,true) && c.d.thetaOK && c.d.rawOK &&
            sidHang(c.d.theta) && sidHang(c.d.rawTheta) &&
            fabsf(c.d.pos * TRACK_MM / 200.0f) <= 10.0f &&
            fabsf(c.d.vel * TRACK_MM / 200.0f) <= 15.0f &&
            fabsf(c.d.omega) <= 10.0f && !startRaw && !stopHeld &&
            int32_t(ms - req.sent) <= 250 && !deadlineMissed;
        if (!safe) { if (c.motionPage()) c.stop(); sidEnd(x,"PRECONDITION"); }
        else { sidArmed = true; sidArmedAt = ms; sidEmit(x,"ARMED","HOLD_START"); }
      }
    }
    if (sidBusy.load() && (sidArmed || sidRunning)) {
      const char *fault = nullptr;
      const float pmm = c.d.pos * TRACK_MM / 200.0f;
      const float vmm = c.d.vel * TRACK_MM / 200.0f;
      if (stopHeld) fault = "STOP";
      else if (deadlineMissed || c.hardwareReason(s,true)) fault = "HARDWARE_TIMING";
      else if (int32_t(ms - sidLease.load()) > 150) fault = "HOST_TIMEOUT";
      else if (c.d.page != LIVE || c.d.menu != MODE_BAL || !c.d.referenced ||
               !c.d.trackOK || !c.d.thetaOK || !c.d.rawOK ||
               !sidHang(c.d.theta) || !sidHang(c.d.rawTheta)) fault = "STATE_OR_ANGLE";
      else if (!sidTravel(pmm,vmm)) fault = "TRAVEL_OR_SPEED";
      else if (!sidRunning && (fabsf(pmm)>10.0f || fabsf(vmm)>15.0f || fabsf(c.d.omega)>10.0f)) fault = "NOT_STILL";
      else if (!sidRunning && uint32_t(ms-sidArmedAt)>5000u) fault = "ARM_TIMEOUT";
      else if (sidRunning && (!startRaw || digitalRead(BTN_START)!=LOW)) fault = "START_RELEASED";
      else if (sidRunning && uint32_t(ms-sidStarted)>=sidReq.duration) fault = "COMPLETE";
      if (fault) sidEnd(x,fault);
      else {
        if (!sidRunning && startRaw && digitalRead(BTN_START)==LOW) {
          sidRunning = true; sidArmed = false; sidStarted = ms;
          sidStartCount = s.count; sidMoved = false; sidEmit(x,"BEGIN",sidReq.tog?"TOG":"STEP");
        }
        if (sidRunning) {
          const uint32_t age = ms - sidStarted;
          if (abs(s.count-sidStartCount)>=3) sidMoved=true;
          // Short diagnostic stall guard. Tog has intentional rapid reversals.
          if (!sidReq.tog && abs(sidReq.pwm)>=250 && age>=120u && !sidMoved) sidEnd(x,"NO_ENCODER_PROGRESS");
          else {
            x.pwmCommand = sidReq.tog ? sidTog(age) : sidReq.pwm;
            if (digitalRead(BTN_STOP)==LOW || digitalRead(BTN_START)!=LOW ||
                !motorDrive(x.pwmCommand)) sidEnd(x,"OUTPUT_OR_BUTTON");
          }
        } else motorCoast();
      }
    } else motorCoast();
    if (!sidBusy.load()) motorCoast();
    c.d.rawPWM = x.pwmCommand;
    c.d.exc = 0;
    c.d.ready = false;
    c.d.status = sidRunning ? "SYSID RUN" : sidArmed ? "SYSID ARMED" : "SYSID MOTOR OFF";
  } else {
  bool active = c.motorActive(ms);

  if (!active) {
    motorCoast();

  } else if (
      stopHeld ||
      deadlineMissed ||
      !c.motionPage()
  ) {
    if (!motorDrive(0)) {
      c.fail("PWM BRAKE FAIL");
      motorCoast();
    }

  } else {
    x.pwmCommand = c.preciseValid
        ? c.precisePwm
        : float(c.d.pwm);

    // Float PWM dikonversi langsung ke 11-bit.
    // Tidak ada minimum PWM paksa.

    if (!motorDrive(x.pwmCommand)) {
      c.fail("PWM OUTPUT FAIL");
      motorCoast();
    }
  }

  } // normal motor output

  // --------------------------------------------------------------------------
  // CHECK DEADLINE AFTER OUTPUT
  // --------------------------------------------------------------------------

  bool lateAfterOutput =
      uint32_t(micros() - trigger.timestampUs)
      >= CONTROL_DEADLINE_US ||
      getTimerSnapshot().sequence != trigger.sequence;

  if (lateAfterOutput && !deadlineMissed) {
    sidEnd(x,"OUTPUT_DEADLINE");
    ++x.overruns;

    resetTimingStability(x);

    c.d.timerOK = false;
    c.d.ready = false;

    if (c.motionPage()) {
      c.fail("OUTPUT DEADLINE");

      if (!motorDrive(0))
        motorCoast();
    }
  }

  // --------------------------------------------------------------------------
  // ACTUAL CONTROL FREQUENCY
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

  // --------------------------------------------------------------------------
  // TELEMETRY AND DIAGNOSTICS
  // --------------------------------------------------------------------------

  x.execUs = micros() - now;

  if (x.execUs > x.execMaxUs)
    x.execMaxUs = x.execUs;

  publishDiagnostics(x);

  // Satu baris untuk setiap controlStep.

  publishTelemetry(x, s, now);

  // --------------------------------------------------------------------------
  // CHECK TELEMETRY OVERHEAD
  // --------------------------------------------------------------------------

  if (!deadlineMissed &&
      !lateAfterOutput &&
      (uint32_t(micros() - trigger.timestampUs)
       >= CONTROL_DEADLINE_US ||
       getTimerSnapshot().sequence != trigger.sequence)) {

    sidEnd(x,"TELEMETRY_DEADLINE");
    ++x.overruns;

    resetTimingStability(x);

    c.d.timerOK = false;
    c.d.ready = false;

    if (c.motionPage()) {
      c.fail("TELEMETRY DEADLINE");

      if (!motorDrive(0))
        motorCoast();
    }
  }

  x.execUs = micros() - now;

  if (x.execUs > x.execMaxUs)
    x.execMaxUs = x.execUs;

  publishDiagnostics(x);

  xQueueOverwrite(telemetry, &c.d);

  // Status LED: observe actual state only; never alter controller or PWM.
  // MENU STOP is normally navigation, not an emergency-stop command.
  const bool ledStop = serialStop || lateSerialStop || cmd == 'S' ||
      (stopHeld && (before == HOMING || before == SETTLING ||
                    before == TRACK || before == BALANCING ||
                    before == SWINGING || sidCycle));
  const bool ledHoming = c.d.page == HOMING || c.d.page == SETTLING ||
                         c.d.page == TRACK;
  const bool ledArmed = c.d.page == LIVE &&
      (c.d.menu == MODE_BAL || c.d.menu == MODE_SWING) &&
      c.d.calibrated && c.d.referenced && c.d.trackOK &&
      c.d.homeProgress >= 100.0f && fabsf(c.d.pos) <= START_POS_PCT &&
      !c.d.motorOn;
  const bool ledRun = c.d.page == BALANCING || c.d.page == SWINGING || sidRunning;
  static bool ledSidWasRunning = false;
  const bool ledStart = (cmd == 'A' && !stopHeld) ||
                         (sidRunning && !ledSidWasRunning && !stopHeld);
  ledSidWasRunning = sidRunning;
  statusLedObserve(ledHoming, ledArmed, ledRun, ledStart, ledStop, c.d.faultSeq);

  // --------------------------------------------------------------------------
  // RELEASE MUTEX
  // --------------------------------------------------------------------------

  if (guard)
    xSemaphoreGive(paramGuard);

  xSemaphoreGive(flashLock);

  // Siklus berikutnya menunggu GPTimer.
  // Tidak menggunakan delay untuk periode PID.
}

// ============================================================================
// 15. CONTROL TASK ENTRY - CORE 1
// ============================================================================

void controlTask(void *) {
  static ControlCtx x;

  controlInit(x);

  for (;;)
    controlStep(x);
}

// ============================================================================
// 16. SERIAL PARAMETER INTERFACE - CORE 0
// ============================================================================

void printParams(const Params &p) {
  char b[640];

  int n = snprintf(b, sizeof(b), "P");

  for (int i = 0;
       i < PTAB_N && n < int(sizeof(b)) - 24;
       ++i) {

    n += snprintf(
        b + n,
        sizeof(b) - n,
        ",%s=%.4g",
        PTAB[i].name,
        double(p.*(PTAB[i].field))
    );
  }

  Serial.println(b);
}

void printHelp() {
  Serial.println("I,A=START N=NEXT S=STOP");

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
  if (commands)
    xQueueSend(commands, &c, 0);
}

// ============================================================================
// 17. SAFE NVS OPERATION
// ============================================================================

static bool beginIdleWrite(
    bool calibration = false,
    bool pid = false
) {
  if (xSemaphoreTake(flashLock, 0) != pdTRUE)
    return false;

  Data d = {};

  bool ok =
      !sidBusy.load() &&
      xQueuePeek(telemetry, &d, 0) == pdTRUE &&
      !d.motorOn &&
      (
          pid
          ? d.page == PID_SAVING
          : calibration
            ? d.page == SAVING
            : (d.page == MENU ||
               d.page == LIVE ||
               d.page == CONFIRM ||
               d.page == TRACKM)
      );

  if (!ok)
    xSemaphoreGive(flashLock);

  return ok;
}

static void endIdleWrite() {
  ++flashEpoch;

  xSemaphoreGive(flashLock);
}

// ============================================================================
// 18. SAFE PARAMETER PUBLICATION
// ============================================================================

static bool publishParams(
    MonitorCtx &m,
    const Params &np,
    bool requireIdle = false,
    TickType_t waitTicks = 0
) {
  // Only monitor task may wait. Core 1 remains non-blocking.
  if (!paramsValid(np) ||
      xSemaphoreTake(paramGuard, waitTicks) != pdTRUE)
    return false;

  Data latest = {};

  bool ok =
      xQueuePeek(telemetry, &latest, 0) == pdTRUE &&
      !pidPage(latest.page);

  if (requireIdle) {
    ok = ok &&
         !latest.motorOn &&
         (latest.page == MENU ||
          latest.page == LIVE ||
          latest.page == CONFIRM);
  }

  if (ok) {
    ok = xQueueOverwrite(paramQueue, &np) == pdTRUE;

    if (ok)
      m.params = np;
  }

  xSemaphoreGive(paramGuard);

  return ok;
}

// ============================================================================
// 19. SERIAL COMMAND HANDLER
// ============================================================================

void handleLine(MonitorCtx &m, char *line) {
  while (*line == ' ')
    ++line;

  for (char *p = line; *p; ++p) {
    if (*p >= 'a' && *p <= 'z')
      *p -= 32;
  }

  char *tok = strtok(line, " \t");

  if (!tok)
    return;

  // STOP.

  if (!strcmp(tok, "S") ||
      !strcmp(tok, "STOP")) {

    if (controlHandle) {
      xQueueReset(commands);
      xTaskNotifyGive(controlHandle);
    }

    return;
  }

  if (!strcmp(tok,"SID")) {
    char *op = strtok(nullptr," \t");
    if (!op) return;
    if (!strcmp(op,"INFO")) {
      Serial.println("I,SID V96 READY_PROTOCOL=1 HOLD_START=1"); return;
    }
    if (!strcmp(op,"KEEP")) { if (sidBusy.load()) sidLease.store(millis()); return; }
    if (!sidRequests || !sidEvents || sidBusy.load()) {
      Serial.println("I,SID REJECT reason=BUSY_OR_UNAVAILABLE"); return;
    }
    SidRequest req = {};
    if (!strcmp(op,"STEP")) {
      char *a=strtok(nullptr," \t"), *b=strtok(nullptr," \t"), *ae=nullptr, *be=nullptr;
      if (!a || !b) { Serial.println("I,SID REJECT reason=ARGS"); return; }
      long u=strtol(a,&ae,10), t=strtol(b,&be,10);
      if (*ae || *be || strtok(nullptr," \t") || !sidStepArgs(u,t)) {
        Serial.println("I,SID REJECT reason=RANGE"); return;
      }
      req.pwm=int(u); req.duration=uint32_t(t);
    } else if (!strcmp(op,"TOG") && !strtok(nullptr," \t")) {
      req.tog=true; req.pwm=700; req.duration=315;
    } else { Serial.println("I,SID REJECT reason=ARGS"); return; }
    Data latest = {};
    if (xQueuePeek(telemetry,&latest,0)!=pdTRUE || latest.page!=LIVE || latest.menu!=MODE_BAL || latest.motorOn || !latest.referenced || !latest.trackOK) {
      Serial.println("I,SID REJECT reason=NOT_IDLE_REFERENCED_BAL"); return;
    }
    req.sent=millis(); sidLease.store(req.sent);
    // Queue first, publish busy next; Core 1 checks both on its next tick.
    if (xQueueSend(sidRequests,&req,0)!=pdTRUE) {
      Serial.println("I,SID REJECT reason=QUEUE"); return;
    }
    sidBusy.store(true);
    Serial.println("I,SID QUEUED"); return;
  }
  if (sidBusy.load()) { Serial.println("I,SID BUSY - STOP FIRST"); return; }

  // START / NEXT.

  if (!strcmp(tok, "A") ||
      !strcmp(tok, "START")) {

    sendCommand('A');
    return;
  }

  if (!strcmp(tok, "N") ||
      !strcmp(tok, "NEXT")) {

    sendCommand('N');
    return;
  }

  // GO MODE.

  if (!strcmp(tok, "GO")) {
    char *w = strtok(nullptr, " \t");

    if (!w)
      return;

    if (!strcmp(w, "BAL") ||
        !strcmp(w, "BALANCE"))
      sendCommand('B');

    else if (!strcmp(w, "SWING"))
      sendCommand('W');

    else if (!strcmp(w, "TRACK"))
      sendCommand('T');

    else if (!strcmp(w, "TRACKM") ||
             !strcmp(w, "MANUAL"))
      sendCommand('K');

    else if (!strcmp(w, "CAL"))
      sendCommand('C');

    else if (!strcmp(w, "PID"))
      sendCommand('P');

    else if (!strcmp(w, "MENU"))
      sendCommand('M');

    return;
  }

  // ZERO.

  if (!strcmp(tok, "ZERO")) {
    bool idle =
        !m.d.motorOn &&
        (m.d.page == MENU ||
         m.d.page == LIVE ||
         m.d.page == CONFIRM);

    if (!idle) {
      Serial.println("I,ZERO DITOLAK: STOP MOTOR DULU");
      return;
    }

    if (!m.d.adcDataOK ||
        !m.d.thetaOK ||
        fabsf(m.d.theta) > 15.0f) {

      Serial.println("I,ZERO DITOLAK: SUDUT INVALID");
      return;
    }

    if (fabsf(m.d.omega) > 25.0f) {
      Serial.println("I,ZERO DITOLAK: TAHAN PENDULUM DIAM");
      return;
    }

    Params np = m.params;

    np.zoff = fclamp(
        np.zoff + m.d.theta,
        -15.0f, 15.0f
    );

    if (!paramsValid(np) ||
        !publishParams(m, np, true)) {

      Serial.println("I,ZERO GAGAL / PARAM BUSY");
      return;
    }

    Serial.printf(
        "I,ZERO OK: ZOFF=%.2f deg (SAVE)\n",
        double(np.zoff)
    );

    return;
  }

  // TRIM.

  if (!strcmp(tok, "TRIM")) {
    bool idle =
        !m.d.motorOn &&
        (m.d.page == MENU ||
         m.d.page == LIVE ||
         m.d.page == CONFIRM);

    if (!idle) {
      Serial.println("I,TRIM DITOLAK: STOP MOTOR DULU");
      return;
    }

    if (fabsf(m.d.trim) < 0.05f) {
      Serial.println("I,TRIM = 0: BALANCE DULU");
      return;
    }

    Params np = m.params;

    np.zoff = fclamp(
        np.zoff + m.d.trim,
        -15.0f, 15.0f
    );

    if (!paramsValid(np) ||
        !publishParams(m, np, true)) {

      Serial.println("I,TRIM GAGAL / PARAM BUSY");
      return;
    }

    Serial.printf(
        "I,TRIM OK: ZOFF=%.2f deg (SAVE)\n",
        double(np.zoff)
    );

    return;
  }

  // SPAN.

  if (!strcmp(tok, "SPAN")) {
    char *w = strtok(nullptr, " \t");

    if (w &&
        (!strcmp(w, "HAPUS") ||
         !strcmp(w, "RESET") ||
         !strcmp(w, "0"))) {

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
      Serial.println("I,BELUM ADA SPAN: TRACK MANUAL");
    }

    return;
  }

  // GET / HELP.

  if (!strcmp(tok, "GET")) {
    printParams(m.params);
    return;
  }

  if (!strcmp(tok, "HELP") ||
      !strcmp(tok, "?")) {

    printHelp();
    return;
  }

  // DEFAULT.

  if (!strcmp(tok, "DEFAULT")) {
    if (!publishParams(m, defaultParams())) {
      Serial.println("I,PARAM BUSY / PID TUNING");
      return;
    }

    Serial.println("I,PARAM DEFAULT (BELUM DISIMPAN)");

    printParams(m.params);
    return;
  }

  // SAVE.

  if (!strcmp(tok, "SAVE")) {
    bool idle =
        m.d.page == MENU ||
        m.d.page == LIVE ||
        m.d.page == CONFIRM;

    if (!idle || m.d.motorOn) {
      Serial.println("I,SAVE DITOLAK: STOP MOTOR DULU");
      return;
    }

    if (!beginIdleWrite()) {
      Serial.println("I,SAVE BUSY - TRY AGAIN");
      return;
    }

    bool ok = saveParams(m.params);

    endIdleWrite();

    Serial.println(
        ok ? "I,PARAM SAVED" : "I,PARAM SAVE FAIL"
    );

    return;
  }

  // SET.

  if (!strcmp(tok, "SET")) {
    char *name = strtok(nullptr, " \t=");
    char *val = strtok(nullptr, " \t=");

    int i = name ? findParam(name) : -1;

    if (i < 0 || !val) {
      Serial.println("I,SET GAGAL: NAMA INVALID");
      return;
    }

    char *end = nullptr;

    float v = strtof(val, &end);

    if (end == val ||
        *end != '\0' ||
        !isfinite(v) ||
        v < PTAB[i].lo ||
        v > PTAB[i].hi) {

      Serial.printf(
          "I,SET GAGAL: %s harus %.4g..%.4g\n",
          PTAB[i].name,
          double(PTAB[i].lo),
          double(PTAB[i].hi)
      );

      return;
    }

    bool zoff =
        !strcasecmp(PTAB[i].name, "ZOFF");

    if (zoff && m.d.motorOn) {
      Serial.println("I,ZOFF HANYA SAAT MOTOR OFF");
      return;
    }

    Params np = m.params;

    np.*(PTAB[i].field) = v;

    if (!paramsValid(np)) {
      Serial.println("I,SET GAGAL: KOMBINASI INVALID");
      return;
    }

    bool excitationParam =
        !strcasecmp(PTAB[i].name, "EXC");

    // Avoid rejecting a valid EXC update just because the control
    // cycle briefly owns the parameter mutex. Bounded wait on Core 0.
    TickType_t waitTicks = excitationParam ? pdMS_TO_TICKS(5) : 0;

    if (!publishParams(m, np, zoff, waitTicks)) {
      Serial.println("I,PARAM BUSY / PID TUNING");
      return;
    }

    if (excitationParam) {
      Serial.printf(
          "I,EXC QUEUED=%.3f BIT_MS=%lu INJECT=POST_FRIC\\n",
          double(v),
          (unsigned long)EXC_BIT_MS
      );
    }

    printParams(m.params);
    return;
  }

  Serial.println("I,PERINTAH TIDAK DIKENAL (HELP)");
}

// ============================================================================
// 20. STATUS SERIAL
// ============================================================================

void printStatus(const Data &d) {
  char out[256];

  int len = snprintf(
      out, sizeof(out),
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

  if (len > 0 && len < int(sizeof(out))) {
    Serial.write(
        reinterpret_cast<const uint8_t *>(out),
        size_t(len)
    );
  }
}

// ============================================================================
// 21. PERFORMANCE DIAGNOSTICS
// ============================================================================

static void printPerformance(const Data &d) {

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

  // GPTimer.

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

  // ADC DMA.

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

  // PWM output.

  Serial.printf(
      "I,PWM cmd=%.2f applied=%.2f "
      "hw=%d duty=%.2f%% EN=%d\n",

      double(d.pwmCommand),
      double(d.pwmApplied),

      d.pwmHardware,

      double(d.pwmDutyPct),

      int(d.motorOn)
  );

  // Serial telemetry queue monitoring.

  Serial.printf(
      "I,TELEM target=%luHz queue=%u/%d "
      "dropped=%lu txFree=%d baud=%lu\n",

      (unsigned long)(1000000u / TELEM_US),

      unsigned(uxQueueMessagesWaiting(telemQueue)),

      TELEM_QUEUE_LEN,

      (unsigned long)d.telemDropped,

      Serial.availableForWrite(),

      (unsigned long)SERIAL_BAUD
  );
}

// ============================================================================
// 22. MONITOR INITIALIZATION - CORE 0
// ============================================================================

void monitorInit(MonitorCtx &m) {
  sidRequests = xQueueCreate(1,sizeof(SidRequest));
  sidEvents = xQueueCreate(16,sizeof(SidEvent));
  paramGuard = xSemaphoreCreateMutex();

  if (!paramGuard) {
    statusLedStartupFault();
    Serial.println("I,PARAM MUTEX FAIL - MOTOR OFF");

    for (;;)
      vTaskDelay(pdMS_TO_TICKS(1000));
  }

  // --------------------------------------------------------------------------
  // LOAD NVS
  // --------------------------------------------------------------------------

  BootInfo boot = {};

  bool migrated = false;

  boot.calOK = loadAngleCal(
      boot.cal, migrated
  );

  boot.params = defaultParams();

  boot.paramsNVS = loadParams(boot.params);

  bool spanOK = loadSpan(
      boot.span, boot.spanSign
  );

  m.nvsSpan = boot.span;
  m.nvsSign = boot.spanSign;

  m.params = boot.params;

  m.d = {};

  m.d.status = "INIT";
  m.d.reason = "INIT";

  // --------------------------------------------------------------------------
  // OLED INITIALIZATION
  // --------------------------------------------------------------------------

  Wire.begin(SDA_PIN, SCL_PIN);

  oled.setI2CAddress(0x3C << 1);
  oled.setBusClock(400000);
  oled.begin();

  oled.setPowerSave(0);

  // --------------------------------------------------------------------------
  // LOADING SCREEN
  // --------------------------------------------------------------------------

  Serial.println("I,SPLASH SCREEN START");

  showSplashScreen();

  Serial.println("I,SPLASH SCREEN COMPLETE");

  // --------------------------------------------------------------------------
  // RELEASE CORE 1
  // --------------------------------------------------------------------------

  xQueueSend(
      bootQueue,
      &boot,
      portMAX_DELAY
  );

  Serial.println(
      boot.calOK
      ? (migrated
         ? "I,KALIBRASI V1 DIMUAT"
         : "I,KALIBRASI DIMUAT")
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
    Serial.println("I,BELUM ADA SPAN: TRACK MANUAL");
  }

  Serial.printf(
      "I,V9.1 CONTROL=%luHz PERIOD=%luus "
      "ADC=%luHz PWM=%d-bit TELEMETRY=%luHz "
      "BAUD=%lu\n",

      (unsigned long)CONTROL_HZ,
      (unsigned long)SAMPLE_US,
      (unsigned long)ADC_SAMPLE_HZ,

      PWM_BITS,

      (unsigned long)(1000000u / TELEM_US),
      (unsigned long)SERIAL_BAUD
  );

  printHelp();
  printParams(m.params);
}

// ============================================================================
// 23. SERIAL INPUT PROCESSING
// ============================================================================

static void readSerialCommands(
    MonitorCtx &m,
    uint32_t ms
) {
  for (int i = 0;
       i < 128 && Serial.available();
       ++i) {

    char ch = char(Serial.read());

    m.lastCharMs = ms;

    if (ch == '\n' || ch == '\r') {
      if (m.lineLen > 0) {
        m.line[m.lineLen] = 0;

        handleLine(m, m.line);

        m.lineLen = 0;
      }

    } else if (
        m.lineLen < int(sizeof(m.line)) - 1
    ) {
      m.line[m.lineLen++] = ch;
    }
  }

  if (m.lineLen == 1 &&
      uint32_t(ms - m.lastCharMs) > 40) {

    m.line[1] = 0;

    handleLine(m, m.line);

    m.lineLen = 0;
  }
}

// ============================================================================
// 24. HIGH-SPEED SERIAL TELEMETRY - CORE 0
// ============================================================================

static void drainTelemetry() {
  TelemRow r = {};

  char out[256];

  for (int n = 0; n < TELEM_DRAIN; ++n) {

    // Peek terlebih dahulu.
    // Data tetap di queue apabila TX buffer penuh.

    if (xQueuePeek(telemQueue, &r, 0) != pdTRUE)
      break;

    // Format CSV V8 dipertahankan.

    int len = snprintf(
        out, sizeof(out),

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

    if (len <= 0 || len >= int(sizeof(out))) {
      xQueueReceive(telemQueue, &r, 0);

      Serial.println("I,TELEM FORMAT FAIL");

      continue;
    }

    // Hindari menunggu Serial TX buffer.
    // Pengiriman dilanjutkan pada monitorStep berikutnya.

    if (Serial.availableForWrite() < len)
      break;

    if (xQueueReceive(telemQueue, &r, 0) != pdTRUE)
      break;

    Serial.write(
        reinterpret_cast<const uint8_t *>(out),
        size_t(len)
    );
  }
}

// ============================================================================
// 25. MONITOR TASK CYCLE - CORE 0
// ============================================================================

void monitorStep(MonitorCtx &m) {

  // --------------------------------------------------------------------------
  // PID SAVE REQUEST
  // --------------------------------------------------------------------------

  Params pidRequest = {};

  if (xQueuePeek(
          pidSaveQueue, &pidRequest, 0
      ) == pdTRUE &&
      beginIdleWrite(false, true)) {

    xQueueReceive(pidSaveQueue, &pidRequest, 0);

    PidTuneResult result = {};

    result.params = pidRequest;

    result.ok =
        paramsValid(pidRequest) &&
        saveParams(pidRequest);

    if (result.ok)
      m.params = pidRequest;

    xQueueOverwrite(
        pidSaveResultQueue, &result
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

  if (xQueuePeek(
          saveQueue, &request, 0
      ) == pdTRUE &&
      beginIdleWrite(true)) {

    xQueueReceive(saveQueue, &request, 0);

    StorageResult result = saveAngleCal(request);

    xQueueOverwrite(saveResultQueue, &result);

    endIdleWrite();

    Serial.println(
        result.ok
        ? "I,NVS CAL SAVE OK"
        : "I,NVS CAL SAVE FAIL"
    );
  }

  // --------------------------------------------------------------------------
  // CONTROLLER DATA
  // --------------------------------------------------------------------------

  if (xQueuePeek(telemetry, &m.d, 0) == pdTRUE)
    m.gotData = true;

  uint32_t ms = millis();

  // --------------------------------------------------------------------------
  // SERIAL INPUT AND OUTPUT
  // --------------------------------------------------------------------------

  readSerialCommands(m, ms);
  SidEvent se = {};
  for (int i=0; sidEvents && i<4 && xQueueReceive(sidEvents,&se,0)==pdTRUE; ++i) {
    Serial.printf("I,SID %s seq=%lu us=%lu pwm=%d duration_ms=%lu reason=%s\n", se.kind,(unsigned long)se.seq,(unsigned long)se.us,se.pwm,(unsigned long)se.duration,se.why);
  }

  drainTelemetry();

  if (xQueuePeek(telemetry, &m.d, 0) == pdTRUE)
    m.gotData = true;

  const Data &d = m.d;

  if (d.page != MENU) {
    m.lastMenu = -1;

  } else if (m.lastMenu != d.menu) {
    m.lastMenu = d.menu;
    m.menuSince = ms;
  }

  // --------------------------------------------------------------------------
  // STATUS AND PERFORMANCE
  // --------------------------------------------------------------------------

  if (uint32_t(ms - m.lastStatus) >= STATUS_MS) {
    m.lastStatus = ms;

    printStatus(d);
  }

  if (m.gotData &&
      uint32_t(ms - m.lastPerf) >= PERF_MS) {

    m.lastPerf = ms;

    printPerformance(d);
  }

  // --------------------------------------------------------------------------
  // FAULT MONITOR
  // --------------------------------------------------------------------------

  if (d.faultSeq != m.lastFaultSeq) {
    m.lastFaultSeq = d.faultSeq;

    Serial.printf(
        "E,%lu,%lu,%s,%u,%u,"
        "%.1f,%.1f,%.1f,%.0f,%.3f,%d,%.3f\n",

        (unsigned long)d.faultSeq,
        (unsigned long)d.faultAtMs,

        d.faultWhy ? d.faultWhy : "-",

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

    if (d.faultWhy &&
        !strncmp(d.faultWhy, "TRACK", 5)) {

      Serial.println("I,TIP: PERIKSA TRACK DAN SPAN");
    }
  }

  // --------------------------------------------------------------------------
  // SWING RETRY MONITOR
  // --------------------------------------------------------------------------

  if (d.swAttempts != m.lastAttempts) {
    m.lastAttempts = d.swAttempts;

    if (d.swAttempts) {
      Serial.printf(
          "I,SWING COBA LAGI #%u: %s "
          "(pos=%.1f%% sudut=%.1f)\n",

          unsigned(d.swAttempts),

          d.swRetryWhy ? d.swRetryWhy : "-",

          double(d.rPos),
          double(d.rTheta)
      );
    }
  }

  // --------------------------------------------------------------------------
  // TRACK END MONITOR
  // --------------------------------------------------------------------------

  if (d.tEndSeq != m.lastTEndSeq) {
    m.lastTEndSeq = d.tEndSeq;

    Serial.printf(
        "I,UJUNG %s: %s count=%d "
        "gerak=%d laju=%.0f\n",

        d.tEndStep == T_LEFT ? "KIRI" : "KANAN",

        d.tEndWhy ? d.tEndWhy : "-",

        d.tEndCount,
        d.tEndMoved,

        double(d.tEndCruise)
    );
  }

  // --------------------------------------------------------------------------
  // AUTOMATIC TRIM MONITOR
  // --------------------------------------------------------------------------

  if (m.lastPage == BALANCING &&
      d.page != BALANCING &&
      d.page != SWINGING &&
      fabsf(d.trim) >= 0.3f) {

    Serial.printf(
        "I,TRIM OTOMATIS=%+.2f deg (TRIM lalu SAVE)\n",
        double(d.trim)
    );
  }

  m.lastPage = d.page;

  // --------------------------------------------------------------------------
  // SAVE TRACK SPAN
  // --------------------------------------------------------------------------

  if (m.gotData &&
      uint32_t(ms - m.lastSpanTryMs) >= 1000 &&
      (d.savedSpan != m.nvsSpan ||
       d.savedSign != m.nvsSign) &&
      !d.motorOn &&
      (d.page == MENU ||
       d.page == LIVE ||
       d.page == CONFIRM ||
       d.page == TRACKM)) {

    if (beginIdleWrite()) {
      Data latest = {};

      bool haveData =
          xQueuePeek(
              telemetry, &latest, 0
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
        m.nvsSpan = latest.savedSpan;
        m.nvsSign = latest.savedSign;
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

  if (d.calFailSeq != m.lastCalFailSeq) {
    m.lastCalFailSeq = d.calFailSeq;

    const AngleCal &a = d.draft;

    Serial.printf(
        "I,CAL DITOLAK (langkah %u): %s "
        "| ADC=%d | 0=%ld +30=%ld -30=%ld "
        "+60=%ld -60=%ld\n",

        unsigned(d.step),

        d.calWhy ? d.calWhy : "-",

        d.adc,

        long(a.adc[0]),
        long(a.adc[1]),
        long(a.adc[2]),
        long(a.adc[3]),
        long(a.adc[4])
    );
  }

  if (m.lastStep != d.step ||
      m.lastGeneration != d.active.generation) {

    m.lastStep = d.step;
    m.lastGeneration = d.active.generation;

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

  if (m.lastTrackOK != d.trackOK) {
    m.lastTrackOK = d.trackOK;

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
        if (d.menu == MODE_BAL ||
            d.menu == MODE_SWING) {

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

  if (uint32_t(ms - m.lastOLED) >= oledPeriod) {
    m.lastOLED = ms;

    drawDisplay(
        d,
        m.params,
        ms,
        ms - m.menuSince
    );
  }

  // --------------------------------------------------------------------------
  // SECOND TELEMETRY DRAIN
  // --------------------------------------------------------------------------
  //
  // Pengosongan tambahan setelah operasi OLED.
  // Mengurangi penumpukan data selama update I2C.
  // --------------------------------------------------------------------------

  drainTelemetry();

  // --------------------------------------------------------------------------
  // MONITOR TASK DELAY
  // --------------------------------------------------------------------------
  //
  // Sebelumnya 10 ms.
  // Sekarang 2 ms untuk target telemetri 500 Hz.
  //
  // Tidak menentukan periode PID.
  // --------------------------------------------------------------------------

  vTaskDelay(pdMS_TO_TICKS(2));
}

// ============================================================================
// 26. MONITOR TASK ENTRY - CORE 0
// ============================================================================

void monitorTask(void *) {
  static MonitorCtx m;

  monitorInit(m);

  for (;;)
    monitorStep(m);
}