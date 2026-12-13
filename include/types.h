
#pragma once

#include "config.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ============================================================================
// IP570 V9 HARDWARE OPTIMIZED
// DATA STRUCTURES
// ============================================================================

// ============================================================================
// 01. CONTROLLER PARAMETERS
// ============================================================================

struct Params {

  // Inner loop PID sudut
  float kp, ki, kd;

  // Outer loop posisi
  float posKp, posKd;
  float posMaxTilt, posTiltRate;

  // Friction compensation
  float fricPwm, fricWidth, fricHz;

  // Sensor filter
  float angleHz, omegaHz, velHz;

  // Track measurement
  float seekPwm;

  // Swing Up
  float swKe, swEref;
  float swKx, swKv;
  float swPwmMax;
  float swPumpMin;
  float swKickPwm;

  float swCapDeg;
  float swCapDps;
  float swCapKd;

  float swSoftPct;
  float swLimitPct;
  float swL;

  // PRBS excitation
  float excPwm;

  // Angle zero offset
  float zoff;

  // Position integral
  // Wajib tetap di akhir untuk kompatibilitas NVS
  float posKi;
};

struct ParamInfo {

  const char *name;

  float Params::*field;

  float lo;
  float hi;
};

struct ParamBlob {

  uint32_t magic;
  uint32_t version;

  Params p;

  uint32_t crc;
};

static_assert(
    sizeof(Params) == 30 * sizeof(float),
    "Params layout invalid"
);
// Kompatibilitas parameter NVS versi 3

struct ParamBlobV3 {

  uint32_t magic;
  uint32_t version;

  float p[
    sizeof(Params) / sizeof(float) - 1
  ];

  uint32_t crc;
};

// ============================================================================
// 02. TRACK STORAGE
// ============================================================================

struct SpanRec {

  uint32_t magic;
  uint32_t version;

  int32_t span;
  int32_t sign;

  uint32_t crc;
};

// ============================================================================
// 03. ANGLE CALIBRATION
// ============================================================================

struct AngleCal {

  uint32_t magic;
  uint32_t version;
  uint32_t generation;

  // 0, +30, -30, +60, -60, -90, +90, 180
  int32_t adc[8];

  uint32_t crc;
};

// Format kalibrasi lama untuk migrasi NVS.

struct CalibrationV1 {

  uint32_t magic;
  uint32_t version;
  uint32_t generation;

  int32_t adc[8];

  int32_t left;
  int32_t right;

  uint32_t crc;
};

struct StorageResult {

  AngleCal cal;

  bool ok;
};

struct BootInfo {

  AngleCal cal;

  bool calOK;

  Params params;

  bool paramsNVS;

  int32_t span;
  int32_t spanSign;
};

// ============================================================================
// 04. PID TUNING
// ============================================================================

constexpr float PID_KP_STEP = 5.0f;
constexpr float PID_KI_STEP = 0.1f;
constexpr float PID_KD_STEP = 0.1f;

constexpr uint32_t PID_HOLD_MS = 1000;

enum PidField : uint8_t {

  PID_KP = 0,
  PID_KI = 1,
  PID_KD = 2,

  PID_FIELD_COUNT = 3
};

enum PidGesture : uint8_t {

  PID_GESTURE_IDLE,
  PID_GESTURE_START,
  PID_GESTURE_STOP,
  PID_GESTURE_RELEASE
};

struct PidTuneResult {

  Params params;

  bool ok;
};

// ============================================================================
// 05. ANGLE MAPPING
// ============================================================================

struct AngleMap {

  bool ok;
  bool swingOK;
  bool bottomVisible;

  int sigma;
  int n;

  float ang[9];
  float key[9];

  float edgeLo;
  float edgeHi;

  const char *why;
};

// ============================================================================
// 06. ANGLE ESTIMATOR
// ============================================================================

struct AngleEstimator {

  bool tracking = false;
  bool rawOK = false;
  bool lostValid = false;

  float raw = 0;
  float theta = 0;
  float omega = 0;

  int miss = 0;
  int acq = 0;

  float acqPrev = 0;
  float acqFirst = 0;

  uint32_t acqStartMs = 0;
  uint32_t lostMs = 0;

  float lostTheta = 0;
  float lostOmega = 0;

  void reset(uint32_t ms) {

    tracking = false;
    lostValid = false;

    miss = 0;
    acq = 0;

    omega = 0;

    lostMs = ms;
  }

  void update(
    const AngleMap &m,
    int adc,
    float dt,
    bool timingOK,
    uint32_t ms,
    float aHz,
    float wHz,
    float zoff
  );
};

// ============================================================================
// 07. PUSH BUTTON
// ============================================================================

struct Button {

  bool raw = false;
  bool down = false;

  bool pressed = false;
  bool released = false;

  uint32_t changed = 0;

  void update(
    bool value,
    uint32_t now
  ) {

    pressed = false;
    released = false;

    if (value != raw) {

      raw = value;
      changed = now;
    }

    if (down != raw &&
        uint32_t(now - changed) >= DEBOUNCE_MS) {

      down = raw;

      pressed = down;
      released = !down;
    }
  }
};

// ============================================================================
// 08. SYSTEM PAGES
// ============================================================================

// Urutan enum lama dipertahankan
// agar kode halaman pada serial tetap kompatibel.

enum Page : uint8_t {

  MENU = 0,

  CAL_ANGLE,
  SAVING,
  CONFIRM,

  TRACK,
  HOMING,
  SETTLING,

  LIVE,
  BALANCING,
  SWINGING,

  TRACKM,

  PID_TUNE,
  PID_SAVING
};

// ============================================================================
// 09. MENU ITEMS
// ============================================================================

enum ModeItem : uint8_t {

  MODE_CAL = 0,

  MODE_BAL = 1,
  MODE_SWING = 2,

  MODE_TRACK = 3,
  MODE_TRACKM = 4,

  MODE_PID = 5,

  MODE_COUNT = 6
};

// ============================================================================
// 10. TRACK AND SWING STATE
// ============================================================================

enum TrackStep : uint8_t {

  T_IDLE,
  T_LEFT,
  T_PAUSE,
  T_RIGHT
};

enum SwingPhase : uint8_t {

  SW_NONE,
  SW_KICK,
  SW_PUMP,
  SW_REC
};

// ============================================================================
// 11. ADC DMA RESULT - NEW V9
// ============================================================================

struct AdcReading {

  // Hasil trimmed mean 12-bit.
  int value = 0;

  // Data berhasil diperoleh dan cukup baru.
  bool valid = false;

  // Sampel baru tersedia sejak pembacaan sebelumnya.
  bool fresh = false;

  // Terjadi overflow DMA.
  bool overflow = false;

  // Waktu akuisisi data terakhir.
  uint32_t timestampUs = 0;

  // Umur data saat digunakan controller.
  uint32_t ageUs = UINT32_MAX;

  // Jumlah sampel yang tersedia untuk filter.
  uint32_t sampleCount = 0;

  // Statistik akuisisi kumulatif.
  uint32_t totalSamples = 0;

  uint32_t overflowCount = 0;

  uint32_t readErrors = 0;
};

// ============================================================================
// 12. CONTROL SAMPLE
// ============================================================================

struct Sample {

  // Sensor
  int adc;
  int count;

  // Timing
  float dt;

  uint32_t ms;

  // Validitas sensor dan timing
  bool encOK;
  bool timingOK;

  // Limit switch
  bool limitL;
  bool limitR;

  // --------------------------------------------------------------------------
  // V9 ADC DMA
  // --------------------------------------------------------------------------

  bool adcDataOK = false;

  bool adcFresh = false;

  bool adcOverflow = false;

  uint32_t adcAgeUs = UINT32_MAX;

  // --------------------------------------------------------------------------
  // V9 HARDWARE TIMER
  // --------------------------------------------------------------------------

  uint32_t us = 0;

  bool timerOK = false;

  // Timing stabil selama interval yang ditentukan.
  bool timingStable = false;

  // Jumlah trigger kontrol yang terlewat.
  uint32_t missedTicks = 0;
};

// ============================================================================
// 13. MAIN CONTROLLER DATA
// ============================================================================

struct Data {

  // --------------------------------------------------------------------------
  // SYSTEM STATE
  // --------------------------------------------------------------------------

  Page page;

  uint8_t menu;
  uint8_t step;
  uint8_t trackStep;
  uint8_t swPhase;

  // --------------------------------------------------------------------------
  // SENSOR AND MOTOR
  // --------------------------------------------------------------------------

  int adc;
  int count;
  int pwm;
  int exc;

  float rawPWM;
  float angleTarget;

  // --------------------------------------------------------------------------
  // PENDULUM
  // --------------------------------------------------------------------------

  float theta;
  float omega;
  float rawTheta;
  float energy;

  // --------------------------------------------------------------------------
  // CART POSITION
  // --------------------------------------------------------------------------

  float pos;
  float vel;

  float dtMs;

  float homeProgress;

  // --------------------------------------------------------------------------
  // SENSOR VALIDITY
  // --------------------------------------------------------------------------

  bool thetaOK;
  bool rawOK;

  bool calibrated;
  bool mapOK;
  bool swingMapOK;
  bool bottomVisible;

  bool trackOK;
  bool referenced;

  bool encOK;
  bool adcOK;

  bool ready;
  bool motorOn;

  // --------------------------------------------------------------------------
  // TRACK MAPPING
  // --------------------------------------------------------------------------

  float edgeLo;
  float edgeHi;

  float span;

  int trackLeft;
  int trackRight;
  int trackSign;

  // --------------------------------------------------------------------------
  // SYSTEM STATUS
  // --------------------------------------------------------------------------

  const char *status;
  const char *reason;
  const char *mapWhy;

  // --------------------------------------------------------------------------
  // CALIBRATION
  // --------------------------------------------------------------------------

  AngleCal active;
  AngleCal draft;

  const char *calWhy;

  uint32_t calFailSeq;

  // --------------------------------------------------------------------------
  // FAULT DIAGNOSTICS
  // --------------------------------------------------------------------------

  uint32_t faultSeq;
  uint32_t faultAtMs;

  const char *faultWhy;

  uint8_t fMenu;
  uint8_t fPhase;

  int fPwm;

  float fPos;
  float fVel;
  float fTheta;
  float fOmega;
  float fEnergy;

  float swMaxE;

  // --------------------------------------------------------------------------
  // AUTOMATIC TRIM
  // --------------------------------------------------------------------------

  float trim;

  // --------------------------------------------------------------------------
  // SWING RECOVERY
  // --------------------------------------------------------------------------

  uint16_t swAttempts;

  const char *swRetryWhy;

  float rPos;
  float rTheta;

  // --------------------------------------------------------------------------
  // TRACK STORAGE
  // --------------------------------------------------------------------------

  int32_t savedSpan;
  int32_t savedSign;

  bool spanUsed;

  // --------------------------------------------------------------------------
  // TRACK DIAGNOSTICS
  // --------------------------------------------------------------------------

  uint32_t tEndSeq;

  const char *tEndWhy;

  int tEndCount;
  int tEndMoved;

  float tEndCruise;

  uint8_t tEndStep;

  // --------------------------------------------------------------------------
  // PID TUNING
  // --------------------------------------------------------------------------

  float pidKp;
  float pidKi;
  float pidKd;

  uint8_t pidField;

  // --------------------------------------------------------------------------
  // EXISTING PERFORMANCE DIAGNOSTICS
  // --------------------------------------------------------------------------

  uint32_t execMaxUs;
  uint32_t jitterMaxUs;

  uint32_t overruns;
  uint32_t timingFaults;

  uint32_t telemDropped;

  // --------------------------------------------------------------------------
  // V9 REAL-TIME DIAGNOSTICS
  // --------------------------------------------------------------------------

  // Timing aktual.
  uint32_t controlIntervalUs;

  uint32_t controlExecUs;

  uint32_t controlJitterUs;

  // Timer hardware.
  bool timerOK;

  bool timingStable;

  uint32_t timerMissedTicks;

  uint32_t timerTimeouts;

  // Frekuensi aktual loop.
  float controlHzActual;

  // --------------------------------------------------------------------------
  // V9 ADC DMA DIAGNOSTICS
  // --------------------------------------------------------------------------

  bool adcDataOK;

  bool adcFresh;

  bool adcOverflow;

  uint32_t adcAgeUs;

  uint32_t adcTotalSamples;

  uint32_t adcOverflows;

  uint32_t adcReadErrors;

  // --------------------------------------------------------------------------
  // V9 MOTOR OUTPUT DIAGNOSTICS
  // --------------------------------------------------------------------------

  // Perintah PWM sebelum pembatas output.
  float pwmCommand;

  // PWM kontrol yang benar-benar diterapkan
  // dalam satuan legacy +/-1023.
  float pwmApplied;

  // Duty hardware bertanda +/-2047.
  int pwmHardware;

  // Besar duty cycle aktual: 0 - 100%.
  float pwmDutyPct;
};

// ============================================================================
// 14. SERIAL TELEMETRY
// ============================================================================

// Format lama dipertahankan agar kompatibel
// dengan pendulum_monitor.py.

struct TelemRow {

  uint32_t seq;
  uint32_t us;

  uint8_t page;
  uint8_t menu;
  uint8_t phase;
  uint8_t flags;

  int adc;
  int count;
  int pwm;
  int exc;

  float theta;
  float omega;
  float raw;

  float pos;
  float vel;

  float u;
  float target;

  float energy;
  float dtMs;
};

// ============================================================================
// 15. TELEMETRY FLAGS
// ============================================================================

constexpr uint8_t F_THETA = 1;

constexpr uint8_t F_RAW = 2;

constexpr uint8_t F_REF = 4;

constexpr uint8_t F_ENC = 8;

constexpr uint8_t F_TIME = 16;

constexpr uint8_t F_CAL = 32;

constexpr uint8_t F_TRACK = 64;

constexpr uint8_t F_MOTOR = 128;

// ============================================================================
// 16. CONTROL TASK CONTEXT - CORE 1
// ============================================================================

class Controller;

struct ControlCtx {

  Controller *c = nullptr;

  // --------------------------------------------------------------------------
  // PUSH BUTTON
  // --------------------------------------------------------------------------

  Button startBtn;
  Button stopBtn;

  bool armed = false;

  bool startPending = false;
  bool stopPending = false;

  bool blocked = false;

  // --------------------------------------------------------------------------
  // PID TUNING GESTURES
  // --------------------------------------------------------------------------

  PidGesture pidGesture = PID_GESTURE_IDLE;

  uint32_t pidPressMs = 0;

  // --------------------------------------------------------------------------
  // EXISTING SCHEDULER CONTEXT
  // --------------------------------------------------------------------------

  TickType_t wake = 0;

  uint32_t prevUs = 0;

  uint32_t seq = 0;
  uint32_t dropped = 0;

  uint32_t nextTelemUs = 0;

  // --------------------------------------------------------------------------
  // EXISTING PERFORMANCE STATISTICS
  // --------------------------------------------------------------------------

  uint32_t execMaxUs = 0;

  uint32_t jitterMaxUs = 0;

  uint32_t overruns = 0;

  uint32_t timingFaults = 0;

  // --------------------------------------------------------------------------
  // V9 TIMER SCHEDULER
  // --------------------------------------------------------------------------

  bool timerStarted = false;

  bool timingStable = false;

  bool timingTracking = false;

  uint32_t timingStableSinceMs = 0;

  uint32_t timerMissedTicks = 0;

  uint32_t timerTimeouts = 0;

  uint32_t lastTimerSequence = 0;

  uint32_t intervalUs = 0;

  uint32_t execUs = 0;

  uint32_t jitterUs = 0;

  // --------------------------------------------------------------------------
  // V9 CONTROL FREQUENCY MEASUREMENT
  // --------------------------------------------------------------------------

  uint32_t perfWindowStartUs = 0;

  uint32_t perfWindowCycles = 0;

  float controlHzActual = 0;

  // --------------------------------------------------------------------------
  // V9 ADC DMA STATE
  // --------------------------------------------------------------------------

  AdcReading adcReading = {};

  uint32_t adcInvalidCycles = 0;

  uint32_t adcStaleCycles = 0;

  // --------------------------------------------------------------------------
  // V9 PWM DIAGNOSTICS
  // --------------------------------------------------------------------------

  float pwmCommand = 0;

  float pwmApplied = 0;

  int pwmHardware = 0;
};

// ============================================================================
// 17. MONITOR TASK CONTEXT - CORE 0
// ============================================================================

struct MonitorCtx {

  // --------------------------------------------------------------------------
  // UPDATE INTERVAL
  // --------------------------------------------------------------------------

  uint32_t lastStatus = 0;

  uint32_t lastOLED = 0;

  uint32_t menuSince = 0;

  uint32_t lastCharMs = 0;

  uint32_t lastPerf = 0;

  uint32_t lastSpanTryMs = 0;

  // --------------------------------------------------------------------------
  // MENU AND CALIBRATION
  // --------------------------------------------------------------------------

  int lastMenu = -1;

  int lastStep = -1;

  uint32_t lastGeneration = 0xFFFFFFFFu;

  bool lastTrackOK = false;

  // --------------------------------------------------------------------------
  // SERIAL COMMAND
  // --------------------------------------------------------------------------

  char line[72];

  int lineLen = 0;

  // --------------------------------------------------------------------------
  // PARAMETER AND TELEMETRY
  // --------------------------------------------------------------------------

  Params params;

  Data d;

  // --------------------------------------------------------------------------
  // FAULT MONITORING
  // --------------------------------------------------------------------------

  uint32_t lastFaultSeq = 0;

  uint32_t lastCalFailSeq = 0;

  uint16_t lastAttempts = 0;

  uint32_t lastTEndSeq = 0;

  int lastPage = -1;

  // --------------------------------------------------------------------------
  // NVS TRACK SPAN
  // --------------------------------------------------------------------------

  int32_t nvsSpan = 0;

  int32_t nvsSign = 0;

  bool gotData = false;

  // --------------------------------------------------------------------------
  // V9 HARDWARE PERFORMANCE MONITORING
  // --------------------------------------------------------------------------

  uint32_t lastTimerMissedTicks = 0;

  uint32_t lastTimerTimeouts = 0;

  uint32_t lastAdcOverflows = 0;

  uint32_t lastAdcReadErrors = 0;

  uint32_t lastTimingFaults = 0;

  uint32_t lastOverruns = 0;
};
