
#pragma once

#include "config.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ============================================================================
// 01. LIVE TUNING PARAMETERS
// ============================================================================

struct Params {

  float kp, ki, kd;

  float posKp, posKd, posMaxTilt, posTiltRate;

  float fricPwm, fricWidth, fricHz;

  float angleHz, omegaHz, velHz;

  float seekPwm;

  float swKe, swEref, swKx, swKv;
  float swPwmMax, swPumpMin, swKickPwm;

  float swCapDeg, swCapDps, swCapKd;
  float swSoftPct, swLimitPct, swL;

  float excPwm;

  float zoff;

  // Tetap di akhir untuk kompatibilitas NVS V3
  float posKi;
};

struct ParamInfo {

  const char *name;

  float Params::*field;

  float lo, hi;
};

// ============================================================================
// 02. NVS PARAMETER STORAGE
// ============================================================================

struct ParamBlob {

  uint32_t magic, version;

  Params p;

  uint32_t crc;
};

static_assert(
    sizeof(Params) % sizeof(float) == 0,
    "Params harus float semua"
);

struct ParamBlobV3 {

  uint32_t magic, version;

  float p[
      sizeof(Params) / sizeof(float) - 1
  ];

  uint32_t crc;
};

struct SpanRec {

  uint32_t magic, version;

  int32_t span, sign;

  uint32_t crc;
};

// ============================================================================
// 03. ANGLE CALIBRATION
// ============================================================================

struct AngleCal {

  uint32_t magic, version, generation;

  int32_t adc[8];

  uint32_t crc;
};

struct CalibrationV1 {

  uint32_t magic, version, generation;

  int32_t adc[8];

  int32_t left, right;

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

  int32_t span, spanSign;
};

// ============================================================================
// NEW - PID TUNING SAVE RESULT
// ============================================================================

// Hasil penyimpanan parameter dari Core 0
// dikirim kembali ke Core 1.

struct PidTuneResult {

  Params params;

  bool ok;
};

// ============================================================================
// 04. ADC TO ANGLE MAPPING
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
// 05. ANGLE ESTIMATOR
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

    tracking = lostValid = false;

    miss = acq = 0;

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
// 06. BUTTON DEBOUNCE
// ============================================================================

struct Button {

  bool raw = false;
  bool down = false;

  bool pressed = false;
  bool released = false;

  uint32_t changed = 0;

  void update(bool value, uint32_t now) {

    pressed = released = false;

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
// 07. STATE MACHINE
// ============================================================================

enum Page : uint8_t {

  MENU,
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

  // NEW - PID TUNING
  PID_TUNE,
  PID_SAVING
};

enum ModeItem : uint8_t {

  MODE_CAL = 0,
  MODE_BAL = 1,
  MODE_SWING = 2,
  MODE_TRACK = 3,
  MODE_TRACKM = 4,

  // NEW - MODE 6
  MODE_PID = 5,

  MODE_COUNT = 6
};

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
// NEW - PID PARAMETER SELECTION
// ============================================================================

enum PidField : uint8_t {

  PID_KP = 0,
  PID_KI = 1,
  PID_KD = 2,

  PID_FIELD_COUNT = 3
};

// ============================================================================
// NEW - PID TUNING BUTTON GESTURE
// ============================================================================

enum PidGesture : uint8_t {

  PID_GESTURE_IDLE = 0,
  PID_GESTURE_START,
  PID_GESTURE_STOP,
  PID_GESTURE_RELEASE
};

// Long press duration
constexpr uint32_t PID_HOLD_MS = 1000;

// Parameter adjustment steps
constexpr float PID_KP_STEP = 5.0f;
constexpr float PID_KI_STEP = 0.1f;
constexpr float PID_KD_STEP = 0.1f;

// ============================================================================
// 08. REAL-TIME SENSOR SAMPLE
// ============================================================================

struct Sample {

  int adc;
  int count;

  float dt;

  uint32_t ms;

  bool encOK;
  bool timingOK;

  bool limitL;
  bool limitR;
};

// ============================================================================
// 09. CONTROLLER DATA
// ============================================================================

struct Data {

  Page page;

  uint8_t menu;
  uint8_t step;
  uint8_t trackStep;
  uint8_t swPhase;

  // Sensor and motor data
  int adc;
  int count;
  int pwm;
  int exc;

  float rawPWM;
  float angleTarget;

  // Pendulum data
  float theta;
  float omega;
  float rawTheta;
  float energy;

  // Cart data
  float pos;
  float vel;
  float dtMs;
  float homeProgress;

  // Angle status
  bool thetaOK;
  bool rawOK;
  bool calibrated;
  bool mapOK;
  bool swingMapOK;
  bool bottomVisible;

  // System status
  bool trackOK;
  bool referenced;
  bool encOK;
  bool adcOK;
  bool ready;
  bool motorOn;

  // Track boundaries
  float edgeLo;
  float edgeHi;
  float span;

  int trackLeft;
  int trackRight;
  int trackSign;

  // Status messages
  const char *status;
  const char *reason;
  const char *mapWhy;

  // Calibration
  AngleCal active;
  AngleCal draft;

  // ==========================================================================
  // FAULT DIAGNOSTICS
  // ==========================================================================

  uint32_t faultSeq;
  uint32_t faultAtMs;

  const char *calWhy;

  uint32_t calFailSeq;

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

  // ==========================================================================
  // AUTOMATIC TRIM
  // ==========================================================================

  float trim;

  // ==========================================================================
  // SWING RECOVERY
  // ==========================================================================

  uint16_t swAttempts;

  const char *swRetryWhy;

  float rPos;
  float rTheta;

  // ==========================================================================
  // TRACK STORAGE
  // ==========================================================================

  int32_t savedSpan;
  int32_t savedSign;

  bool spanUsed;

  // ==========================================================================
  // TRACK DIAGNOSTICS
  // ==========================================================================

  uint32_t tEndSeq;

  const char *tEndWhy;

  int tEndCount;
  int tEndMoved;

  float tEndCruise;

  uint8_t tEndStep;

  // ==========================================================================
  // REAL-TIME PERFORMANCE MONITORING
  // ==========================================================================

  uint32_t execMaxUs;
  uint32_t jitterMaxUs;

  uint32_t overruns;
  uint32_t timingFaults;

  uint32_t telemDropped;

  // ==========================================================================
  // NEW - OLED PID TUNING DATA
  // ==========================================================================

  // Nilai sementara yang sedang diedit.
  // Belum mengubah PID aktif sampai SAVE berhasil.

  float pidKp;
  float pidKi;
  float pidKd;

  // Parameter yang sedang dipilih
  uint8_t pidField;
};

// ============================================================================
// 10. SERIAL TELEMETRY DATA
// ============================================================================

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

// Telemetry flags

constexpr uint8_t F_THETA = 1;
constexpr uint8_t F_RAW   = 2;
constexpr uint8_t F_REF   = 4;
constexpr uint8_t F_ENC   = 8;
constexpr uint8_t F_TIME  = 16;
constexpr uint8_t F_CAL   = 32;
constexpr uint8_t F_TRACK = 64;
constexpr uint8_t F_MOTOR = 128;

// ============================================================================
// 11. CORE 1 - REAL-TIME CONTROL CONTEXT
// ============================================================================

class Controller;

struct ControlCtx {

  Controller *c = nullptr;

  Button startBtn;
  Button stopBtn;

  bool armed = false;

  bool startPending = false;
  bool stopPending = false;

  bool blocked = false;

  // FreeRTOS scheduling

  TickType_t wake = 0;

  uint32_t prevUs = 0;
  uint32_t seq = 0;
  uint32_t dropped = 0;

  // Independent telemetry scheduling

  uint32_t nextTelemUs = 0;

  // Performance monitoring

  uint32_t execMaxUs = 0;
  uint32_t jitterMaxUs = 0;

  uint32_t overruns = 0;
  uint32_t timingFaults = 0;

  // ==========================================================================
  // NEW - PID TUNING BUTTON CONTROL
  // ==========================================================================

  uint32_t pidPressMs = 0;

  PidGesture pidGesture = PID_GESTURE_RELEASE;
};

// ============================================================================
// 12. CORE 0 - MONITORING CONTEXT
// ============================================================================

struct MonitorCtx {

  uint32_t lastStatus = 0;
  uint32_t lastOLED = 0;

  uint32_t menuSince = 0;
  uint32_t lastCharMs = 0;

  uint32_t lastPerf = 0;
  uint32_t lastSpanTryMs = 0;

  // OLED state

  int lastMenu = -1;
  int lastStep = -1;

  uint32_t lastGeneration = 0xFFFFFFFFu;

  bool lastTrackOK = false;

  // Serial command buffer

  char line[72];

  int lineLen = 0;

  // Parameters and controller data

  Params params;

  Data d;

  // Fault monitoring

  uint32_t lastFaultSeq = 0;
  uint32_t lastCalFailSeq = 0;

  uint16_t lastAttempts = 0;

  uint32_t lastTEndSeq = 0;

  int lastPage = -1;

  // NVS track synchronization

  int32_t nvsSpan = 0;
  int32_t nvsSign = 0;

  bool gotData = false;
};
