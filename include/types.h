
#pragma once

#include "config.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ============================================================================
// LIVE TUNING PARAMETERS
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

  // Harus tetap di akhir untuk migrasi parameter V3
  float posKi;
};

struct ParamInfo {
  const char *name;
  float Params::*field;
  float lo, hi;
};

// ============================================================================
// NVS PARAMETER STORAGE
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

// Layout parameter versi lama, tanpa posKi
struct ParamBlobV3 {
  uint32_t magic, version;
  float p[sizeof(Params) / sizeof(float) - 1];
  uint32_t crc;
};

// Penyimpanan panjang lintasan cart
struct SpanRec {
  uint32_t magic, version;
  int32_t span, sign;
  uint32_t crc;
};

// ============================================================================
// CALIBRATION DATA
// ============================================================================

// Kalibrasi sudut V2
struct AngleCal {
  uint32_t magic, version, generation;

  // 0, +30, -30, +60, -60, -90, +90, 180
  int32_t adc[8];

  uint32_t crc;
};

// Kalibrasi V1 untuk migrasi data lama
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
// ANGLE MAPPING
// ============================================================================

struct AngleMap {
  bool ok, swingOK, bottomVisible;

  int sigma, n;

  float ang[9], key[9];
  float edgeLo, edgeHi;

  const char *why;
};

// ============================================================================
// ANGLE ESTIMATOR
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
// BUTTON DEBOUNCE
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
// STATE MACHINE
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
  TRACKM
};

// ============================================================================
// MENU MODE
// ============================================================================

enum ModeItem : uint8_t {
  MODE_CAL = 0,
  MODE_BAL = 1,
  MODE_SWING = 2,
  MODE_TRACK = 3,
  MODE_TRACKM = 4,
  MODE_COUNT = 5
};

// ============================================================================
// TRACK MEASUREMENT STATE
// ============================================================================

enum TrackStep : uint8_t {
  T_IDLE,
  T_LEFT,
  T_PAUSE,
  T_RIGHT
};

// ============================================================================
// SWING UP STATE
// ============================================================================

enum SwingPhase : uint8_t {
  SW_NONE,
  SW_KICK,
  SW_PUMP,
  SW_REC
};

// ============================================================================
// SENSOR SAMPLE
// ============================================================================

struct Sample {
  int adc, count;

  float dt;
  uint32_t ms;

  bool encOK;
  bool timingOK;
  bool limitL;
  bool limitR;
};

// ============================================================================
// SYSTEM MONITORING DATA
// ============================================================================

struct Data {
  Page page;

  uint8_t menu, step, trackStep, swPhase;

  int adc, count, pwm, exc;

  float rawPWM, angleTarget;
  float theta, omega, rawTheta, energy;
  float pos, vel, dtMs, homeProgress;

  bool thetaOK, rawOK, calibrated;
  bool mapOK, swingMapOK, bottomVisible;

  bool trackOK, referenced, encOK;
  bool adcOK, ready, motorOn;

  float edgeLo, edgeHi, span;

  int trackLeft, trackRight, trackSign;

  const char *status;
  const char *reason;
  const char *mapWhy;

  AngleCal active, draft;

  // ==========================================================================
  // FAULT LOGGING
  // ==========================================================================

  uint32_t faultSeq, faultAtMs;

  const char *calWhy;
  uint32_t calFailSeq;

  const char *faultWhy;

  uint8_t fMenu, fPhase;

  int fPwm;

  float fPos, fVel;
  float fTheta, fOmega;
  float fEnergy, swMaxE;

  // ==========================================================================
  // AUTOMATIC TRIM
  // ==========================================================================

  float trim;

  // ==========================================================================
  // SWING RECOVERY
  // ==========================================================================

  uint16_t swAttempts;

  const char *swRetryWhy;

  float rPos, rTheta;

  // ==========================================================================
  // SAVED TRACK SPAN
  // ==========================================================================

  int32_t savedSpan, savedSign;

  bool spanUsed;

  // ==========================================================================
  // TRACK DIAGNOSTIC
  // ==========================================================================

  uint32_t tEndSeq;

  const char *tEndWhy;

  int tEndCount, tEndMoved;

  float tEndCruise;

  uint8_t tEndStep;
};

// ============================================================================
// TELEMETRY ROW
// ============================================================================

struct TelemRow {
  uint32_t seq, us;

  uint8_t page, menu, phase, flags;

  int adc, count, pwm, exc;

  float theta, omega, raw;
  float pos, vel;
  float u, target;
  float energy, dtMs;
};

// ============================================================================
// TELEMETRY BIT FLAGS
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
// CORE 1 - CONTROL CONTEXT
// ============================================================================

class Controller;

struct ControlCtx {
  Controller *c = nullptr;

  Button startBtn, stopBtn;

  bool armed = false;
  bool startPending = false;
  bool stopPending = false;
  bool blocked = false;

  TickType_t wake = 0;

  uint32_t prevUs = 0;
  uint32_t seq = 0;
  uint32_t dropped = 0;
};

// ============================================================================
// CORE 0 - MONITOR CONTEXT
// ============================================================================

struct MonitorCtx {
  uint32_t lastStatus = 0;
  uint32_t lastOLED = 0;
  uint32_t menuSince = 0;
  uint32_t lastCharMs = 0;

  int lastMenu = -1;
  int lastStep = -1;

  uint32_t lastGeneration = 0xFFFFFFFFu;

  bool lastTrackOK = false;

  char line[72];
  int lineLen = 0;

  Params params;
  Data d;

  uint32_t lastFaultSeq = 0;
  uint32_t lastCalFailSeq = 0;

  uint16_t lastAttempts = 0;

  uint32_t lastTEndSeq = 0;

  int lastPage = -1;

  int32_t nvsSpan = 0;
  int32_t nvsSign = 0;

  bool gotData = false;
};
