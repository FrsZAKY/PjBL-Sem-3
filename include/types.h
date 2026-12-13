
#pragma once

#include "config.h"

#include <Arduino.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ============================================================================
// IP570 V9.1 - OPTIMIZED ORIGINAL LOGIC
//
// Original V8 Data Structures
// V9 Hardware Diagnostics
// PID Tuning + NVS Compatibility
// ============================================================================


// ============================================================================
// 01. CONTROLLER PARAMETERS - ORIGINAL V8
// ============================================================================

// Urutan parameter tidak boleh diubah.
// Digunakan untuk penyimpanan NVS
// dan kompatibilitas parameter lama.

struct Params {

  // Inner loop PID.

  float kp;
  float ki;
  float kd;

  // Outer loop position controller.

  float posKp;
  float posKd;
  float posMaxTilt;
  float posTiltRate;

  // Continuous friction compensation.

  float fricPwm;
  float fricWidth;
  float fricHz;

  // Sensor filters.

  float angleHz;
  float omegaHz;
  float velHz;

  // Track measurement.

  float seekPwm;

  // Energy-based Swing Up.

  float swKe;
  float swEref;
  float swKx;
  float swKv;
  float swPwmMax;
  float swPumpMin;
  float swKickPwm;

  // Swing capture.

  float swCapDeg;
  float swCapDps;
  float swCapKd;
  float swSoftPct;
  float swLimitPct;
  float swL;

  // PRBS excitation.

  float excPwm;

  // Angle zero offset.

  float zoff;

  // Automatic position trim.
  //
  // HARUS tetap berada di akhir
  // untuk kompatibilitas migrasi NVS.

  float posKi;
};

// Validasi ukuran float ESP32.

static_assert(
    sizeof(float) == 4,
    "Float size invalid"
);

// FIX: Params memiliki 30 float,
// bukan 29.

static_assert(
    sizeof(Params) == 30 * sizeof(float),
    "Params layout invalid"
);


// ============================================================================
// 02. PARAMETER INFORMATION
// ============================================================================

struct ParamInfo {

  const char *name;

  float Params::*field;

  float lo;
  float hi;
};


// ============================================================================
// 03. PARAMETER NVS STORAGE
// ============================================================================

// Format penyimpanan V4.

struct ParamBlob {

  uint32_t magic;

  uint32_t version;

  Params p;

  uint32_t crc;
};

// Format penyimpanan V3.
//
// Belum memiliki posKi.
// Digunakan untuk migrasi
// parameter dari firmware lama.

struct ParamBlobV3 {

  uint32_t magic;

  uint32_t version;

  float p[
      sizeof(Params) /
      sizeof(float) - 1
  ];

  uint32_t crc;
};

static_assert(
    sizeof(ParamBlob) == 132,
    "ParamBlob layout invalid"
);

static_assert(
    sizeof(ParamBlobV3) == 128,
    "ParamBlobV3 layout invalid"
);


// ============================================================================
// 04. TRACK SPAN STORAGE
// ============================================================================

// Menyimpan panjang lintasan
// dalam satuan encoder count
// serta arah encoder.
//
// Format asli V8 dipertahankan.

struct SpanRec {

  uint32_t magic;

  uint32_t version;

  int32_t span;

  int32_t sign;

  uint32_t crc;
};


// ============================================================================
// 05. ANGLE CALIBRATION STORAGE
// ============================================================================

// Kalibrasi sudut versi 2.
//
// Urutan titik:
// 0, +30, -30, +60,
// -60, -90, +90, 180 derajat.

struct AngleCal {

  uint32_t magic;

  uint32_t version;

  uint32_t generation;

  int32_t adc[8];

  uint32_t crc;
};

// Format kalibrasi versi lama.
//
// Digunakan untuk migrasi agar
// data kalibrasi lama tidak hilang.

struct CalibrationV1 {

  uint32_t magic;

  uint32_t version;

  uint32_t generation;

  int32_t adc[8];

  int32_t left;

  int32_t right;

  uint32_t crc;
};


// ============================================================================
// 06. STORAGE RESULT
// ============================================================================

struct StorageResult {

  AngleCal cal;

  bool ok;
};


// ============================================================================
// 07. BOOT INFORMATION
// ============================================================================

// Core 0 membaca NVS.
//
// Setelah loading screen selesai,
// BootInfo dikirim ke Core 1.

struct BootInfo {

  AngleCal cal;

  bool calOK;

  Params params;

  bool paramsNVS;

  int32_t span;

  int32_t spanSign;
};


// ============================================================================
// 08. PID TUNING CONFIGURATION
// ============================================================================

// Pengaturan tombol PID Tuning
// mengikuti implementasi V9.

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

  PID_GESTURE_IDLE = 0,

  PID_GESTURE_START,

  PID_GESTURE_STOP,

  PID_GESTURE_RELEASE
};

struct PidTuneResult {

  Params params;

  bool ok;
};


// ============================================================================
// 09. ANGLE MAP - ORIGINAL V8
// ============================================================================

// Pemetaan ADC menuju sudut pendulum.
//
// Titik kalibrasi diurutkan
// berdasarkan sudut unwrapped.
//
// Sektor buta berada di luar
// batas edgeLo dan edgeHi.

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
// 10. ANGLE ESTIMATOR - ORIGINAL V8
// ============================================================================

// Logika estimator asli V8
// tetap dipertahankan.
//
// Implementasi update berada
// pada calibration.cpp.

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

  // Reset asli V8.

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
// 11. BUTTON DEBOUNCE - ORIGINAL V8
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

    if (

        down != raw &&

        uint32_t(
            now - changed
        ) >= DEBOUNCE_MS

    ) {

      down = raw;

      pressed = down;

      released = !down;
    }
  }
};


// ============================================================================
// 12. DISPLAY AND CONTROLLER PAGES
// ============================================================================

// Nomor state V8 dipertahankan.
//
// PID_TUNE dan PID_SAVING
// ditambahkan di bagian akhir.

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
// 13. MAIN MENU MODES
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
// 14. TRACK MEASUREMENT STATES
// ============================================================================

enum TrackStep : uint8_t {

  T_IDLE = 0,

  T_LEFT,

  T_PAUSE,

  T_RIGHT
};


// ============================================================================
// 15. SWING UP STATES - ORIGINAL V8
// ============================================================================

enum SwingPhase : uint8_t {

  SW_NONE = 0,

  SW_KICK,

  SW_PUMP,

  SW_REC
};


// ============================================================================
// 16. ADC DMA READING - V9 HARDWARE
// ============================================================================

// Validitas DMA dipisahkan dari
// validitas pemetaan sudut.
//
// Data DMA dapat valid meskipun
// pendulum berada pada sektor
// buta potensiometer.
//
// Hal ini penting agar algoritma
// Swing Up V8 tetap dapat bekerja.

struct AdcReading {

  int value = 0;

  bool valid = false;

  bool fresh = false;

  bool overflow = false;

  uint32_t timestampUs = 0;

  uint32_t ageUs = UINT32_MAX;

  uint32_t sampleCount = 0;

  uint32_t totalSamples = 0;

  uint32_t overflowCount = 0;

  uint32_t readErrors = 0;
};


// ============================================================================
// 17. REAL-TIME CONTROLLER SAMPLE
// ============================================================================

struct Sample {

  // --------------------------------------------------------------------------
  // ORIGINAL V8
  // --------------------------------------------------------------------------

  int adc;

  int count;

  float dt;

  uint32_t ms;

  bool encOK;

  bool timingOK;

  bool limitL;

  bool limitR;

  // --------------------------------------------------------------------------
  // V9 HARDWARE DIAGNOSTICS
  // --------------------------------------------------------------------------

  bool adcDataOK = false;

  bool adcFresh = false;

  bool adcOverflow = false;

  uint32_t adcAgeUs = UINT32_MAX;

  uint32_t us = 0;

  bool timerOK = false;

  bool timingStable = false;

  uint32_t missedTicks = 0;
};


// ============================================================================
// 18. CONTROLLER DATA
// ============================================================================

// Data dikirim dari Core 1 ke Core 0.
//
// Digunakan oleh:
// - OLED
// - Serial Monitor
// - Data logger
// - NVS manager
//
// Field asli V8 tetap dipertahankan.

struct Data {

  // --------------------------------------------------------------------------
  // 18A. SYSTEM STATE
  // --------------------------------------------------------------------------

  Page page;

  uint8_t menu;

  uint8_t step;

  uint8_t trackStep;

  uint8_t swPhase;

  // --------------------------------------------------------------------------
  // 18B. SENSOR AND MOTOR DATA
  // --------------------------------------------------------------------------

  int adc;

  int count;

  int pwm;

  int exc;

  float rawPWM;

  float angleTarget;

  // --------------------------------------------------------------------------
  // 18C. PENDULUM DATA
  // --------------------------------------------------------------------------

  float theta;

  float omega;

  float rawTheta;

  float energy;

  // --------------------------------------------------------------------------
  // 18D. CART DATA
  // --------------------------------------------------------------------------

  float pos;

  float vel;

  float dtMs;

  float homeProgress;

  // --------------------------------------------------------------------------
  // 18E. SENSOR VALIDITY
  // --------------------------------------------------------------------------

  bool thetaOK;

  bool rawOK;

  bool calibrated;

  bool mapOK;

  bool swingMapOK;

  bool bottomVisible;

  // --------------------------------------------------------------------------
  // 18F. SYSTEM VALIDITY
  // --------------------------------------------------------------------------

  bool trackOK;

  bool referenced;

  bool encOK;

  bool adcOK;

  bool ready;

  bool motorOn;

  // --------------------------------------------------------------------------
  // 18G. TRACK INFORMATION
  // --------------------------------------------------------------------------

  float edgeLo;

  float edgeHi;

  float span;

  int trackLeft;

  int trackRight;

  int trackSign;

  // --------------------------------------------------------------------------
  // 18H. SYSTEM MESSAGES
  // --------------------------------------------------------------------------

  const char *status;

  const char *reason;

  const char *mapWhy;

  // --------------------------------------------------------------------------
  // 18I. CALIBRATION
  // --------------------------------------------------------------------------

  AngleCal active;

  AngleCal draft;

  // --------------------------------------------------------------------------
  // 18J. FAULT DIAGNOSTICS
  // --------------------------------------------------------------------------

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

  // --------------------------------------------------------------------------
  // 18K. ORIGINAL V8 AUTOMATIC TRIM
  // --------------------------------------------------------------------------

  float trim;

  // --------------------------------------------------------------------------
  // 18L. SWING RECOVERY
  // --------------------------------------------------------------------------

  uint16_t swAttempts;

  const char *swRetryWhy;

  float rPos;

  float rTheta;

  // --------------------------------------------------------------------------
  // 18M. TRACK NVS
  // --------------------------------------------------------------------------

  int32_t savedSpan;

  int32_t savedSign;

  bool spanUsed;

  // --------------------------------------------------------------------------
  // 18N. TRACK END DIAGNOSTICS
  // --------------------------------------------------------------------------

  uint32_t tEndSeq;

  const char *tEndWhy;

  int tEndCount;

  int tEndMoved;

  float tEndCruise;

  uint8_t tEndStep;

  // --------------------------------------------------------------------------
  // 18O. PERFORMANCE MONITORING
  // --------------------------------------------------------------------------

  uint32_t execMaxUs;

  uint32_t jitterMaxUs;

  uint32_t overruns;

  uint32_t timingFaults;

  uint32_t telemDropped;

  // --------------------------------------------------------------------------
  // 18P. PID TUNING OLED
  // --------------------------------------------------------------------------

  float pidKp;

  float pidKi;

  float pidKd;

  uint8_t pidField;

  // --------------------------------------------------------------------------
  // 18Q. GPTIMER DIAGNOSTICS
  // --------------------------------------------------------------------------

  uint32_t controlIntervalUs;

  uint32_t controlExecUs;

  uint32_t controlJitterUs;

  bool timerOK;

  bool timingStable;

  uint32_t timerMissedTicks;

  uint32_t timerTimeouts;

  float controlHzActual;

  // --------------------------------------------------------------------------
  // 18R. ADC DMA DIAGNOSTICS
  // --------------------------------------------------------------------------

  bool adcDataOK;

  bool adcFresh;

  bool adcOverflow;

  uint32_t adcAgeUs;

  uint32_t adcTotalSamples;

  uint32_t adcOverflows;

  uint32_t adcReadErrors;

  // --------------------------------------------------------------------------
  // 18S. PWM HARDWARE DIAGNOSTICS
  // --------------------------------------------------------------------------

  // Output controller skala V8.

  float pwmCommand;

  // Output setelah kuantisasi LEDC,
  // dikonversi kembali ke skala V8.

  float pwmApplied;

  // Signed hardware PWM 11-bit.

  int pwmHardware;

  // Duty cycle aktual.

  float pwmDutyPct;
};


// ============================================================================
// 19. SERIAL TELEMETRY - ORIGINAL FORMAT
// ============================================================================

// Format tidak diubah agar
// kompatibel dengan logger lama
// dan pengolahan MATLAB.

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
// 20. TELEMETRY FLAGS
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
// 21. CONTROLLER FORWARD DECLARATION
// ============================================================================

class Controller;


// ============================================================================
// 22. CONTROL TASK CONTEXT - CORE 1
// ============================================================================

struct ControlCtx {

  // --------------------------------------------------------------------------
  // 22A. ORIGINAL V8 CONTROLLER
  // --------------------------------------------------------------------------

  Controller *c = nullptr;

  Button startBtn;

  Button stopBtn;

  bool armed = false;

  bool startPending = false;

  bool stopPending = false;

  bool blocked = false;

  TickType_t wake = 0;

  uint32_t prevUs = 0;

  uint32_t seq = 0;

  uint32_t dropped = 0;

  // --------------------------------------------------------------------------
  // 22B. PERFORMANCE DIAGNOSTICS
  // --------------------------------------------------------------------------

  uint32_t nextTelemUs = 0;

  uint32_t execMaxUs = 0;

  uint32_t jitterMaxUs = 0;

  uint32_t overruns = 0;

  uint32_t timingFaults = 0;

  // --------------------------------------------------------------------------
  // 22C. PID TUNING BUTTON GESTURES
  // --------------------------------------------------------------------------

  PidGesture pidGesture =
      PID_GESTURE_IDLE;

  uint32_t pidPressMs = 0;

  // --------------------------------------------------------------------------
  // 22D. HARDWARE TIMER
  // --------------------------------------------------------------------------

  bool timerStarted = false;

  bool timingStable = false;

  bool timingTracking = false;

  uint32_t timingStableSinceMs = 0;

  uint32_t timerMissedTicks = 0;

  uint32_t timerTimeouts = 0;

  uint32_t lastTimerSequence = 0;

  // --------------------------------------------------------------------------
  // 22E. REAL-TIME PERFORMANCE
  // --------------------------------------------------------------------------

  uint32_t intervalUs = 0;

  uint32_t execUs = 0;

  uint32_t jitterUs = 0;

  uint32_t perfWindowStartUs = 0;

  uint32_t perfWindowCycles = 0;

  float controlHzActual = 0;

  // --------------------------------------------------------------------------
  // 22F. ADC DMA
  // --------------------------------------------------------------------------

  AdcReading adcReading = {};

  uint32_t adcInvalidCycles = 0;

  uint32_t adcStaleCycles = 0;

  // --------------------------------------------------------------------------
  // 22G. PWM OUTPUT DIAGNOSTICS
  // --------------------------------------------------------------------------

  float pwmCommand = 0;

  float pwmApplied = 0;

  int pwmHardware = 0;
};


// ============================================================================
// 23. MONITOR TASK CONTEXT - CORE 0
// ============================================================================

struct MonitorCtx {

  // --------------------------------------------------------------------------
  // 23A. ORIGINAL V8 MONITORING
  // --------------------------------------------------------------------------

  uint32_t lastStatus = 0;

  uint32_t lastOLED = 0;

  uint32_t menuSince = 0;

  uint32_t lastCharMs = 0;

  uint32_t lastPerf = 0;

  uint32_t lastSpanTryMs = 0;

  // --------------------------------------------------------------------------
  // 23B. OLED AND MENU
  // --------------------------------------------------------------------------

  int lastMenu = -1;

  int lastStep = -1;

  uint32_t lastGeneration =
      0xFFFFFFFFu;

  bool lastTrackOK = false;

  // --------------------------------------------------------------------------
  // 23C. SERIAL COMMAND BUFFER
  // --------------------------------------------------------------------------

  char line[72];

  int lineLen = 0;

  // --------------------------------------------------------------------------
  // 23D. CONTROLLER PARAMETERS AND DATA
  // --------------------------------------------------------------------------

  Params params;

  Data d;

  // --------------------------------------------------------------------------
  // 23E. FAULT MONITORING
  // --------------------------------------------------------------------------

  uint32_t lastFaultSeq = 0;

  uint32_t lastCalFailSeq = 0;

  uint16_t lastAttempts = 0;

  uint32_t lastTEndSeq = 0;

  int lastPage = -1;

  // --------------------------------------------------------------------------
  // 23F. NVS TRACK SPAN
  // --------------------------------------------------------------------------

  int32_t nvsSpan = 0;

  int32_t nvsSign = 0;

  bool gotData = false;

  // --------------------------------------------------------------------------
  // 23G. V9 HARDWARE DIAGNOSTICS
  // --------------------------------------------------------------------------

  uint32_t lastTimerMissedTicks = 0;

  uint32_t lastTimerTimeouts = 0;

  uint32_t lastAdcOverflows = 0;

  uint32_t lastAdcReadErrors = 0;

  uint32_t lastTimingFaults = 0;

  uint32_t lastOverruns = 0;
};
