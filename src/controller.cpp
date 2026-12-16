
#include "controller.h"
#include "calibration.h"
#include "params.h"
#include "utils.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>

// ============================================================================
// IP570 V9.1 - OPTIMIZED ORIGINAL LOGIC
//
// Control Algorithm : Original V8
// Hardware          : V9 Optimized
//
// Core 1:
// - Cascade PID
// - Automatic Trim
// - Continuous Friction Compensation
// - Energy-Based Swing Up
// - Automatic Swing Recovery
// - ADC DMA / GPTimer / PCNT
//
// PID logical scale : -1023 ... +1023
// Hardware PWM     : 11-bit / 20 kHz
// ============================================================================


// ============================================================================
// 01. GENERAL CONTROLLER INFORMATION
// ============================================================================

bool Controller::trackMenu() const {
  return d.menu == MODE_TRACK ||
         d.menu == MODE_TRACKM;
}

bool Controller::motionPage() const {
  return d.page == TRACK ||
         d.page == HOMING ||
         d.page == BALANCING ||
         d.page == SWINGING;
}

float Controller::energyOf(float thDeg, float wDps) const {
  float w = wDps * DEG2RAD;

  return cosf(thDeg * DEG2RAD)
       + 0.5f * P.swL / GRAVITY * w * w;
}


// ============================================================================
// 02. ANGLE MAP AND INITIALIZATION
// ============================================================================

void Controller::refreshMap() {
  map = buildMap(d.active, d.calibrated);

  d.mapOK = map.ok;
  d.swingMapOK = map.swingOK;
  d.bottomVisible = map.bottomVisible;

  d.edgeLo = map.edgeLo;
  d.edgeHi = map.edgeHi;
  d.mapWhy = map.why;

  est.reset(nowMs);

  // Original V8:
  // Peta baru membuat koreksi lama tidak berlaku.

  trim = 0;
  trimObs = 0;
  trimInt = 0;
  goodObs = 0;
  goodInt = 0;
}

void Controller::init(const BootInfo &boot) {
  d = {};

  d.page = MENU;
  d.menu = MODE_BAL;
  d.step = 0;

  P = paramsValid(boot.params)
      ? boot.params
      : defaultParams();

  d.calibrated = boot.calOK;

  if (boot.calOK)
    d.active = boot.cal;

  d.status = boot.calOK ? "CAL LOADED" : "NEED CAL";
  d.reason = "INIT";
  d.trackSign = 1;

  savedSpan = 0;
  savedSign = 0;

  if (boot.span >= MIN_TRACK_COUNTS &&
      (boot.spanSign == 1 || boot.spanSign == -1)) {

    savedSpan = boot.span;
    savedSign = boot.spanSign;
  }

  d.savedSpan = savedSpan;
  d.savedSign = savedSign;

  // Encoder incremental tidak memiliki referensi
  // absolut setelah ESP32 dinyalakan.

  d.trackOK = false;
  d.referenced = false;

  d.pidKp = P.kp;
  d.pidKi = P.ki;
  d.pidKd = P.kd;
  d.pidField = PID_KP;

  resetControl();
  refreshMap();
}


// ============================================================================
// 03. PARAMETER UPDATE - ORIGINAL V8
// ============================================================================

void Controller::setParams(const Params &p) {
  if (!paramsValid(p))
    return;

  if (fabsf(p.zoff - P.zoff) > 1e-6f) {

    est.reset(nowMs);

    trimObs = fclamp(
        trimObs - (p.zoff - P.zoff),
        -TRIM_MAX,
        TRIM_MAX
    );

    goodObs = fclamp(
        goodObs - (p.zoff - P.zoff),
        -TRIM_MAX,
        TRIM_MAX
    );

    trim = fclamp(
        trimObs + trimInt,
        -TRIM_MAX,
        TRIM_MAX
    );
  }

  P = p;
}


// ============================================================================
// 04. CART POSITION ESTIMATOR - ORIGINAL V8
// ============================================================================

void Controller::updatePosition(const Sample &s) {

  if (d.referenced && s.encOK && d.span > 0) {

    d.pos = float(
        (double(s.count) - centerRaw)
        * d.trackSign
        * 200.0
        / d.span
    );

    if (!posPrevOK || !s.timingOK ||
        !isfinite(s.dt) || s.dt <= 0) {

      d.vel = 0;
      edgeRawVel = 0;

    } else {

      edgeRawVel = (d.pos - prevPos) / s.dt;

      d.vel += lpfA(P.velHz, s.dt)
             * (edgeRawVel - d.vel);
    }

    prevPos = d.pos;
    posPrevOK = true;

    // Proteksi referensi salah atau belt slip.

    if (fabsf(d.pos) > 100.0f + MAX_POS_OVERRUN_PCT) {

      d.referenced = false;
      d.trackOK = false;

      posPrevOK = false;

      d.vel = 0;
      edgeRawVel = 0;

      d.status = "POS OVERRUN - UKUR ULANG";
    }

  } else {

    d.pos = 0;
    d.vel = 0;
    edgeRawVel = 0;

    posPrevOK = false;
  }
}


// ============================================================================
// 05. SENSOR PROCESSING
// ============================================================================

void Controller::updateSensors(const Sample &s) {

  d.adc = s.adc;
  d.count = s.count;
  d.encOK = s.encOK;

  // ADC DMA valid tidak sama dengan sudut valid.
  // Sektor buta potensiometer tetap diperbolehkan
  // dalam algoritma Swing Up V8.

  d.adcDataOK = s.adcDataOK;
  d.adcFresh = s.adcFresh;
  d.adcOverflow = s.adcOverflow;
  d.adcAgeUs = s.adcAgeUs;

  d.timerOK = s.timerOK;
  d.timingStable = s.timingStable;

  d.adcOK = s.adcDataOK && adcValid(s.adc);

  d.dtMs = s.dt * 1000.0f;

  if (!s.encOK) {
    d.referenced = false;
    d.trackOK = false;
  }

  bool wasTracking = est.tracking;

  if (s.adcDataOK) {

    // Estimator asli V8.

    est.update(
        map,
        s.adc,
        s.dt,
        s.timingOK,
        s.ms,
        P.angleHz,
        P.omegaHz,
        P.zoff
    );

  } else {

    // Data DMA invalid: jangan gunakan
    // pembacaan lama untuk mengontrol motor.

    est.reset(s.ms);
    est.rawOK = false;
  }

  if (wasTracking && !est.tracking)
    blindSince = s.ms;

  if (!est.tracking && !wasTracking && blindSince == 0)
    blindSince = s.ms;

  d.thetaOK = est.tracking;
  d.rawOK = est.rawOK;
  d.rawTheta = est.raw;

  d.theta = est.theta;

  d.omega = est.tracking
            ? est.omega
            : 0.0f;

  d.energy = est.tracking
             ? energyOf(est.theta, est.omega)
             : -9.0f;

  d.trim = trim;

  d.savedSpan = savedSpan;
  d.savedSign = savedSign;

  updatePosition(s);
}


// ============================================================================
// 06. HARDWARE VALIDATION - V9
// ============================================================================

const char *Controller::hardwareReason(
    const Sample &s,
    bool requireStable
) const {

  if (s.limitL || s.limitR)
    return "LIMIT SWITCH";

  if (!s.encOK)
    return "ENC ERROR";

  if (s.adcOverflow)
    return "ADC DMA OVERFLOW";

  if (!s.adcDataOK)
    return "ADC DATA INVALID";

  if (!s.adcFresh)
    return "ADC DATA STALE";

  if (s.adcAgeUs > ADC_MAX_AGE_US)
    return "ADC DATA STALE";

  if (!s.timerOK)
    return "WAIT TIMER";

  if (!s.timingOK ||
      !isfinite(s.dt) ||
      s.dt <= 0.0f)
    return "TIMING FAULT";

  if (requireStable && !s.timingStable)
    return "WAIT TIMING";

  return nullptr;
}


// ============================================================================
// 07. START CONDITION - ORIGINAL V8
// ============================================================================

const char *Controller::startReason(const Sample &s) const {

  if (!d.calibrated)
    return "NEED CAL";

  if (const char *why = hardwareReason(s, true))
    return why;

  if (!d.trackOK || !d.referenced)
    return "UKUR TRACK DULU";

  // ORIGINAL V8:
  // Swing tidak memiliki persyaratan sudut awal.
  // Tidak menggunakan map.swingOK sebagai
  // persyaratan tambahan START.

  if (d.menu == MODE_SWING) {

    if (!map.ok)
      return "ANGLE MAP BAD";

    return nullptr;
  }

  if (!d.adcOK)
    return "ADC INVALID";

  // Sudut dibandingkan dengan hasil Automatic Trim.

  if (!est.tracking ||
      !est.rawOK ||
      fabsf(est.raw - trim) > START_ANGLE ||
      fabsf(est.theta - trim) > START_ANGLE)
    return "ANGLE NOT ZERO";

  if (fabsf(d.pos) > START_POS_PCT)
    return "NOT CENTER";

  if (fabsf(est.omega) > START_OMEGA)
    return "POLE MOVING";

  if (fabsf(d.vel) > START_VEL_PCT)
    return "CART MOVING";

  return nullptr;
}

void Controller::updateReady(const Sample &s) {

  const char *reason = startReason(s);

  if (d.page != LIVE ||
      (d.menu != MODE_BAL && d.menu != MODE_SWING) ||
      reason) {

    readyTracking = false;
    d.ready = false;

    d.reason = reason ? reason : "-";

    return;
  }

  if (!readyTracking) {
    readyTracking = true;
    readySince = s.ms;
  }

  d.ready = d.menu == MODE_SWING ||
            uint32_t(s.ms - readySince) >= START_STABLE_MS;

  d.reason = d.ready ? "READY" : "HOLD STILL";
}


// ============================================================================
// 08. RESET, BRAKE, FAULT AND STOP
// ============================================================================

void Controller::resetControl() {

  preciseValid = false;
  precisePwm = 0;

  d.pwm = 0;
  d.rawPWM = 0;
  d.exc = 0;
  d.angleTarget = 0;

  tiltState = 0;
  obsInit = false;

  integral = 0;
  fricLP = 0;

  stallTracking = false;
  readyTracking = false;

  d.ready = false;
}

void Controller::brake() {
  brakeUntil = nowMs + BRAKE_MS;
}

void Controller::fail(const char *reason, bool loseReference) {

  if (d.page == BALANCING)
    keepGoodTrim();

  // Rekam fault untuk diagnosis.

  ++d.faultSeq;

  d.faultAtMs = nowMs;
  d.faultWhy = reason;
  d.fMenu = d.menu;
  d.fPhase = d.swPhase;

  d.fPwm = lastPwm;
  d.fPos = d.pos;
  d.fVel = d.vel;

  d.fTheta = d.thetaOK ? d.theta : NAN;

  d.fOmega = d.omega;
  d.fEnergy = d.energy;

  bool wasHoming =
      d.page == HOMING ||
      d.page == SETTLING;

  if (motionPage() || wasHoming)
    brake();

  d.page = trackMenu() ? MENU : LIVE;

  d.status = reason;
  d.trackStep = T_IDLE;
  d.swPhase = SW_NONE;

  if (loseReference || wasHoming) {

    d.referenced = false;
    d.trackOK = false;

    posPrevOK = false;
  }

  resetControl();
}

void Controller::stop() {

  Page oldPage = d.page;

  if (oldPage == BALANCING)
    keepGoodTrim();

  if (motionPage() || oldPage == SETTLING)
    brake();

  resetControl();

  d.trackStep = T_IDLE;
  d.swPhase = SW_NONE;

  if (oldPage == SAVING || oldPage == PID_SAVING)
    return;

  if (oldPage == PID_TUNE) {

    d.pidKp = P.kp;
    d.pidKi = P.ki;
    d.pidKd = P.kd;

    d.page = MENU;
    d.menu = MODE_PID;

    d.status = "PID CANCELLED";

    return;
  }

  if (oldPage == CAL_ANGLE) {

    d.step = 0;
    d.page = MENU;

    d.status = "CAL CANCELLED";

  } else if (oldPage == HOMING || oldPage == SETTLING) {

    // Homing dibatalkan: referensi wajib diulang.

    d.referenced = false;
    d.trackOK = false;
    posPrevOK = false;

    d.page = MENU;
    d.status = "HOME CANCELLED";

  } else if (oldPage == BALANCING || oldPage == SWINGING) {

    d.page = LIVE;
    d.status = "STOPPED";

  } else if (oldPage == TRACK) {

    d.referenced = false;
    d.trackOK = false;

    d.page = MENU;
    d.status = "TRACK CANCELLED";

  } else if (oldPage != MENU) {

    d.page = MENU;
    d.status = "SELECT MODE";
  }
}


// ============================================================================
// 09. EDGE PROTECTION - ORIGINAL V8
// ============================================================================

const char *Controller::edgeRisk(float limit) const {

  float v = fabsf(edgeRawVel) > fabsf(d.vel)
            ? edgeRawVel
            : d.vel;

  float pStop = d.pos + v * EDGE_STOP_S;

  float lim = fminf(
      limit + EDGE_PRED_EXTRA_PCT,
      EDGE_HARD_PCT
  );

  if (pStop <= -lim)
    return "LEFT EDGE RISK";

  if (pStop >= lim)
    return "RIGHT EDGE RISK";

  return nullptr;
}


// ============================================================================
// 10. CONTINUOUS FRICTION COMPENSATION - ORIGINAL V8
// ============================================================================

// Tidak ada minimum PWM paksa.
// Tidak ada deadband tambahan.
//
// Persamaan asli V8:
// out = u + FRIC * tanh(LPF(u) / FRICW)

float Controller::frictionComp(float u, float dt) {

  fricLP += lpfA(P.fricHz, dt) * (u - fricLP);

  float comp = P.fricWidth > 0.5f

      ? P.fricPwm * tanhf(fricLP / P.fricWidth)

      : (
          fricLP > 0
          ? P.fricPwm
          : (
              fricLP < 0
              ? -P.fricPwm
              : 0.0f
            )
        );

  return u + comp;
}


// ============================================================================
// 11. STALL DETECTION - ORIGINAL V8
// ============================================================================

bool Controller::stallCheck(
    const Sample &s,
    const char *msg
) {

  if (abs(d.pwm) >= BALANCE_STALL_PWM) {

    if (!stallTracking ||
        abs(s.count - stallCount) >= BALANCE_PROGRESS_COUNTS) {

      stallTracking = true;
      stallSince = s.ms;
      stallCount = s.count;

    } else if (
        uint32_t(s.ms - stallSince) >= BALANCE_STALL_MS
    ) {

      fail(msg, true);

      return true;
    }

  } else {

    stallTracking = false;
  }

  return false;
}


// ============================================================================
// 12. MODE MANAGEMENT
// ============================================================================

void Controller::openMode() {

  // Jangan membuka mode baru ketika driver
  // masih dalam keadaan aktif atau braking.

  if (motorActive(nowMs) || d.motorOn) {

    d.status = "WAIT MOTOR OFF";

    return;
  }

  d.homeProgress = 0;

  // --------------------------------------------------------------------------
  // PID TUNING
  // --------------------------------------------------------------------------

  if (d.menu == MODE_PID) {

    resetControl();

    d.pidKp = P.kp;
    d.pidKi = P.ki;
    d.pidKd = P.kd;

    d.pidField = PID_KP;

    d.page = PID_TUNE;
    d.status = "EDIT PID";
    d.reason = "MOTOR OFF";

    return;
  }

  // --------------------------------------------------------------------------
  // CALIBRATION
  // --------------------------------------------------------------------------

  if (d.menu == MODE_CAL) {

    d.draft = {};

    d.draft.magic = CAL_MAGIC;
    d.draft.version = CAL_VERSION;

    d.draft.generation = d.active.generation;

    for (int i = 0; i < 8; ++i)
      d.draft.adc[i] = -1;

    d.step = 1;
    d.page = CAL_ANGLE;
    d.status = "CAL START";

    d.calWhy = nullptr;

    return;
  }

  // --------------------------------------------------------------------------
  // TRACK MANUAL
  // --------------------------------------------------------------------------

  if (d.menu == MODE_TRACKM) {

    d.referenced = false;
    d.trackOK = false;
    posPrevOK = false;

    d.step = 1;
    d.page = TRACKM;

    d.status = "GESER KE UJUNG KIRI";

    return;
  }

  // --------------------------------------------------------------------------
  // AUTOMATIC TRACK
  // --------------------------------------------------------------------------

  if (d.menu == MODE_TRACK) {

    if (!ALLOW_STALL_TRACK) {

      d.page = MENU;
      d.menu = MODE_TRACKM;

      d.status = "UKUR TRACK MANUAL";

      return;
    }

    forceTrack = true;

    d.page = CONFIRM;
    d.status = "START: UKUR TRACK";

    return;
  }

  // --------------------------------------------------------------------------
  // BALANCE AND SWING
  // --------------------------------------------------------------------------

  if (!d.calibrated) {

    d.page = MENU;
    d.status = "NEED CAL";

    return;
  }

  if (savedSpan < MIN_TRACK_COUNTS ||
      (savedSign != 1 && savedSign != -1)) {

    d.page = MENU;
    d.menu = MODE_TRACKM;

    d.status = "UKUR TRACK MANUAL";

    return;
  }

  // Setiap masuk Balance atau Swing,
  // wajib mereferensikan cart dari kanan.

  forceTrack = false;

  d.referenced = false;
  d.trackOK = false;

  posPrevOK = false;

  d.pos = 0;
  d.vel = 0;
  edgeRawVel = 0;

  resetControl();

  d.page = CONFIRM;
  d.status = "SET RIGHT END";
  d.reason = "SET RIGHT END";
}


// ============================================================================
// 13. ANGLE CALIBRATION - ORIGINAL V8
// ============================================================================

void Controller::capture(const Sample &s) {

  if (!s.adcDataOK || !s.adcFresh || s.adcOverflow) {

    d.status = "WAIT ADC DMA";

    return;
  }

  if (d.step >= 1 && d.step <= CAL_STEPS) {

    if (const char *why =
        calStepWhy(d.step, d.draft.adc, s.adc)) {

      d.status = why;
      d.calWhy = why;

      ++d.calFailSeq;

      // Langkah tidak maju jika data salah.

      return;
    }

    d.calWhy = nullptr;

    d.draft.adc[d.step - 1] = s.adc;

    ++d.step;

    d.status = "CAL RECORDED";
  }

  if (d.step > CAL_STEPS) {

    d.draft.crc = angleCalCRC(d.draft);

    if (!angleAdcChecks(d.draft.adc)) {

      d.step = 0;
      d.page = MENU;

      d.status = "CAL INVALID-OLD KEPT";

      d.calWhy = d.status;

      ++d.calFailSeq;

      return;
    }

    // Core 0 melakukan penyimpanan NVS.
    // Data aktif belum diganti.

    saveRequested = true;

    d.page = SAVING;
    d.step = 0;
    d.status = "SAVING CAL";
  }
}

void Controller::saved(const StorageResult &result) {

  if (d.page != SAVING)
    return;

  d.page = MENU;
  d.menu = MODE_BAL;
  d.step = 0;

  if (result.ok) {

    d.active = result.cal;
    d.calibrated = true;

    d.status = "CAL SAVED";
    d.calWhy = nullptr;

    refreshMap();

    if (map.ok && map.n < 9)
      d.status = "CAL OK-JAUH DIBUANG";

  } else {

    // Kalibrasi lama tetap digunakan.

    d.status = "SAVE FAILED - OLD KEPT";
  }
}


// ============================================================================
// 14. AUTOMATIC TRACK INITIALIZATION
// ============================================================================

void Controller::startTrack(const Sample &s) {

  if (!ALLOW_STALL_TRACK) {

    d.page = MENU;
    d.menu = MODE_TRACKM;

    d.status = "UKUR TRACK MANUAL";

    return;
  }

  if (const char *why = hardwareReason(s, true)) {

    fail(why, true);

    return;
  }

  d.referenced = false;
  d.trackOK = false;

  posPrevOK = false;

  d.trackStep = T_LEFT;

  beginSeek(s);

  d.page = TRACK;
  d.status = "CARI UJUNG KIRI";
}

void Controller::beginSeek(const Sample &s) {

  tStepMs = s.ms;
  tBestMs = s.ms;
  tWinMs = s.ms;
  tFastMs = s.ms;

  tStartCount = s.count;
  tBest = s.count;
  tWinCount = s.count;
  tFastCount = s.count;

  tSeek = int(P.seekPwm);
  tBoost = 0;

  tCruise = 0;
  tCruise50 = 0;

  tLowWin = 0;
  tSlowSince = 0;

  tDir = 0;
}

void Controller::trackEnd(
    const char *why,
    const Sample &s
) {

  ++d.tEndSeq;

  d.tEndWhy = why;
  d.tEndCount = s.count;
  d.tEndMoved = abs(tBest - tStartCount);

  d.tEndCruise = tCruise;
  d.tEndStep = d.trackStep;
}


// ============================================================================
// 15. AUTOMATIC TRACK MEASUREMENT - ORIGINAL V8
// ============================================================================

void Controller::trackTick(const Sample &s) {

  if (!ALLOW_STALL_TRACK) {

    fail("TRACK AUTO DISABLED", true);

    return;
  }

  if (const char *why = hardwareReason(s, false)) {

    fail(why, true);

    return;
  }

  if (d.trackStep == T_PAUSE) {

    d.pwm = 0;

    if (uint32_t(s.ms - tStepMs) >= TRACK_PAUSE_MS) {

      if (savedSpan > 0) {

        if (abs(tMovedLeft) > 50 &&
            ((tMovedLeft > 0) == (savedSign > 0))) {

          fail("ARAH SPAN BEDA", true);

          return;
        }

        d.status = "PAKAI SPAN TERSIMPAN";

        finishTrack(
            s,
            tLeft + int(savedSign * savedSpan),
            false
        );

        return;
      }

      d.trackStep = T_RIGHT;

      beginSeek(s);

      d.status = "CARI UJUNG KANAN";

      if (abs(tMovedLeft) > 50)
        tDir = tMovedLeft > 0 ? -1 : 1;
    }

    return;
  }

  int dir = d.trackStep == T_LEFT ? -1 : 1;

  if (uint32_t(s.ms - tStepMs) >= TRACK_TIMEOUT_MS) {

    trackEnd("TIMEOUT", s);

    fail("TRACK TIMEOUT", true);

    return;
  }

  // Cari titik terjauh, bukan sekadar perubahan count.

  if (tDir == 0) {

    if (abs(s.count - tStartCount) >= 30) {

      tDir = s.count > tStartCount ? 1 : -1;

      tBest = s.count;
      tBestMs = s.ms;
    }

  } else if (
      (s.count - tBest) * tDir >= TRACK_PROGRESS_COUNTS
  ) {

    tBest = s.count;
    tBestMs = s.ms;
  }

  int moved = abs(tBest - tStartCount);

  if (tDir == 0)
    moved = 0;

  // Laju jelajah per 100 ms.

  if (uint32_t(s.ms - tWinMs) >= 100) {

    float rate =
        float(abs(s.count - tWinCount))
        * 1000.0f
        / float(s.ms - tWinMs);

    tWinMs = s.ms;
    tWinCount = s.count;

    if (rate > tCruise)
      tCruise = rate;

    bool slow =
        tCruise > 200.0f &&
        moved > MIN_TRACK_COUNTS &&
        rate < 0.25f * tCruise;

    if (slow) {

      if (!tSlowSince)
        tSlowSince = s.ms;

    } else {

      tSlowSince = 0;
    }
  }

  // Deteksi benturan seperti V8.

  bool impact = false;

  if (uint32_t(s.ms - tFastMs) >= 50) {

    float rate50 =
        float((s.count - tFastCount) * (tDir ? tDir : 1))
        * 1000.0f
        / float(s.ms - tFastMs);

    tFastMs = s.ms;
    tFastCount = s.count;

    if (tDir != 0 &&
        moved >= 50 &&
        rate50 > tCruise50)
      tCruise50 = rate50;

    bool armed =
        d.trackStep == T_RIGHT &&
        tDir != 0 &&
        tCruise50 > 300.0f &&
        moved >= MIN_TRACK_COUNTS &&
        moved >= abs(tMovedLeft) * 9 / 10;

    tRates[2] = tRates[1];
    tRates[1] = tRates[0];
    tRates[0] = rate50;

    tLowWin = armed ? tLowWin + 1 : 0;

    float avg150 =
        (tRates[0] + tRates[1] + tRates[2]) / 3.0f;

    impact =
        armed &&
        (
            (tLowWin >= 3 &&
             avg150 < TRACK_IMPACT_FRAC * tCruise50)

            ||

            rate50 < TRACK_STOP_FRAC * tCruise50
        );
  }

  uint32_t window =
      moved >= MIN_TRACK_COUNTS / 4
      ? TRACK_STALL_MS
      : TRACK_START_MS;

  const char *why = nullptr;

  if (uint32_t(s.ms - tBestMs) >= window)
    why = "TAK ADA KEMAJUAN";

  else if (tSlowSince &&
           uint32_t(s.ms - tSlowSince) >= 300)
    why = "LAJU TURUN";

  else if (tDir != 0 &&
           moved >= MIN_TRACK_COUNTS &&
           (tBest - s.count) * tDir >= TRACK_REV_COUNTS)
    why = "PANTUL";

  else if (impact)
    why = "BENTUR";

  if (why != nullptr) {

    if (d.trackStep == T_RIGHT &&
        moved < MIN_TRACK_COUNTS / 2 &&
        tBoost < TRACK_MAX_BOOST) {

      ++tBoost;

      tSeek += TRACK_BOOST_PWM;

      tBestMs = s.ms;
      tSlowSince = 0;

    } else if (d.trackStep == T_LEFT) {

      trackEnd(why, s);

      tLeft = tBest;
      tMovedLeft = tBest - tStartCount;

      d.trackStep = T_PAUSE;
      tStepMs = s.ms;

      d.pwm = 0;

      return;

    } else {

      trackEnd(why, s);

      finishTrack(s, tBest, false);

      return;
    }
  }

  d.pwm = dir * tSeek;
}


// ============================================================================
// 16. TRACK SPAN AND MANUAL CALIBRATION
// ============================================================================

void Controller::finishTrack(
    const Sample &s,
    int tRight,
    bool manual
) {

  int64_t delta = int64_t(tRight) - int64_t(tLeft);

  int64_t magnitude = delta < 0 ? -delta : delta;

  if (magnitude < MIN_TRACK_COUNTS ||
      magnitude > INT32_MAX) {

    fail("TRACK PENDEK/MOTOR?", true);

    return;
  }

  int sp = int(delta);

  if (abs(tMovedLeft) > 50 &&
      ((tMovedLeft > 0) == (sp > 0))) {

    fail("ARAH ENC/MOTOR?", true);

    return;
  }

  if (manual) {

    savedSpan = int32_t(magnitude);
    savedSign = sp > 0 ? 1 : -1;

    d.savedSpan = savedSpan;
    d.savedSign = savedSign;
  }

  d.spanUsed =
      !manual &&
      d.status &&
      !strcmp(d.status, "PAKAI SPAN TERSIMPAN");

  d.trackLeft = tLeft;
  d.trackRight = tRight;

  d.span = float(magnitude);
  d.trackSign = sp > 0 ? 1 : -1;

  centerRaw = (double(tLeft) + double(tRight)) / 2.0;

  d.referenced = true;
  d.trackOK = true;

  posPrevOK = false;

  d.trackStep = T_IDLE;

  d.status = "TRACK OK";

  updatePosition(s);

  if (manual) {

    // Motor tetap OFF setelah TRACK MANUAL.
    // Pengguna masuk Balance atau Swing,
    // konfirmasi kanan, kemudian homing.

    d.page = MENU;
    d.menu = MODE_BAL;

    d.pwm = 0;
    precisePwm = 0;
    preciseValid = false;

    d.status = "TRACK OK";

    return;
  }

  startHome(s);
}

void Controller::captureTrackM(const Sample &s) {

  if (!s.encOK) {

    d.status = "ENC ERROR";

    return;
  }

  if (d.step == 1) {

    mLeft = s.count;

    d.step = 2;

    d.status = "GESER KE UJUNG KANAN";

    return;
  }

  if (d.step != 2)
    return;

  int64_t delta = int64_t(s.count) - int64_t(mLeft);

  int64_t magnitude = delta < 0 ? -delta : delta;

  if (magnitude < MIN_TRACK_COUNTS ||
      magnitude > INT32_MAX) {

    d.status = "JARAK TIDAK VALID";

    return;
  }

  tLeft = mLeft;
  tMovedLeft = 0;

  d.step = 0;

  finishTrack(s, s.count, true);
}


// ============================================================================
// 17. RIGHT END REFERENCE - V9 WORKFLOW
// ============================================================================

bool Controller::referenceRight(const Sample &s) {

  if (d.page != CONFIRM ||
      (d.menu != MODE_BAL && d.menu != MODE_SWING)) {

    d.status = "REF STATE INVALID";

    return false;
  }

  if (motorActive(s.ms) || d.motorOn) {

    d.status = "WAIT MOTOR OFF";

    return false;
  }

  if (const char *why = hardwareReason(s, true)) {

    d.status = why;

    return false;
  }

  if (savedSpan < MIN_TRACK_COUNTS ||
      (savedSign != 1 && savedSign != -1)) {

    d.status = "UKUR TRACK MANUAL";

    return false;
  }

  // START ditekan setelah pengguna memastikan
  // posisi cart tepat di ujung kanan.

  int64_t right = s.count;

  int64_t left =
      right - int64_t(savedSign) * int64_t(savedSpan);

  if (left < INT_MIN || left > INT_MAX) {

    d.status = "REF COUNT INVALID";

    return false;
  }

  d.trackRight = int(right);
  d.trackLeft = int(left);

  d.trackSign = savedSign;
  d.span = float(savedSpan);

  centerRaw =
      (double(left) + double(right)) / 2.0;

  d.referenced = true;
  d.trackOK = true;
  d.spanUsed = true;

  posPrevOK = false;

  d.vel = 0;
  edgeRawVel = 0;

  updatePosition(s);

  if (!d.referenced ||
      fabsf(d.pos - 100.0f) > HOME_RIGHT_OVERRUN_PCT) {

    d.referenced = false;
    d.trackOK = false;

    d.status = "RIGHT REF INVALID";

    return false;
  }

  d.status = "RIGHT REF OK";

  return true;
}


// ============================================================================
// 18. HOMING - ORIGINAL V8 + RIGHT REFERENCE
// ============================================================================

void Controller::enterSettle(const Sample &s) {

  brake();

  d.pwm = 0;
  precisePwm = 0;
  preciseValid = false;

  d.page = SETTLING;

  settleSince = s.ms;
  settleQuiet = false;

  d.status = "HOME SETTLING";
}

void Controller::startHome(
    const Sample &s,
    bool confirmedRight
) {

  if (!d.referenced || !d.trackOK) {

    fail("HOME NOT READY", true);

    return;
  }

  if (const char *why = hardwareReason(s, true)) {

    fail(why, true);

    return;
  }

  if (confirmedRight) {

    if (d.page != CONFIRM ||
        fabsf(d.pos - 100.0f) > HOME_RIGHT_OVERRUN_PCT) {

      fail("RIGHT REF INVALID", true);

      return;
    }

    homeDir = -1;

  } else {

    homeDir = d.pos > 0 ? -1 : 1;
  }

  homeSince = s.ms;
  progressSince = s.ms;

  homeStartPos = d.pos;

  bestDistance = fabsf(d.pos);

  homeProgressCount = s.count;

  d.homeProgress = 0;

  d.page = HOMING;
  d.status = "KE TENGAH";

  if (fabsf(d.pos) <= HOME_TOL_PCT)
    enterSettle(s);
}

void Controller::homeTick(const Sample &s) {

  if (!d.referenced) {

    fail("HOME REF ERROR", true);

    return;
  }

  if (const char *why = hardwareReason(s, false)) {

    fail(why, true);

    return;
  }

  if (uint32_t(s.ms - homeSince) >= HOME_TIMEOUT_MS) {

    fail("HOME TIMEOUT", true);

    return;
  }

  // Pengamanan khusus saat mulai dari kanan.

  if (d.pos > 100.0f + HOME_RIGHT_OVERRUN_PCT) {

    fail("HOME RIGHT OVERRUN", true);

    return;
  }

  float distance = fabsf(d.pos);

  // Deteksi arah motor salah - original V8.

  if ((d.pos - homeStartPos) * homeDir < -HOME_WRONG_PCT ||
      distance > bestDistance + HOME_WRONG_PCT) {

    fail("HOME WRONG DIR", true);

    return;
  }

  if (distance <= HOME_TOL_PCT ||
      d.pos * homeDir >= 0) {

    enterSettle(s);

    return;
  }

  bestDistance = fminf(bestDistance, distance);

  d.homeProgress = fclamp(

      100.0f *
      (1.0f - distance /
       fmaxf(fabsf(homeStartPos), 1.0f)),

      0.0f,
      100.0f
  );

  if ((double(s.count) - double(homeProgressCount))
      * d.trackSign
      * homeDir >= HOME_PROGRESS_COUNTS) {

    progressSince = s.ms;

    homeProgressCount = s.count;
  }

  if (uint32_t(s.ms - progressSince) >= HOME_STALL_MS) {

    fail("HOME NO MOTION", true);

    return;
  }

  // PWM homing asli V8.

  float frac = fclamp(

      (distance - HOME_SLOW_PCT) /
      (100.0f - HOME_SLOW_PCT),

      0.0f,
      1.0f
  );

  d.pwm = homeDir * int(lroundf(

      HOME_PWM_SLOW +
      (HOME_PWM_FAST - HOME_PWM_SLOW) * frac
  ));
}

void Controller::settleTick(const Sample &s) {

  if (!d.referenced) {

    fail("HOME SETTLE ERR", true);

    return;
  }

  if (const char *why = hardwareReason(s, false)) {

    fail(why, true);

    return;
  }

  if (uint32_t(s.ms - settleSince) >= HOME_SETTLE_TIMEOUT_MS) {

    fail("HOME NOT SETTLED");

    return;
  }

  if (fabsf(d.vel) <= START_VEL_PCT) {

    if (!settleQuiet) {

      settleQuiet = true;

      settleQuietSince = s.ms;
    }

    if (uint32_t(s.ms - settleQuietSince) >= HOME_SETTLE_MS) {

      d.homeProgress = 100;

      if (fabsf(d.pos) > START_POS_PCT) {

        fail("MOVE CART CENTER");

        return;
      }

      if (trackMenu()) {

        d.page = MENU;
        d.menu = MODE_BAL;

        d.status = d.spanUsed
                   ? "TRACK OK (SPAN)"
                   : "TRACK OK";

      } else {

        d.page = LIVE;

        d.status = "HOME OK";
      }
    }

  } else {

    settleQuiet = false;
  }
}


// ============================================================================
// 19. OUTER POSITION CONTROLLER - ORIGINAL V8
// ============================================================================

float Controller::positionTilt(
    float dt,
    bool catching
) {

  // Catching membutuhkan perlambatan cart
  // yang lebih besar daripada Balance normal.

  float maxTilt = catching

      ? fmaxf(P.posMaxTilt, SW_CATCH_TILT)

      : P.posMaxTilt;

  float rate = catching

      ? fmaxf(P.posTiltRate, SW_CATCH_RATE)

      : P.posTiltRate;

  // Peredam ekstra hanya untuk kecepatan tinggi.

  float vx = fabsf(d.vel) > POS_KD_BOOST_DB

      ? (
          d.vel > 0
          ? d.vel - POS_KD_BOOST_DB
          : d.vel + POS_KD_BOOST_DB
        )

      : 0.0f;

  float desired = fclamp(

      P.posKp * (0.0f - d.pos)

      - P.posKd * d.vel

      - POS_KD_BOOST * vx,

      -maxTilt,

      maxTilt
  );

  // Rate limiter target sudut asli V8.
  // Ini bukan rate limiter PWM motor.

  float step =
      rate * fminf(dt, SAMPLE_MS * 0.001f);

  return tiltState +

      fclamp(
          desired - tiltState,
          -step,
          step
      );
}


// ============================================================================
// 20. AUTOMATIC TRIM - ORIGINAL V8
// ============================================================================

void Controller::updateTrim(
    float dt,
    bool catching
) {

  if (P.posKi <= 0.0f)
    return;

  if (catching) {

    obsInit = false;

    return;
  }

  // Konversi kecepatan cart dari %/s ke m/s.

  float v = d.vel * TRACK_MM * 5e-6f;

  float a1 = lpfA(TRIM_OBS_LPF_HZ, dt);

  if (!obsInit) {

    obsV = v;
    obsTh = est.theta;

    obsInit = true;

    return;
  }

  float vPrev = obsV;

  obsV += a1 * (v - obsV);

  obsTh += a1 * (est.theta - obsTh);

  float acc = (obsV - vPrev) / dt;

  // Observer zero angle offset.

  float off = fclamp(

      obsTh - atanf(acc / GRAVITY) / DEG2RAD,

      -TRIM_MAX,

      TRIM_MAX
  );

  bool fast =
      uint32_t(nowMs - balStartMs) < TRIM_FAST_MS;

  bool quiet =

      fabsf(d.vel) < TRIM_QUIET_VEL &&

      fabsf(est.omega) < TRIM_QUIET_DPS &&

      fabsf(d.pos) < TRIM_QUIET_POS;

  if (!quiet)
    quietOn = false;

  if (!quiet &&
      !(fast && fabsf(est.omega) < 2.0f * TRIM_QUIET_DPS))
    return;

  if (quiet && !quietOn) {

    quietOn = true;

    quietSince = nowMs;
  }

  trimObs += lpfA(

      fast
      ? TRIM_OBS_ADAPT_HZ
      : TRIM_OBS_SLOW_HZ,

      dt

  ) * (off - trimObs);

  // Integral posisi asli V8.

  if (fast ||
      (
          fabsf(d.pos) < TRIM_INT_POS &&

          fabsf(d.vel) < TRIM_INT_VEL
      )) {

    trimInt = fclamp(

        trimInt - P.posKi * d.pos * dt,

        -TRIM_MAX,

        TRIM_MAX
    );
  }

  trim = fclamp(

      trimObs + trimInt,

      -TRIM_MAX,

      TRIM_MAX
  );

  if (quietOn &&
      uint32_t(nowMs - quietSince) >= TRIM_GOOD_MS) {

    goodObs = trimObs;
    goodInt = trimInt;
  }
}

void Controller::keepGoodTrim() {

  trimObs = goodObs;
  trimInt = goodInt;

  trim = fclamp(

      trimObs + trimInt,

      -TRIM_MAX,

      TRIM_MAX
  );

  quietOn = false;
}


// ============================================================================
// 21. PRBS EXCITATION - ORIGINAL V8
// ============================================================================

int Controller::excitation(uint32_t ms) {

  // System identification only in manual Balance mode.
  // Disable during Swing capture/recovery.
  if (d.menu != MODE_BAL || P.excPwm < 0.5f) {
    excVal = 0;
    excNext = ms;
    return 0;
  }

  if (int32_t(ms - excNext) >= 0) {

    excNext = ms + EXC_BIT_MS;

    uint16_t bit =
        ((lfsr >> 0) ^
         (lfsr >> 2) ^
         (lfsr >> 3) ^
         (lfsr >> 5)) & 1u;

    lfsr = uint16_t((lfsr >> 1) | (bit << 15));
  }

  // Apply amplitude changes on the next control sample,
  // without restarting the pseudo-random sequence.
  excVal = (lfsr & 1u)
      ? int(P.excPwm)
      : -int(P.excPwm);

  return excVal;
}


// ============================================================================
// 22. START BALANCE - ORIGINAL V8
// ============================================================================

void Controller::startBalance(const Sample &s) {

  resetControl();

  excNext = s.ms;
  capUntil = s.ms;

  swCatching = false;
  capturedMs = 0;

  balStartMs = s.ms;

  d.page = BALANCING;

  d.status = "RUNNING";
}


// ============================================================================
// 23. AUTOMATIC SWING RECOVERY - ORIGINAL V8
// ============================================================================

bool Controller::swingRecover(
    const Sample &s,
    const char *why
) {

  if (d.menu != MODE_SWING)
    return false;

  // Fault hardware bukan kegagalan Swing biasa.

  if (hardwareReason(s, false) ||
      !d.referenced)
    return false;

  if (d.page == BALANCING) {
    keepGoodTrim();
    swStartMs = s.ms;  // Fresh session if returning from Balance.
  }

  const bool retryNoCapture = strcmp(why, "SWING 3 ROTATIONS") == 0;
  recPWM = 0.0f;
  resetSwingRotations();

  if (d.swAttempts < UINT16_MAX) ++d.swAttempts;

  d.swRetryWhy = why;

  d.rPos = d.pos;

  d.rTheta = est.tracking ? est.theta : NAN;

  swCatching = false;
  capturedMs = 0;

  stallTracking = false;

  integral = 0;
  tiltState = 0;

  d.angleTarget = 0;

  fricLP = 0;

  // Jangan meneruskan PWM dari state sebelumnya.

  d.pwm = 0;
  d.rawPWM = 0;
  precisePwm = 0;
  preciseValid = false;

  d.page = SWINGING;

  swPhaseMs = s.ms;

  // All recovery paths remain in SWINGING. Only normal three-turn recovery
  // may enter damping directly; safety edge recovery brakes/recenters first.
  d.swPhase = SW_REC;
  recStartMs = s.ms;
  recArriveMs = s.ms;
  recArrived = retryNoCapture;
  recQuiet = false;
  recDir = 0;
  recBestDistance = fabsf(d.pos);
  d.status = retryNoCapture ? "PULIH: REDAM AKTIF" : "PULIH: REM";

  return true;
}


// ============================================================================
// 24. SWING RECOVERY TICK - ORIGINAL V8
// ============================================================================

// New recovery-only logic. Original Balance and Swing energy pump unchanged.
void Controller::resetSwingRotations() {
  swRotationValid = false;
  swRotationLastMs = 0;
  swRotationLast = 0.0f;
  swRotationNet = 0.0f;
}

bool Controller::swingThreeRotations(const Sample &s) {
  // Count signed net travel, not total oscillation distance. Do not count
  // predicted/glitched readings. Bridge only a short, unambiguous blind gap.
  if (!est.tracking || !est.rawOK || est.miss != 0 || !isfinite(est.raw))
    return false;
  const float a = est.raw;
  if (swRotationValid) {
    const uint32_t gap = s.ms - swRotationLastMs;
    const float delta = wrapAngle(a - swRotationLast);
    const float maxTravel = SW_MAX_DPS * (float(gap) * 0.001f) + 8.0f;
    if (gap > 0u && gap <= 150u && maxTravel < 180.0f &&
        fabsf(delta) <= maxTravel) {
      swRotationNet += delta;
    } else if (gap != 0u) {
      // Unknown travel: discard progress rather than invent a full turn.
      swRotationNet = 0.0f;
    }
  }
  swRotationValid = true;
  swRotationLast = a;
  swRotationLastMs = s.ms;
  return fabsf(swRotationNet) >= 1080.0f;
}

void Controller::activeRecoverTick(const Sample &s) {
  // Recovery-specific gains only. Nominal Swing pump, PID and NVS unchanged.
  // theta=0 upright. For ideal cart-pole dE/dt=-omega*cos(theta)*a/g.
  // PWM is only an acceleration proxy; hardware tuning is still necessary.
  constexpr float REC_PWM_MAX = 350.0f;
  constexpr float REC_DAMP = 0.65f; // PWM/(deg/s), reduced from 1.5
  constexpr float REC_CENTER_KP = 8.0f;
  constexpr float REC_CENTER_KD = 1.2f;
  constexpr float REC_PWM_SLEW = 900.0f; // PWM/s: 1.8 PWM/tick at 2 ms
  constexpr float REC_POS_TOL = 200.0f * 20.0f / TRACK_MM;
  constexpr float REC_DOWN_TOL = 10.0f;
  constexpr float REC_OMEGA_TOL = 15.0f;
  constexpr float REC_VEL_TOL = 3.0f;
  constexpr uint32_t REC_HOLD_MS = 500u;
  if (!isfinite(d.pos) || !isfinite(d.vel) || !isfinite(edgeRawVel) ||
      fabsf(d.pos) >= P.swLimitPct || edgeRisk(P.swLimitPct)) {
    fail("SWING ACTIVE EDGE");
    return;
  }
  const bool angleValid = est.tracking && est.rawOK && est.miss == 0 &&
      isfinite(est.theta) && isfinite(est.raw) && isfinite(est.omega);
  if (est.tracking && (!isfinite(est.omega) || fabsf(est.omega) > SW_MAX_DPS)) {
    fail("SWING ACTIVE OVERSPEED");
    return;
  }
  const bool cartQuiet = fabsf(d.pos) <= REC_POS_TOL &&
      fabsf(d.vel) <= REC_VEL_TOL && fabsf(edgeRawVel) <= 15.0f;
  const bool downQuiet = angleValid &&
      fabsf(wrapAngle(est.theta - 180.0f)) <= REC_DOWN_TOL &&
      fabsf(wrapAngle(est.raw - 180.0f)) <= REC_DOWN_TOL &&
      fabsf(est.omega) <= REC_OMEGA_TOL;
  if (cartQuiet && downQuiet) {
    // Verify actual pendulum AND cart stability with zero PWM. Never kick
    // merely because a timer has expired. Invalid ADC resets the hold.
    d.status = "PULIH: BAWAH OK";
    recPWM = 0.0f;
    fricLP = 0;
    stallTracking = false;
    if (!recQuiet) {
      recQuiet = true;
      recQuietSince = s.ms;
    }
    if (uint32_t(s.ms - recQuietSince) < REC_HOLD_MS) return;
    d.swPhase = SW_KICK;
    swPhaseMs = s.ms;
    swReachedTop = false;
    eHold = -1.0f;
    d.swMaxE = -1.0f;
    lastSwingU = 0;
    recQuiet = false;
    resetSwingRotations();
    d.status = "SWING KICK ULANG";
    return;
  }
  recQuiet = false;
  const float pPred = d.pos + d.vel * 0.15f;
  const float soft = P.swSoftPct;
  const float hardSoft = P.swLimitPct - 5.0f;
  const float authority = fclamp((hardSoft - fabsf(pPred)) /
      fmaxf(hardSoft - soft, 1.0f), 0.0f, 1.0f);
  const float cap = fminf(REC_PWM_MAX, P.swPwmMax);
  // Do not chase the exact center while already inside the tolerance.
  float center = -REC_CENTER_KD * d.vel;
  if (fabsf(d.pos) > REC_POS_TOL) {
    center += -REC_CENTER_KP * d.pos;
    // Small centering command can be below actual motor breakaway.
    // Use a limited inward command only if outside tolerance and nearly still.
    if (fabsf(d.vel) <= REC_VEL_TOL && fabsf(center) < 250.0f)
      center = d.pos > 0.0f ? -250.0f : 250.0f;
  }
  center = fclamp(center, -cap, cap);
  // Blind sector: zero motor command; never reuse stale angular phase.
  if (!angleValid) {
    recPWM = 0.0f;
    fricLP = 0;
    stallTracking = false;
    d.status = "PULIH: SENSOR";
    return;
  }
  const float damping = REC_DAMP * est.omega * cosf(est.theta * DEG2RAD);
  float u = center + authority * fclamp(damping, -cap, cap);
  if (u * pPred > 0.0f && fabsf(pPred) > soft) u *= authority;
  d.rawPWM = u;
  float target = fclamp(frictionComp(u, s.dt), -cap, cap);
  if (!isfinite(target)) {
    fail("SWING ACTIVE NONFINITE");
    return;
  }
  // Slew applied AFTER compensation. Safety overrides slew immediately.
  const float step = REC_PWM_SLEW * s.dt;
  recPWM += fclamp(target - recPWM, -step, step);
  if (recPWM * pPred > 0.0f && fabsf(pPred) > soft) {
    recPWM *= authority;
    if (authority <= 0.0f) fricLP = 0;
  }
  recPWM = fclamp(recPWM, -cap, cap);
  precisePwm = recPWM;
  preciseValid = true;
  d.pwm = int(lroundf(recPWM));
  d.status = "PULIH: REDAM AKTIF";
  stallCheck(s, "SWING MOTOR STALL");
}

void Controller::recoverTick(const Sample &s) {

  // Recovery hanya dijalankan dalam state SW_REC.

  if (d.swPhase != SW_REC)
    return;

  if (!d.referenced) {

    fail("SWING REF ERROR", true);

    return;
  }

  if (const char *why = hardwareReason(s, false)) {

    fail(why, !s.encOK || s.limitL || s.limitR);

    return;
  }

  const uint32_t el = s.ms - recStartMs;
  d.pwm = 0;
  d.rawPWM = 0;
  precisePwm = 0;
  preciseValid = false;

  // Do not loosen the hard physical rail or existing hardware protection.
  if (!isfinite(d.pos) || !isfinite(d.vel) || !isfinite(edgeRawVel) ||
      fabsf(d.pos) >= EDGE_HARD_PCT) {
    fail("SWING REC HARD EDGE");
    return;
  }
  if (recArrived) {
    if (uint32_t(s.ms - recArriveMs) >= 30000u) {
      fail("SWING REDAM TIMEOUT");
      return;
    }
    activeRecoverTick(s);
    return;
  }
  // Existing safety recovery: allow only inward motion, after braking.
  // Normal three-turn recovery skips this branch. Retain the legacy 8s
  // timeout for moving away from the rail edge, not for damping.
  if (el >= SW_REC_TIMEOUT_MS) {
    fail("SWING PULIH GAGAL");
    return;
  }
  if (el < SW_REC_BRAKE_MS) {
    d.status = "PULIH: REM";
    return;
  }
  if (fabsf(d.pos) <= SW_REC_TOL_PCT) {
    recArrived = true;
    recArriveMs = s.ms;
    recPWM = 0.0f;
    fricLP = 0;
    stallTracking = false;
    recQuiet = false;
    d.status = "PULIH: REDAM AKTIF";
    return;
  }
  // Inward centering only; slew is recovery-specific. Do not pump energy
  // before the pendulum and cart satisfy the same stability hold above.
  constexpr float REC_CENTER_CAP = 350.0f;
  const float cap = fminf(REC_CENTER_CAP, P.swPwmMax);
  const float target = d.pos > 0.0f ? -cap : cap;
  const float step = 900.0f * s.dt;
  if (recPWM * d.pos > 0.0f) recPWM = 0.0f;
  recPWM += fclamp(target - recPWM, -step, step);
  if (recPWM * d.pos > 0.0f) recPWM = 0.0f;
  precisePwm = recPWM;
  preciseValid = true;
  d.pwm = int(lroundf(recPWM));
  d.rawPWM = target;
  d.status = "PULIH: KE TENGAH";
  stallCheck(s, "SWING MOTOR STALL");

}


// ============================================================================
// 25. CASCADE PID BALANCE - ORIGINAL V8
// ============================================================================

void Controller::balanceTick(const Sample &s) {

  // --------------------------------------------------------------------------
  // HARDWARE PROTECTION
  // --------------------------------------------------------------------------

  if (!s.encOK || !d.referenced) {

    fail("ENC/REF FAULT", true);

    return;
  }

  if (const char *why = hardwareReason(s, false)) {

    fail(why, !s.encOK || s.limitL || s.limitR);

    return;
  }

  // --------------------------------------------------------------------------
  // ANGLE AND EDGE PROTECTION - ORIGINAL V8
  // --------------------------------------------------------------------------

  // Hard Balance limits must latch a fault even after Swing capture.
  // Check cart position before any angle-loss recovery can change state.
  if (d.pos <= -BALANCE_LIMIT_PCT) {
    fail("LEFT LIMIT");
    return;
  }

  if (d.pos >= BALANCE_LIMIT_PCT) {
    fail("RIGHT LIMIT");
    return;
  }

  if ((est.rawOK && fabsf(est.raw) >= ANGLE_LIMIT) ||
      (est.tracking && fabsf(est.theta) >= ANGLE_LIMIT)) {
    fail("ANGLE LIMIT");
    return;
  }

  if (!est.tracking) {

    if (!swingRecover(s, "ANGLE LOST"))
      fail("ANGLE LOST");

    return;
  }

  if (swCatching &&
      uint32_t(s.ms - capturedMs) > SW_RETRY_WINDOW_MS) {

    swCatching = false;

    d.status = "SWING UP OK";
  }

  if (const char *risk = edgeRisk(BALANCE_LIMIT_PCT)) {

    if (!swingRecover(s, risk))
      fail(risk);

    return;
  }

  // --------------------------------------------------------------------------
  // OUTER POSITION LOOP
  // --------------------------------------------------------------------------

  bool catching =

      d.menu == MODE_SWING &&

      capturedMs != 0 &&

      uint32_t(s.ms - capturedMs) < SW_CATCH_MS;

  tiltState = positionTilt(s.dt, catching);

  // Automatic Trim asli V8.

  updateTrim(s.dt, catching);

  d.angleTarget = tiltState + trim;

  d.trim = trim;

  // --------------------------------------------------------------------------
  // INNER ANGLE PID
  // --------------------------------------------------------------------------

  float error = est.theta - d.angleTarget;

  float kd = P.kd;

  // KD tambahan setelah Swing Capture.

  int32_t capLeft = int32_t(capUntil - s.ms);

  if (capLeft > 0 && P.swCapKd > P.kd) {

    kd += (P.swCapKd - P.kd)

        * float(capLeft)

        / float(SW_CAP_BLEND_MS);
  }

  // Proportional dan Derivative.

  float p = P.kp * error;

  float deriv = kd * est.omega;

  // --------------------------------------------------------------------------
  // INTEGRAL ANTI-WINDUP - ORIGINAL V8
  // --------------------------------------------------------------------------

  float cand = fclamp(

      integral + error * s.dt,

      -INTEGRAL_LIMIT,

      INTEGRAL_LIMIT
  );

  float prop = p + P.ki * cand + deriv;

  if (P.ki > 0 &&

      (
          fabsf(prop) <= PWM_LIMIT ||

          (prop > PWM_LIMIT && error < 0) ||

          (prop < -PWM_LIMIT && error > 0)
      )) {

    integral = cand;
  }

  // --------------------------------------------------------------------------
  // PRBS AND PID OUTPUT
  // --------------------------------------------------------------------------

  // Keep the original V8 controller independent of the test input.
  float u = p + P.ki * integral + deriv;

  // Telemetry u = PID output before friction and excitation.
  d.rawPWM = u;

  // --------------------------------------------------------------------------
  // CONTINUOUS FRICTION - ORIGINAL V8
  // --------------------------------------------------------------------------

  float compensated = frictionComp(u, s.dt);

  // Add the independent reference AFTER nonlinear friction compensation.
  // Telemetry exc = requested signed PRBS; pwm = applied logical PWM.
  // Saturation can reduce the effective perturbation, so exclude or
  // separately analyze saturated intervals during identification.
  d.exc = excitation(s.ms);

  float out = fclamp(

      compensated + float(d.exc),

      -float(PWM_LIMIT),

      float(PWM_LIMIT)
  );

  if (!isfinite(out)) {

    fail("PID NONFINITE");

    return;
  }

  // V9 Hardware:
  // Simpan nilai float sebelum konversi PWM 11-bit.
  //
  // d.pwm tetap tersedia untuk kompatibilitas
  // OLED, telemetri dan stall detection V8.

  precisePwm = out;
  preciseValid = true;

  d.pwm = int(lroundf(out));

  stallCheck(s, "MOTOR/ENC STALL");
}


// ============================================================================
// 26. START SWING UP - ORIGINAL V8
// ============================================================================

void Controller::startSwing(const Sample &s) {

  resetControl();

  swStartMs = s.ms;
  swPhaseMs = s.ms;
  recPWM = 0.0f;
  resetSwingRotations();

  d.swPhase = SW_KICK;

  eHold = -1.0f;

  swReachedTop = false;

  d.swMaxE = -1.0f;

  swCatching = false;

  capturedMs = 0;

  lastSwingU = 0;

  d.swAttempts = 0;

  d.swRetryWhy = nullptr;

  d.page = SWINGING;

  d.status = "SWING KICK";
}


// ============================================================================
// 27. ENERGY-BASED SWING UP - ORIGINAL V8
// ============================================================================

void Controller::swingTick(const Sample &s) {

  // ORIGINAL V8:
  // map.ok, bukan map.swingOK.

  if (!map.ok) {

    fail("ANGLE MAP BAD");

    return;
  }

  if (!s.encOK || !d.referenced) {

    fail("ENC/REF FAULT", true);

    return;
  }

  if (const char *why = hardwareReason(s, false)) {

    fail(why, !s.encOK || s.limitL || s.limitR);

    return;
  }

  // Safety watchdog, NOT a normal recovery trigger. No arbitrary 8s
  // retry or three-attempt limit; explicit STOP and real faults remain.
  if (uint32_t(s.ms - swStartMs) >= 120000u) {
    fail("SWING SESSION TIMEOUT");
    return;
  }

  // --------------------------------------------------------------------------
  // ANGLE LOSS PROTECTION - ORIGINAL V8
  // --------------------------------------------------------------------------

  if (!est.tracking) {

    uint32_t since =

        int32_t(blindSince - swStartMs) > 0

        ? blindSince

        : swStartMs;

    if (uint32_t(s.ms - since) >= SW_NOANGLE_MS) {

      fail("SUDUT TAK TERBACA");

      return;
    }
  }

  // --------------------------------------------------------------------------
  // AUTOMATIC RECOVERY
  // --------------------------------------------------------------------------

  if (d.swPhase == SW_REC) {

    recoverTick(s);

    return;
  }

  if (fabsf(d.pos) >= P.swLimitPct) {

    const char *why = d.pos < 0

        ? "SWING LEFT LIMIT"

        : "SWING RIGHT LIMIT";

    if (swingRecover(s, why)) {

      if (d.swPhase == SW_REC)
        recoverTick(s);

    } else {

      fail(why);
    }

    return;
  }

  if (const char *risk = edgeRisk(P.swLimitPct)) {

    if (swingRecover(s, risk)) {

      if (d.swPhase == SW_REC)
        recoverTick(s);

    } else {

      fail(risk);
    }

    return;
  }

  if (est.tracking &&
      fabsf(est.omega) > SW_MAX_DPS) {

    if (swingRecover(s, "SWING OVERSPEED")) {

      if (d.swPhase == SW_REC)
        recoverTick(s);

    } else {

      fail("SWING OVERSPEED");
    }

    return;
  }

  // --------------------------------------------------------------------------
  // CAPTURE TO BALANCE - ORIGINAL V8
  // --------------------------------------------------------------------------

  if (est.tracking &&

      est.rawOK &&

      fabsf(est.theta) <= P.swCapDeg &&

      fabsf(est.raw) <= P.swCapDeg + 3.0f &&

      fabsf(est.omega) <= P.swCapDps &&

      fabsf(d.pos) <= SW_CAPTURE_POS &&

      fabsf(d.vel) <= SW_CAPTURE_VEL) {

    integral = 0;

    stallTracking = false;

    d.angleTarget = 0;

    tiltState = 0;

    d.swPhase = SW_NONE;

    excNext = s.ms;

    capUntil = s.ms + SW_CAP_BLEND_MS;

    swCatching = true;

    capturedMs = s.ms;

    balStartMs = s.ms + SW_CATCH_MS;

    obsInit = false;

    d.page = BALANCING;

    d.status = "SWING CAPTURED";

    balanceTick(s);

    return;
  }

  // Only confirmed net rotation triggers normal active recovery. Edge,
  // overspeed and hardware guards above remain higher priority.
  if (swingThreeRotations(s)) {
    if (!swingRecover(s, "SWING 3 ROTATIONS")) {
      fail("SWING RETRY FAILED");
      return;
    }
    recoverTick(s);
    return;
  }

  // --------------------------------------------------------------------------
  // NATURAL FREQUENCY
  // --------------------------------------------------------------------------

  float w0 = sqrtf(GRAVITY / P.swL);

  float u = 0;

  // --------------------------------------------------------------------------
  // SWING KICK - ORIGINAL V8
  // --------------------------------------------------------------------------

  if (d.swPhase == SW_KICK) {

    // Gelombang kotak mengikuti periode alami:
    // seperempat periode, lalu setengah periode.

    float T0 = 6.2831853f / w0 * 1000.0f;

    float el = float(s.ms - swPhaseMs);

    int k = el < 0.25f * T0

        ? 0

        : 1 + int(
            (el - 0.25f * T0) /
            (0.5f * T0)
          );

    u = ((k & 1) ? -1.0f : 1.0f)

        * P.swKickPwm;

    d.status = "SWING KICK";

    bool big =

        est.tracking &&

        energyOf(est.theta, est.omega) >
        -1.0f + SW_KICK_EXIT_E;

    if (big ||
        (k >= SW_KICK_HALVES && est.tracking)) {

      d.swPhase = SW_PUMP;

      swPhaseMs = s.ms;

    } else if (k >= SW_KICK_HALVES) {

      // Open-loop kick tetap berjalan
      // jika sudut masih berada di sektor buta.

      d.status = "SWING KICK (SUDUT?)";
    }

  } else {

    // ------------------------------------------------------------------------
    // ENERGY PUMP - ORIGINAL V8
    // ------------------------------------------------------------------------

    if (est.tracking) {

      float Elive = energyOf(
          est.theta,
          est.omega
      );

      if (fabsf(est.theta) < SW_EHOLD_DEG) {

        eHold = Elive;

        swReachedTop = true;

      } else if (!swReachedTop) {

        eHold = Elive;
      }

      float E = eHold;

      float dE = E - P.swEref;

      float sn = sinf(est.theta * DEG2RAD);

      if (E > d.swMaxE)
        d.swMaxE = E;

      // Energy-based control law V8.

      u = P.swKe * dE * sn;

      // Minimum dorongan pompa energi asli V8.
      // Bukan minimum PWM global.

      if (fabsf(dE) > 0.01f &&

          fabsf(sn) > 0.15f &&

          fabsf(u) < P.swPumpMin) {

        u = u < 0

            ? -P.swPumpMin

            : P.swPumpMin;
      }

      d.status = dE < 0

          ? "SWING PUMP"

          : "SWING NEAR TOP";

    } else {

      // Sektor buta:
      // Pompa energi berhenti sementara,
      // cart tetap ditarik menuju tengah.

      u = 0;

      d.status = "SWING BLIND";

      if (uint32_t(s.ms - blindSince) >
          SW_BLIND_RESTART_MS) {

        d.swPhase = SW_KICK;

        swPhaseMs = s.ms;
      }
    }
  }

  if (est.tracking)
    lastSwingU = u;

  // --------------------------------------------------------------------------
  // CART CENTERING - ORIGINAL V8
  // --------------------------------------------------------------------------

  u += -P.swKx * d.pos

       -P.swKv * d.vel;

  // --------------------------------------------------------------------------
  // SWING SOFT LIMIT - ORIGINAL V8
  // --------------------------------------------------------------------------

  float pPred = d.pos + d.vel * 0.15f;

  float hardSoft = P.swLimitPct - 5.0f;

  if (u * pPred > 0 &&
      fabsf(pPred) > P.swSoftPct) {

    u *= fclamp(

        (hardSoft - fabsf(pPred)) /

        fmaxf(
            hardSoft - P.swSoftPct,
            1.0f
        ),

        0.0f,

        1.0f
    );
  }

  d.rawPWM = u;

  // --------------------------------------------------------------------------
  // MOTOR OUTPUT - ORIGINAL V8
  // --------------------------------------------------------------------------

  float out = fclamp(

      frictionComp(u, s.dt),

      -P.swPwmMax,

      P.swPwmMax
  );

  if (!isfinite(out)) {

    fail("SWING NONFINITE");

    return;
  }

  // Hardware safety:
  // Jangan biarkan sisa kompensasi gesekan
  // mendorong motor ke luar soft limit.

  if (out * pPred > 0 &&
      fabsf(pPred) >= hardSoft) {

    out = 0;
  }

  // Presisi output hardware V9.

  precisePwm = out;

  preciseValid = true;

  d.pwm = int(lroundf(out));

  stallCheck(s, "SWING MOTOR STALL");
}


// ============================================================================
// 28. SERIAL GO COMMAND
// ============================================================================

void Controller::go(char cmd, const Sample &s) {

  if (motionPage() ||

      d.page == SETTLING ||

      d.page == SAVING ||

      d.page == PID_TUNE ||

      d.page == PID_SAVING ||

      motorActive(s.ms) ||

      d.motorOn) {

    d.status = "STOP DULU";

    return;
  }

  if (cmd == 'M') {

    d.page = MENU;

    d.status = "SELECT MODE";

    return;
  }

  d.menu =

      cmd == 'P' ? MODE_PID :

      cmd == 'C' ? MODE_CAL :

      cmd == 'W' ? MODE_SWING :

      cmd == 'T' ? MODE_TRACK :

      cmd == 'K' ? MODE_TRACKM :

      MODE_BAL;

  d.page = MENU;

  openMode();
}


// ============================================================================
// 29. MAIN CONTROLLER STATE MACHINE
// ============================================================================

void Controller::tick(
    const Sample &s,
    char cmd
) {

  nowMs = s.ms;

  lastPwm = d.pwm;

  // Reset output setiap siklus.
  // Tidak boleh menggunakan PWM dari siklus lama.

  preciseValid = false;

  precisePwm = 0;

  d.pwm = 0;

  d.rawPWM = 0;

  d.exc = 0;

  if (d.page != BALANCING)
    d.angleTarget = 0;

  updateSensors(s);

  // --------------------------------------------------------------------------
  // PID SAVING
  // --------------------------------------------------------------------------

  if (d.page == PID_SAVING) {

    d.ready = false;

    d.reason = "MOTOR OFF";

    return;
  }

  // --------------------------------------------------------------------------
  // PID TUNING
  // --------------------------------------------------------------------------

  if (d.page == PID_TUNE) {

    d.ready = false;

    d.reason = "MOTOR OFF";

    if (cmd == 'S') {

      stop();

      return;
    }

    if (d.pidField >= PID_FIELD_COUNT)
      d.pidField = PID_KP;

    if (cmd == '>') {

      d.pidField =
          (d.pidField + 1) % PID_FIELD_COUNT;

      d.status = "EDIT PID";

    } else if (cmd == '+' || cmd == '-') {

      const char *names[] = {
        "KP",
        "KI",
        "KD"
      };

      const float steps[] = {
        PID_KP_STEP,
        PID_KI_STEP,
        PID_KD_STEP
      };

      float *values[] = {
        &d.pidKp,
        &d.pidKi,
        &d.pidKd
      };

      int i = findParam(names[d.pidField]);

      if (i >= 0) {

        float step = steps[d.pidField];

        float delta = cmd == '+'
                      ? step
                      : -step;

        float v = *values[d.pidField] + delta;

        v = roundf(v * 10.0f) / 10.0f;

        *values[d.pidField] = fclamp(
            v,
            PTAB[i].lo,
            PTAB[i].hi
        );

        d.status = "EDIT PID";
      }

    } else if (cmd == 'V') {

      Params candidate = P;

      candidate.kp = d.pidKp;

      candidate.ki = d.pidKi;

      candidate.kd = d.pidKd;

      if (!paramsValid(candidate)) {

        d.status = "PID INVALID";

        return;
      }

      // Core 0 menyimpan parameter.
      // PID aktif diganti setelah NVS sukses.

      d.page = PID_SAVING;

      d.status = "SAVING PID";
    }

    return;
  }

  // --------------------------------------------------------------------------
  // STOP COMMAND
  // --------------------------------------------------------------------------

  if (cmd == 'S') {

    stop();

    return;
  }

  // --------------------------------------------------------------------------
  // HARDWARE PROTECTION
  // --------------------------------------------------------------------------

  if (motionPage() || d.page == SETTLING) {

    if (const char *why = hardwareReason(s, false)) {

      fail(

          why,

          !s.encOK || s.limitL || s.limitR
      );

      return;
    }
  }

  // --------------------------------------------------------------------------
  // RESET SAVED TRACK SPAN
  // --------------------------------------------------------------------------

  if (cmd == 'X') {

    if (motionPage() ||

        d.page == SETTLING ||

        d.page == SAVING ||

        motorActive(s.ms) ||

        d.motorOn) {

      d.status = "STOP DULU";

    } else {

      savedSpan = 0;
      savedSign = 0;

      d.savedSpan = 0;
      d.savedSign = 0;

      d.referenced = false;
      d.trackOK = false;

      d.span = 0;
      posPrevOK = false;

      d.status = "SPAN DIHAPUS";
    }

    return;
  }

  // --------------------------------------------------------------------------
  // MODE COMMAND
  // --------------------------------------------------------------------------

  if (cmd == 'B' ||

      cmd == 'W' ||

      cmd == 'T' ||

      cmd == 'K' ||

      cmd == 'C' ||

      cmd == 'P' ||

      cmd == 'M') {

    go(cmd, s);

    return;
  }

  updateReady(s);

  // --------------------------------------------------------------------------
  // MENU NAVIGATION
  // --------------------------------------------------------------------------

  if (cmd == 'N' && d.page == MENU) {

    d.menu = (d.menu + 1) % MODE_COUNT;

    d.status = "SELECT MODE";
  }

  // --------------------------------------------------------------------------
  // START BUTTON
  // --------------------------------------------------------------------------

  if (cmd == 'A') {

    switch (d.page) {

      case MENU:

        openMode();

        return;

      case CAL_ANGLE:

        capture(s);

        return;

      case TRACKM:

        captureTrackM(s);

        return;

      case CONFIRM:

        if (d.menu == MODE_BAL ||
            d.menu == MODE_SWING) {

          // Referensi kanan lalu langsung
          // homing menuju tengah.

          if (!referenceRight(s))
            return;

          startHome(s, true);

        } else {

          if (forceTrack || !d.trackOK)
            startTrack(s);

          else
            startHome(s);
        }

        break;

      case LIVE:

        if (!d.calibrated) {

          d.status = "NEED CAL";

          return;
        }

        if (motorActive(s.ms) || d.motorOn) {

          d.status = "WAIT MOTOR OFF";

          return;
        }

        if (!d.trackOK || !d.referenced) {

          // Referensi hilang:
          // wajib konfirmasi kanan kembali.

          openMode();

          return;
        }

        if (const char *why = hardwareReason(s, true)) {

          d.status = why;

          return;
        }

        // Original V8:
        // Homing hanya jika cart jauh dari tengah.
        // Setelah HOME OK, START langsung menjalankan
        // Balance atau Swing tanpa homing ulang.

        if (fabsf(d.pos) > START_POS_PCT) {

          startHome(s);

          break;
        }

        if (d.menu == MODE_SWING) {

          if (!map.ok) {

            d.status = "ANGLE MAP BAD";

            return;
          }

          // Original V8:
          // Tidak ada syarat sudut awal Swing.

          startSwing(s);

          break;
        }

        if (!d.ready) {

          d.status = d.reason;

          return;
        }

        startBalance(s);

        break;

      default:

        break;
    }
  }

  // --------------------------------------------------------------------------
  // EXECUTE CURRENT STATE
  // --------------------------------------------------------------------------

  if (d.page == TRACK) {

    trackTick(s);

  } else if (d.page == HOMING) {

    homeTick(s);

  } else if (d.page == SETTLING) {

    settleTick(s);

  } else if (d.page == BALANCING) {

    balanceTick(s);

  } else if (d.page == SWINGING) {

    swingTick(s);
  }

  if (d.page != LIVE)
    d.ready = false;
}


// ============================================================================
// 30. MOTOR ACTIVE STATUS
// ============================================================================

bool Controller::motorActive(uint32_t ms) const {

  return

      motionPage() ||

      int32_t(brakeUntil - ms) > 0;
}