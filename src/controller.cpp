
#include "controller.h"
#include "calibration.h"
#include "params.h"
#include "utils.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>

// ============================================================================
// IP570 V9 HARDWARE OPTIMIZED
//
// Controller     : Cascade PID
// Sampling       : GPTimer 500 Hz
// ADC            : Continuous DMA
// Encoder        : Hardware PCNT
// PWM            : Hardware 11-bit / 20 kHz
// Execution      : Core 1
// ============================================================================

// ============================================================================
// 01. CONTROLLER STATUS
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

float Controller::energyOf(
    float thDeg,
    float wDps
) const {

  float w = wDps * DEG2RAD;

  return cosf(thDeg * DEG2RAD)
       + 0.5f * P.swL / GRAVITY * w * w;
}

// ============================================================================
// 02. ANGLE MAP
// ============================================================================

void Controller::refreshMap() {

  map = buildMap(
      d.active,
      d.calibrated
  );

  d.mapOK = map.ok;
  d.swingMapOK = map.swingOK;
  d.bottomVisible = map.bottomVisible;

  d.edgeLo = map.edgeLo;
  d.edgeHi = map.edgeHi;
  d.mapWhy = map.why;

  est.reset(nowMs);

  trim = 0;
  trimObs = 0;
  trimInt = 0;

  goodObs = 0;
  goodInt = 0;
}

// ============================================================================
// 03. CONTROLLER INITIALIZATION
// ============================================================================

void Controller::init(
    const BootInfo &boot
) {

  d.page = MENU;
  d.menu = MODE_BAL;
  d.step = 0;

  P = boot.params;

  if (!paramsValid(P))
    P = defaultParams();

  d.calibrated = boot.calOK;

  if (boot.calOK)
    d.active = boot.cal;

  d.status = boot.calOK
      ? "CAL LOADED"
      : "NEED CAL";

  d.reason = "INIT";

  d.trackSign = 1;

  // Encoder incremental tidak memiliki
  // referensi absolut setelah reboot.

  d.referenced = false;
  d.trackOK = false;

  if (
      boot.span >= MIN_TRACK_COUNTS &&
      (
          boot.spanSign == 1 ||
          boot.spanSign == -1
      )
  ) {

    savedSpan = boot.span;
    savedSign = boot.spanSign;
  }

  d.savedSpan = savedSpan;
  d.savedSign = savedSign;

  d.pidKp = P.kp;
  d.pidKi = P.ki;
  d.pidKd = P.kd;

  refreshMap();
}

// ============================================================================
// 04. PARAMETER UPDATE
// ============================================================================

void Controller::setParams(
    const Params &p
) {

  if (!paramsValid(p))
    return;

  if (
      fabsf(p.zoff - P.zoff)
      > 1e-6f
  ) {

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
// 05. CART POSITION ESTIMATION
// ============================================================================

void Controller::updatePosition(
    const Sample &s
) {

  if (
      d.referenced &&
      s.encOK &&
      d.span > 0
  ) {

    d.pos = float(
        (double(s.count) - centerRaw)
        * d.trackSign
        * 200.0
        / d.span
    );

    if (
        !posPrevOK ||
        !s.timingOK ||
        s.dt <= 0.0f
    ) {

      d.vel = 0;
      edgeRawVel = 0;

    } else {

      edgeRawVel =
          (d.pos - prevPos) / s.dt;

      d.vel +=
          lpfA(P.velHz, s.dt)
          * (edgeRawVel - d.vel);
    }

    prevPos = d.pos;
    posPrevOK = true;

    if (
        fabsf(d.pos) >
        100.0f + MAX_POS_OVERRUN_PCT
    ) {

      d.referenced = false;
      d.trackOK = false;

      posPrevOK = false;

      d.vel = 0;
      edgeRawVel = 0;

      d.status = "POS OVERRUN";
    }

  } else {

    d.pos = 0;
    d.vel = 0;

    edgeRawVel = 0;

    posPrevOK = false;
  }
}

// ============================================================================
// 06. SENSOR PROCESSING - ADC DMA
// ============================================================================

void Controller::updateSensors(
    const Sample &s
) {

  d.adc = s.adc;
  d.count = s.count;

  d.encOK = s.encOK;

  d.adcDataOK =
      s.adcDataOK &&
      s.adcFresh &&
      !s.adcOverflow &&
      s.adcAgeUs <= ADC_MAX_AGE_US;

  d.adcFresh = s.adcFresh;
  d.adcOverflow = s.adcOverflow;
  d.adcAgeUs = s.adcAgeUs;

  // Bedakan validitas data DMA dengan
  // validitas tegangan potensiometer.

  d.adcOK =
      d.adcDataOK &&
      adcValid(s.adc);

  d.timerOK = s.timerOK;
  d.timingStable = s.timingStable;

  d.dtMs = s.dt * 1000.0f;

  if (!s.encOK) {

    d.referenced = false;
    d.trackOK = false;
  }

  bool wasTracking = est.tracking;

  if (d.adcDataOK) {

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

    // Jangan menggunakan data DMA lama
    // untuk menggerakkan PID.

    est.reset(s.ms);
    est.rawOK = false;
  }

  if (
      wasTracking &&
      !est.tracking
  ) {

    blindSince = s.ms;
  }

  if (
      !est.tracking &&
      !wasTracking &&
      blindSince == 0
  ) {

    blindSince = s.ms;
  }

  d.thetaOK =
      d.adcDataOK && est.tracking;

  d.rawOK =
      d.adcDataOK && est.rawOK;

  d.rawTheta = est.raw;
  d.theta = est.theta;

  d.omega = d.thetaOK
      ? est.omega
      : 0.0f;

  d.energy = d.thetaOK
      ? energyOf(est.theta, est.omega)
      : -9.0f;

  d.trim = trim;

  d.savedSpan = savedSpan;
  d.savedSign = savedSign;

  updatePosition(s);
}

// ============================================================================
// 07. HARDWARE VALIDATION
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

  if (
      !s.adcDataOK ||
      !s.adcFresh ||
      s.adcAgeUs > ADC_MAX_AGE_US
  ) {

    return "ADC DATA INVALID";
  }

  if (
      !s.timerOK ||
      !s.timingOK ||
      !isfinite(s.dt) ||
      s.dt <= 0.0f
  ) {

    return "TIMING FAULT";
  }

  if (
      requireStable &&
      !s.timingStable
  ) {

    return "WAIT TIMING";
  }

  return nullptr;
}

// ============================================================================
// 08. START CONDITION
// ============================================================================

const char *Controller::startReason(
    const Sample &s
) const {

  if (!d.calibrated)
    return "NEED CAL";

  if (!d.trackOK || !d.referenced)
    return "SET RIGHT END";

  if (
      const char *why =
          hardwareReason(s, true)
  ) {

    return why;
  }

  if (d.menu == MODE_SWING) {

    if (!map.swingOK)
      return "SWING MAP BAD";

    return nullptr;
  }

  if (!d.adcOK)
    return "ADC INVALID";

  if (
      !est.tracking ||
      !est.rawOK ||
      fabsf(est.raw - trim) > START_ANGLE ||
      fabsf(est.theta - trim) > START_ANGLE
  ) {

    return "ANGLE NOT ZERO";
  }

  if (fabsf(d.pos) > START_POS_PCT)
    return "NOT CENTER";

  if (fabsf(est.omega) > START_OMEGA)
    return "POLE MOVING";

  if (fabsf(d.vel) > START_VEL_PCT)
    return "CART MOVING";

  return nullptr;
}

// ============================================================================
// 09. START READINESS
// ============================================================================

void Controller::updateReady(
    const Sample &s
) {

  const char *reason =
      startReason(s);

  if (
      d.page != LIVE ||
      (
          d.menu != MODE_BAL &&
          d.menu != MODE_SWING
      ) ||
      reason
  ) {

    readyTracking = false;

    d.ready = false;

    d.reason = reason
        ? reason
        : "-";

    return;
  }

  if (!readyTracking) {

    readyTracking = true;
    readySince = s.ms;
  }

  d.ready =
      d.menu == MODE_SWING ||
      uint32_t(
          s.ms - readySince
      ) >= START_STABLE_MS;

  d.reason = d.ready
      ? "READY"
      : "HOLD STILL";
}

// ============================================================================
// 10. RESET CONTROLLER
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

// ============================================================================
// 11. MOTOR BRAKE
// ============================================================================

void Controller::brake() {

  brakeUntil = nowMs + BRAKE_MS;
}

// ============================================================================
// 12. FAULT HANDLING
// ============================================================================

void Controller::fail(
    const char *reason,
    bool loseReference
) {

  const Page previousPage = d.page;

  if (previousPage == BALANCING)
    keepGoodTrim();

  ++d.faultSeq;

  d.faultAtMs = nowMs;
  d.faultWhy = reason;

  d.fMenu = d.menu;
  d.fPhase = d.swPhase;

  d.fPwm = lastPwm;
  d.fPos = d.pos;
  d.fVel = d.vel;

  d.fTheta = est.tracking
      ? est.theta
      : NAN;

  d.fOmega = d.omega;
  d.fEnergy = d.energy;

  if (
      motionPage() ||
      previousPage == SETTLING
  ) {

    brake();
  }

  // Homing yang gagal harus
  // dikonfirmasi ulang dari ujung kanan.

  if (
      loseReference ||
      previousPage == TRACK ||
      previousPage == HOMING ||
      previousPage == SETTLING
  ) {

    d.referenced = false;
    d.trackOK = false;

    posPrevOK = false;
  }

  d.page = trackMenu()
      ? MENU
      : LIVE;

  d.status = reason;
  d.reason = reason;

  d.trackStep = T_IDLE;
  d.swPhase = SW_NONE;

  resetControl();
}

// ============================================================================
// 13. STOP HANDLING
// ============================================================================

void Controller::stop() {

  Page previousPage = d.page;

  if (d.page == BALANCING)
    keepGoodTrim();

  if (
      motionPage() ||
      d.page == SETTLING
  ) {

    brake();
  }

  resetControl();

  d.trackStep = T_IDLE;
  d.swPhase = SW_NONE;

  if (
      d.page == SAVING ||
      d.page == PID_SAVING
  ) {

    return;
  }

  if (d.page == PID_TUNE) {

    d.pidKp = P.kp;
    d.pidKi = P.ki;
    d.pidKd = P.kd;

    d.page = MENU;
    d.menu = MODE_PID;

    d.status = "PID CANCELLED";

    return;
  }

  if (d.page == CAL_ANGLE) {

    d.step = 0;
    d.page = MENU;

    d.status = "CAL CANCELLED";

  } else if (
      previousPage == HOMING ||
      previousPage == SETTLING
  ) {

    d.referenced = false;
    d.trackOK = false;
    posPrevOK = false;

    d.page = trackMenu()
        ? MENU
        : LIVE;

    d.status = "HOME STOPPED";

  } else if (
      d.page == BALANCING ||
      d.page == SWINGING
  ) {

    d.page = trackMenu()
        ? MENU
        : LIVE;

    d.status = "STOPPED";

  } else if (d.page == TRACK) {

    d.referenced = false;
    d.trackOK = false;
    posPrevOK = false;

    d.page = MENU;

    d.status = "TRACK CANCELLED";

  } else if (d.page != MENU) {

    d.page = MENU;

    d.status = "SELECT MODE";
  }
}

// ============================================================================
// 14. TRACK EDGE PREDICTION
// ============================================================================

const char *Controller::edgeRisk(
    float limit
) const {

  float v =
      fabsf(edgeRawVel) > fabsf(d.vel)
      ? edgeRawVel
      : d.vel;

  float pStop =
      d.pos + v * EDGE_STOP_S;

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
// 15. FRICTION COMPENSATION
// ============================================================================

float Controller::frictionComp(
    float u,
    float dt
) {

  fricLP +=
      lpfA(P.fricHz, dt)
      * (u - fricLP);

  float comp;

  if (P.fricWidth > 0.5f) {

    comp =
        P.fricPwm *
        tanhf(fricLP / P.fricWidth);

  } else {

    comp = fricLP > 0
        ? P.fricPwm
        : (
            fricLP < 0
            ? -P.fricPwm
            : 0.0f
          );
  }

  return u + comp;
}

// ============================================================================
// 16. SELECTIVE MINIMUM PWM
// ============================================================================

float Controller::minimumDrive(
    float u
) const {

  if (!isfinite(u))
    return u;

  // Deadband berdasarkan PWM,
  // bukan sudut pendulum.

  if (
      fabsf(u) <= PWM_DEADBAND
  ) {

    return 0.0f;
  }

  float magnitude = fclamp(
      fabsf(u),
      float(PWM_MIN),
      float(PWM_MAX)
  );

  return copysignf(
      magnitude,
      u
  );
}

// ============================================================================
// 17. MOTOR STALL DETECTION
// ============================================================================

bool Controller::stallCheck(
    const Sample &s,
    const char *msg
) {

  if (
      abs(d.pwm) >= BALANCE_STALL_PWM
  ) {

    if (
        !stallTracking ||

        llabs(
            int64_t(s.count) -
            int64_t(stallCount)
        ) >= BALANCE_PROGRESS_COUNTS
    ) {

      stallTracking = true;
      stallSince = s.ms;
      stallCount = s.count;

    } else if (

        uint32_t(
            s.ms - stallSince
        ) >= BALANCE_STALL_MS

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
// 18. OPEN MODE
// ============================================================================

void Controller::openMode() {

  if (
      motorActive(nowMs) ||
      d.motorOn
  ) {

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
  // ANGLE CALIBRATION
  // --------------------------------------------------------------------------

  if (d.menu == MODE_CAL) {

    d.draft = {};

    d.draft.magic = CAL_MAGIC;
    d.draft.version = CAL_VERSION;

    d.draft.generation =
        d.active.generation;

    for (
        int i = 0;
        i < CAL_STEPS;
        ++i
    ) {

      d.draft.adc[i] = -1;
    }

    d.step = 1;
    d.page = CAL_ANGLE;

    d.status = "CAL START";

    d.calWhy = nullptr;

    return;
  }

  // --------------------------------------------------------------------------
  // MANUAL TRACK
  // --------------------------------------------------------------------------

  if (d.menu == MODE_TRACKM) {

    resetControl();

    d.referenced = false;
    d.trackOK = false;

    posPrevOK = false;

    d.step = 1;

    d.page = TRACKM;

    d.status =
        "GESER KE UJUNG KIRI";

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
  // BALANCE / SWING UP
  // --------------------------------------------------------------------------

  if (!d.calibrated) {

    d.page = LIVE;

    d.status = "NEED CAL";

    return;
  }

  // Track Manual hanya diperlukan
  // jika data span belum tersedia.

  if (

      savedSpan < MIN_TRACK_COUNTS ||

      (
          savedSign != 1 &&
          savedSign != -1
      )

  ) {

    d.page = MENU;

    d.menu = MODE_TRACKM;

    d.status = "UKUR TRACK MANUAL";

    return;
  }

  resetControl();

  forceTrack = false;

  // Referensi ulang dari ujung kanan
  // setiap memasuki Balance atau Swing.

  d.referenced = false;
  d.trackOK = false;

  posPrevOK = false;

  d.vel = 0;
  edgeRawVel = 0;

  d.page = CONFIRM;

  d.status = "SET RIGHT END";

  d.reason = "MOTOR OFF";
}

// ============================================================================
// 19. CAPTURE ANGLE CALIBRATION
// ============================================================================

void Controller::capture(
    const Sample &s
) {

  if (
      !s.adcDataOK ||
      !s.adcFresh ||
      s.adcOverflow ||
      s.adcAgeUs > ADC_MAX_AGE_US
  ) {

    d.status = "WAIT ADC DMA";
    d.calWhy = d.status;

    ++d.calFailSeq;

    return;
  }

  if (
      d.step >= 1 &&
      d.step <= CAL_STEPS
  ) {

    const char *why = calStepWhy(

        d.step,
        d.draft.adc,
        s.adc
    );

    if (why) {

      d.status = why;
      d.calWhy = why;

      ++d.calFailSeq;

      return;
    }

    d.calWhy = nullptr;

    d.draft.adc[d.step - 1] =
        s.adc;

    ++d.step;

    d.status = "CAL RECORDED";
  }

  if (d.step > CAL_STEPS) {

    d.draft.crc =
        angleCalCRC(d.draft);

    if (
        !angleAdcChecks(
            d.draft.adc
        )
    ) {

      d.step = 0;

      d.page = MENU;

      d.status =
          "CAL INVALID-OLD KEPT";

      d.calWhy = d.status;

      ++d.calFailSeq;

      return;
    }

    saveRequested = true;

    d.page = SAVING;

    d.step = 0;

    d.status = "SAVING CAL";
  }
}

// ============================================================================
// 20. CALIBRATION SAVE RESULT
// ============================================================================

void Controller::saved(
    const StorageResult &result
) {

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

  } else {

    d.status =
        "SAVE FAILED - OLD KEPT";
  }

  refreshMap();

  if (

      result.ok &&

      map.ok &&

      map.n < 9

  ) {

    d.status =
        "CAL OK-JAUH DIBUANG";
  }
}

// ============================================================================
// 21. AUTOMATIC TRACK START
// ============================================================================

void Controller::startTrack(
    const Sample &s
) {

  if (!ALLOW_STALL_TRACK) {

    d.page = MENU;

    d.menu = MODE_TRACKM;

    d.status = "UKUR TRACK MANUAL";

    return;
  }

  if (
      const char *why =
          hardwareReason(s, true)
  ) {

    fail(why);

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

// ============================================================================
// 22. TRACK SEEK INITIALIZATION
// ============================================================================

void Controller::beginSeek(
    const Sample &s
) {

  tStepMs = s.ms;
  tBestMs = s.ms;
  tWinMs = s.ms;
  tFastMs = s.ms;

  tStartCount = s.count;
  tBest = s.count;
  tWinCount = s.count;
  tFastCount = s.count;

  tRates[0] = 0;
  tRates[1] = 0;
  tRates[2] = 0;

  tSeek = int(P.seekPwm);

  tBoost = 0;

  tCruise = 0;
  tCruise50 = 0;

  tLowWin = 0;
  tSlowSince = 0;

  tDir = 0;
}

// ============================================================================
// 23. TRACK END DIAGNOSTICS
// ============================================================================

void Controller::trackEnd(
    const char *why,
    const Sample &s
) {

  ++d.tEndSeq;

  d.tEndWhy = why;

  d.tEndCount = s.count;

  d.tEndMoved =
      abs(tBest - tStartCount);

  d.tEndCruise = tCruise;

  d.tEndStep = d.trackStep;
}

// ============================================================================
// 24. AUTOMATIC TRACK CONTROL
// ============================================================================

void Controller::trackTick(
    const Sample &s
) {

  if (
      const char *why =
          hardwareReason(s, false)
  ) {

    fail(why, true);

    return;
  }

  if (d.trackStep == T_PAUSE) {

    d.pwm = 0;

    if (

        uint32_t(
            s.ms - tStepMs
        ) >= TRACK_PAUSE_MS

    ) {

      if (savedSpan > 0) {

        if (

            abs(tMovedLeft) > 50 &&

            (
                (tMovedLeft > 0) ==
                (savedSign > 0)
            )

        ) {

          fail(
              "ARAH SPAN BEDA",
              true
          );

          return;
        }

        int64_t right =

            int64_t(tLeft) +

            int64_t(savedSign) *
            int64_t(savedSpan);

        if (
            right > INT_MAX ||
            right < INT_MIN
        ) {

          fail("SPAN RANGE", true);

          return;
        }

        d.status =
            "PAKAI SPAN TERSIMPAN";

        finishTrack(
            s,
            int(right),
            false
        );

        return;
      }

      d.trackStep = T_RIGHT;

      beginSeek(s);

      d.status =
          "CARI UJUNG KANAN";

      if (abs(tMovedLeft) > 50) {

        tDir =
            tMovedLeft > 0
            ? -1
            : 1;
      }
    }

    return;
  }

  int dir =
      d.trackStep == T_LEFT
      ? -1
      : 1;

  if (

      uint32_t(
          s.ms - tStepMs
      ) >= TRACK_TIMEOUT_MS

  ) {

    trackEnd("TIMEOUT", s);

    fail("TRACK TIMEOUT", true);

    return;
  }

  if (tDir == 0) {

    if (
        abs(s.count - tStartCount)
        >= 30
    ) {

      tDir =
          s.count > tStartCount
          ? 1
          : -1;

      tBest = s.count;
      tBestMs = s.ms;
    }

  } else if (

      (s.count - tBest) *
      tDir >= TRACK_PROGRESS_COUNTS

  ) {

    tBest = s.count;
    tBestMs = s.ms;
  }

  int moved =
      abs(tBest - tStartCount);

  if (tDir == 0)
    moved = 0;

  // --------------------------------------------------------------------------
  // CRUISE RATE
  // --------------------------------------------------------------------------

  if (
      uint32_t(s.ms - tWinMs) >= 100
  ) {

    float rate =

        float(
            abs(s.count - tWinCount)
        ) *

        1000.0f /

        float(s.ms - tWinMs);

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

  // --------------------------------------------------------------------------
  // TRACK IMPACT DETECTION
  // Legacy mode, disabled by default.
  // --------------------------------------------------------------------------

  bool impact = false;

  if (

      uint32_t(
          s.ms - tFastMs
      ) >= 50

  ) {

    float rate50 =

        float(

            (s.count - tFastCount) *

            (tDir ? tDir : 1)

        ) *

        1000.0f /

        float(s.ms - tFastMs);

    tFastMs = s.ms;
    tFastCount = s.count;

    if (

        tDir != 0 &&
        moved >= 50 &&
        rate50 > tCruise50

    ) {

      tCruise50 = rate50;
    }

    bool armed =

        d.trackStep == T_RIGHT &&

        tDir != 0 &&

        tCruise50 > 300.0f &&

        moved >= MIN_TRACK_COUNTS &&

        moved >= abs(tMovedLeft) * 9 / 10;

    tRates[2] = tRates[1];
    tRates[1] = tRates[0];
    tRates[0] = rate50;

    tLowWin = armed
        ? tLowWin + 1
        : 0;

    float avg150 =

        (
            tRates[0] +
            tRates[1] +
            tRates[2]
        ) / 3.0f;

    impact =

        armed &&

        (
            (
                tLowWin >= 3 &&

                avg150 <
                TRACK_IMPACT_FRAC *
                tCruise50
            ) ||

            rate50 <
            TRACK_STOP_FRAC *
            tCruise50
        );
  }

  uint32_t window =

      moved >= MIN_TRACK_COUNTS / 4

      ? TRACK_STALL_MS

      : TRACK_START_MS;

  const char *why = nullptr;

  if (
      uint32_t(s.ms - tBestMs)
      >= window
  ) {

    why = "TAK ADA KEMAJUAN";

  } else if (

      tSlowSince &&

      uint32_t(
          s.ms - tSlowSince
      ) >= 300

  ) {

    why = "LAJU TURUN";

  } else if (

      tDir != 0 &&

      moved >= MIN_TRACK_COUNTS &&

      (tBest - s.count) *
      tDir >= TRACK_REV_COUNTS

  ) {

    why = "PANTUL";

  } else if (impact) {

    why = "BENTUR";
  }

  if (why) {

    if (

        d.trackStep == T_RIGHT &&

        moved < MIN_TRACK_COUNTS / 2 &&

        tBoost < TRACK_MAX_BOOST

    ) {

      ++tBoost;

      tSeek += TRACK_BOOST_PWM;

      tBestMs = s.ms;

      tSlowSince = 0;

    } else if (
        d.trackStep == T_LEFT
    ) {

      trackEnd(why, s);

      tLeft = tBest;

      tMovedLeft =
          tBest - tStartCount;

      d.trackStep = T_PAUSE;

      tStepMs = s.ms;

      d.pwm = 0;

      return;

    } else {

      trackEnd(why, s);

      finishTrack(
          s,
          tBest,
          false
      );

      return;
    }
  }

  d.pwm = dir * iclamp(
      tSeek,
      0,
      PWM_MAX
  );
}

// ============================================================================
// 25. FINISH TRACK MEASUREMENT
// ============================================================================

void Controller::finishTrack(
    const Sample &s,
    int tRight,
    bool manual
) {

  int64_t sp =
      int64_t(tRight) -
      int64_t(tLeft);

  int64_t magnitude = llabs(sp);

  if (
      magnitude < MIN_TRACK_COUNTS ||
      magnitude > INT32_MAX
  ) {

    fail(
        "TRACK RANGE INVALID",
        true
    );

    return;
  }

  if (

      abs(tMovedLeft) > 50 &&

      (
          (tMovedLeft > 0) ==
          (sp > 0)
      )

  ) {

    fail(
        "ARAH ENC/MOTOR?",
        true
    );

    return;
  }

  if (manual) {

    savedSpan = int32_t(magnitude);

    savedSign = sp > 0
        ? 1
        : -1;

    d.savedSpan = savedSpan;
    d.savedSign = savedSign;
  }

  d.spanUsed =

      !manual &&

      d.status &&

      !strcmp(
          d.status,
          "PAKAI SPAN TERSIMPAN"
      );

  d.trackLeft = tLeft;
  d.trackRight = tRight;

  d.span = float(magnitude);

  d.trackSign = sp > 0
      ? 1
      : -1;

  centerRaw =

      (
          double(tLeft) +
          double(tRight)
      ) / 2.0;

  d.referenced = true;
  d.trackOK = true;

  posPrevOK = false;

  d.trackStep = T_IDLE;

  d.status = "TRACK OK";

  updatePosition(s);

  // Track Manual tidak menggerakkan
  // motor setelah perekaman ujung kanan.

  if (manual) {

    d.page = MENU;
    d.menu = MODE_BAL;

    d.pwm = 0;

    d.status =
        "TRACK OK - START HOME";

    return;
  }

  startHome(s);
}

// ============================================================================
// 26. MANUAL TRACK CAPTURE
// ============================================================================

void Controller::captureTrackM(
    const Sample &s
) {

  if (
      motorActive(nowMs) ||
      d.motorOn
  ) {

    d.status = "WAIT MOTOR OFF";

    return;
  }

  if (!s.encOK) {

    d.status = "ENC ERROR";

    return;
  }

  if (d.step == 1) {

    mLeft = s.count;

    d.step = 2;

    d.status =
        "GESER KE UJUNG KANAN";

    return;
  }

  int64_t distance = llabs(

      int64_t(s.count) -
      int64_t(mLeft)
  );

  if (
      distance < MIN_TRACK_COUNTS ||
      distance > INT32_MAX
  ) {

    d.status = "TRACK RANGE INVALID";

    return;
  }

  tLeft = mLeft;

  tMovedLeft = 0;

  d.step = 0;

  finishTrack(
      s,
      s.count,
      true
  );
}

// ============================================================================
// 27. RIGHT END REFERENCE
// ============================================================================

bool Controller::referenceRight(
    const Sample &s
) {

  if (
      motorActive(nowMs) ||
      d.motorOn
  ) {

    d.status = "WAIT MOTOR OFF";

    return false;
  }

  if (!d.calibrated) {

    d.status = "NEED CAL";

    return false;
  }

  if (
      const char *why =
          hardwareReason(s, true)
  ) {

    d.status = why;

    return false;
  }

  if (

      savedSpan < MIN_TRACK_COUNTS ||

      (
          savedSign != 1 &&
          savedSign != -1
      )

  ) {

    d.status = "NEED TRACK MANUAL";

    return false;
  }

  // Posisi kanan dikonfirmasi
  // secara manual oleh pengguna.
  //
  // Tidak boleh diasumsikan secara
  // otomatis hanya dari encoder.

  int64_t rightCount =
      int64_t(s.count);

  int64_t leftCount =

      rightCount -

      int64_t(savedSign) *
      int64_t(savedSpan);

  if (
      leftCount > INT_MAX ||
      leftCount < INT_MIN
  ) {

    d.status = "REF RANGE ERROR";

    return false;
  }

  d.trackRight = int(rightCount);
  d.trackLeft = int(leftCount);

  d.span = float(savedSpan);

  d.trackSign = savedSign;

  centerRaw =

      (
          double(rightCount) +
          double(leftCount)
      ) / 2.0;

  d.referenced = true;
  d.trackOK = true;

  d.spanUsed = true;

  d.trackStep = T_IDLE;

  posPrevOK = false;

  d.vel = 0;
  edgeRawVel = 0;

  updatePosition(s);

  if (

      !d.referenced ||

      fabsf(d.pos - 100.0f) > 0.1f

  ) {

    d.referenced = false;
    d.trackOK = false;

    posPrevOK = false;

    d.status = "RIGHT REF ERROR";

    return false;
  }

  d.status = "RIGHT REF OK";

  return true;
}

// ============================================================================
// 28. HOMING INITIALIZATION
// ============================================================================

void Controller::startHome(
    const Sample &s,
    bool confirmedRight
) {

  if (
      const char *why =
          hardwareReason(s, true)
  ) {

    fail(why, true);

    return;
  }

  if (
      !d.referenced ||
      !d.trackOK
  ) {

    fail("HOME NOT READY");

    return;
  }

  bool rightHomeAllowed =

      confirmedRight &&

      (
          d.menu == MODE_BAL ||
          d.menu == MODE_SWING
      ) &&

      d.page == CONFIRM &&

      fabsf(
          d.pos - 100.0f
      ) <= 0.1f;

  if (
      confirmedRight &&
      !rightHomeAllowed
  ) {

    fail("RIGHT REF ERROR", true);

    return;
  }

  // Pengecualian batas ujung hanya
  // untuk homing setelah konfirmasi
  // posisi kanan.

  if (

      !ALLOW_STALL_TRACK &&

      fabsf(d.pos) > 90.0f &&

      !rightHomeAllowed

  ) {

    fail(
        "GESER CART DARI UJUNG",
        true
    );

    return;
  }

  homeDir = confirmedRight

      ? -1

      : (
          d.pos > 0
          ? -1
          : 1
        );

  homeSince = s.ms;
  progressSince = s.ms;

  homeStartPos = d.pos;

  bestDistance = fabsf(d.pos);

  homeProgressCount = s.count;

  d.homeProgress = 0;

  d.page = HOMING;

  d.status = "KE TENGAH";

  if (
      fabsf(d.pos) <= HOME_TOL_PCT
  ) {

    enterSettle(s);
  }
}

// ============================================================================
// 29. HOMING CONTROL
// ============================================================================

void Controller::homeTick(
    const Sample &s
) {

  if (
      const char *why =
          hardwareReason(s, false)
  ) {

    fail(why, true);

    return;
  }

  if (!d.referenced) {

    fail("HOME REF LOST", true);

    return;
  }

  if (

      uint32_t(
          s.ms - homeSince
      ) >= HOME_TIMEOUT_MS

  ) {

    fail("HOME TIMEOUT", true);

    return;
  }

  // Dari kanan harus bergerak
  // menuju kiri atau tengah.

  if (

      homeStartPos >= 99.9f &&

      homeDir == -1 &&

      d.pos >
      100.0f + HOME_RIGHT_OVERRUN_PCT

  ) {

    fail("HOME WRONG DIR", true);

    return;
  }

  float distance =
      fabsf(d.pos);

  if (

      (d.pos - homeStartPos) *
      homeDir < -HOME_WRONG_PCT ||

      distance >
      bestDistance + HOME_WRONG_PCT

  ) {

    fail("HOME WRONG DIR", true);

    return;
  }

  if (

      distance <= HOME_TOL_PCT ||

      d.pos * homeDir >= 0

  ) {

    enterSettle(s);

    return;
  }

  bestDistance = fminf(
      bestDistance,
      distance
  );

  d.homeProgress = fclamp(

      100.0f *

      (
          1.0f -
          distance /

          fmaxf(
              fabsf(homeStartPos),
              1.0f
          )
      ),

      0.0f,

      100.0f
  );

  double progress =

      (
          double(s.count) -
          double(homeProgressCount)
      ) *

      d.trackSign *

      homeDir;

  if (
      progress >= HOME_PROGRESS_COUNTS
  ) {

    progressSince = s.ms;

    homeProgressCount = s.count;
  }

  if (

      uint32_t(
          s.ms - progressSince
      ) >= HOME_STALL_MS

  ) {

    fail("HOME NO MOTION", true);

    return;
  }

  float frac = fclamp(

      (distance - HOME_SLOW_PCT) /

      (100.0f - HOME_SLOW_PCT),

      0.0f,

      1.0f
  );

  float output =

      HOME_PWM_SLOW +

      (
          HOME_PWM_FAST -
          HOME_PWM_SLOW
      ) * frac;

  // Kecepatan homing tetap sesuai
  // parameter homing yang sudah ada.

  precisePwm =

      homeDir *

      fclamp(
          output,
          0.0f,
          float(PWM_MAX)
      );

  preciseValid = true;

  d.pwm = int(
      lroundf(precisePwm)
  );
}

// ============================================================================
// 30. HOME SETTLING
// ============================================================================

void Controller::enterSettle(
    const Sample &s
) {

  brake();

  precisePwm = 0;
  preciseValid = false;

  d.pwm = 0;

  d.page = SETTLING;

  settleSince = s.ms;

  settleQuiet = false;

  d.status = "HOME SETTLING";
}

void Controller::settleTick(
    const Sample &s
) {

  if (

      !d.referenced ||

      hardwareReason(s, false)

  ) {

    fail("HOME SETTLE ERR", true);

    return;
  }

  if (

      uint32_t(
          s.ms - settleSince
      ) >= HOME_SETTLE_TIMEOUT_MS

  ) {

    fail("HOME NOT SETTLED");

    return;
  }

  if (
      fabsf(d.vel) <= START_VEL_PCT
  ) {

    if (!settleQuiet) {

      settleQuiet = true;

      settleQuietSince = s.ms;
    }

    if (

        uint32_t(
            s.ms - settleQuietSince
        ) >= HOME_SETTLE_MS

    ) {

      d.homeProgress = 100;

      if (
          fabsf(d.pos) > START_POS_PCT
      ) {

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
// 31. OUTER POSITION CONTROL
// ============================================================================

float Controller::positionTilt(
    float dt,
    bool catching
) {

  float maxTilt = catching

      ? fmaxf(
          P.posMaxTilt,
          SW_CATCH_TILT
        )

      : P.posMaxTilt;

  float rate = catching

      ? fmaxf(
          P.posTiltRate,
          SW_CATCH_RATE
        )

      : P.posTiltRate;

  float vx =

      fabsf(d.vel) > POS_KD_BOOST_DB

      ? (

          d.vel > 0

          ? d.vel - POS_KD_BOOST_DB

          : d.vel + POS_KD_BOOST_DB

        )

      : 0.0f;

  float desired = fclamp(

      P.posKp * (0.0f - d.pos) -

      P.posKd * d.vel -

      POS_KD_BOOST * vx,

      -maxTilt,

      maxTilt
  );

  float step =

      rate *

      fminf(
          dt,
          SAMPLE_MS * 0.001f
      );

  return

      tiltState +

      fclamp(
          desired - tiltState,
          -step,
          step
      );
}

// ============================================================================
// 32. AUTOMATIC TRIM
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

  float v =
      d.vel * TRACK_MM * 5e-6f;

  float a1 =
      lpfA(TRIM_OBS_LPF_HZ, dt);

  if (!obsInit) {

    obsV = v;

    obsTh = est.theta;

    obsInit = true;

    return;
  }

  float vPrev = obsV;

  obsV += a1 * (v - obsV);

  obsTh +=

      a1 *

      (est.theta - obsTh);

  float acc =
      (obsV - vPrev) / dt;

  float off = fclamp(

      obsTh -

      atanf(acc / GRAVITY)
      / DEG2RAD,

      -TRIM_MAX,

      TRIM_MAX
  );

  bool fast =

      uint32_t(
          nowMs - balStartMs
      ) < TRIM_FAST_MS;

  bool quiet =

      fabsf(d.vel) < TRIM_QUIET_VEL &&

      fabsf(est.omega) <
      TRIM_QUIET_DPS &&

      fabsf(d.pos) < TRIM_QUIET_POS;

  if (!quiet)
    quietOn = false;

  if (

      !quiet &&

      !(
          fast &&

          fabsf(est.omega) <
          2.0f * TRIM_QUIET_DPS
      )

  ) {

    return;
  }

  if (
      quiet &&
      !quietOn
  ) {

    quietOn = true;

    quietSince = nowMs;
  }

  trimObs +=

      lpfA(

          fast

          ? TRIM_OBS_ADAPT_HZ

          : TRIM_OBS_SLOW_HZ,

          dt

      ) *

      (off - trimObs);

  if (

      fast ||

      (

          fabsf(d.pos) < TRIM_INT_POS &&

          fabsf(d.vel) < TRIM_INT_VEL

      )

  ) {

    trimInt = fclamp(

        trimInt -
        P.posKi * d.pos * dt,

        -TRIM_MAX,

        TRIM_MAX
    );
  }

  trim = fclamp(

      trimObs + trimInt,

      -TRIM_MAX,

      TRIM_MAX
  );

  if (

      quietOn &&

      uint32_t(
          nowMs - quietSince
      ) >= TRIM_GOOD_MS

  ) {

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
// 33. PRBS EXCITATION
// ============================================================================

int Controller::excitation(
    uint32_t ms
) {

  if (P.excPwm < 0.5f) {

    excVal = 0;

    return 0;
  }

  if (
      int32_t(ms - excNext) >= 0
  ) {

    excNext = ms + EXC_BIT_MS;

    uint16_t bit =

        (

            (lfsr >> 0) ^

            (lfsr >> 2) ^

            (lfsr >> 3) ^

            (lfsr >> 5)

        ) & 1u;

    lfsr = uint16_t(

        (lfsr >> 1) |

        (bit << 15)
    );

    excVal =

        (lfsr & 1u)

        ? int(P.excPwm)

        : -int(P.excPwm);
  }

  return excVal;
}

// ============================================================================
// 34. START PID BALANCE
// ============================================================================

void Controller::startBalance(
    const Sample &s
) {

  if (
      const char *why =
          startReason(s)
  ) {

    d.status = why;

    return;
  }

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
// 35. BALANCE PID CONTROL
// ============================================================================

void Controller::balanceTick(
    const Sample &s
) {

  if (
      const char *why =
          hardwareReason(s, false)
  ) {

    fail(why, !s.encOK);

    return;
  }

  if (!d.referenced) {

    fail("ENC/REF FAULT", true);

    return;
  }

  if (!est.tracking) {

    if (
        !swingRecover(
            s,
            "ANGLE LOST"
        )
    ) {

      fail("ANGLE LOST");
    }

    return;
  }

  if (

      (
          est.rawOK &&

          fabsf(est.raw) >= ANGLE_LIMIT
      ) ||

      fabsf(est.theta) >= ANGLE_LIMIT

  ) {

    if (
        !swingRecover(
            s,
            "ANGLE LIMIT"
        )
    ) {

      fail("ANGLE LIMIT");
    }

    return;
  }

  if (

      swCatching &&

      uint32_t(
          s.ms - capturedMs
      ) > SW_RETRY_WINDOW_MS

  ) {

    swCatching = false;

    d.status = "SWING UP OK";
  }

  if (d.pos <= -BALANCE_LIMIT_PCT) {

    if (
        !swingRecover(
            s,
            "LEFT LIMIT"
        )
    ) {

      fail("LEFT LIMIT");
    }

    return;
  }

  if (d.pos >= BALANCE_LIMIT_PCT) {

    if (
        !swingRecover(
            s,
            "RIGHT LIMIT"
        )
    ) {

      fail("RIGHT LIMIT");
    }

    return;
  }

  if (
      const char *risk =
          edgeRisk(BALANCE_LIMIT_PCT)
  ) {

    if (!swingRecover(s, risk))
      fail(risk);

    return;
  }

  // --------------------------------------------------------------------------
  // OUTER LOOP
  // --------------------------------------------------------------------------

  bool catching =

      d.menu == MODE_SWING &&

      capturedMs != 0 &&

      uint32_t(
          s.ms - capturedMs
      ) < SW_CATCH_MS;

  tiltState =

      positionTilt(
          s.dt,
          catching
      );

  updateTrim(
      s.dt,
      catching
  );

  d.angleTarget =
      tiltState + trim;

  d.trim = trim;

  // --------------------------------------------------------------------------
  // INNER PID
  // --------------------------------------------------------------------------

  float error =

      est.theta -

      d.angleTarget;

  float kd = P.kd;

  int32_t capLeft =

      int32_t(
          capUntil - s.ms
      );

  if (

      capLeft > 0 &&

      P.swCapKd > P.kd

  ) {

    kd +=

        (P.swCapKd - P.kd) *

        float(capLeft) /

        float(SW_CAP_BLEND_MS);
  }

  float p = P.kp * error;

  float deriv =
      kd * est.omega;

  // --------------------------------------------------------------------------
  // INTEGRAL ANTI-WINDUP
  // --------------------------------------------------------------------------

  float cand = fclamp(

      integral + error * s.dt,

      -INTEGRAL_LIMIT,

      INTEGRAL_LIMIT
  );

  float prop =

      p +

      P.ki * cand +

      deriv;

  if (

      P.ki > 0 &&

      (

          fabsf(prop) <= PWM_MAX ||

          (
              prop > PWM_MAX &&
              error < 0
          ) ||

          (
              prop < -PWM_MAX &&
              error > 0
          )

      )

  ) {

    integral = cand;
  }

  d.exc =
      excitation(s.ms);

  float u =

      p +

      P.ki * integral +

      deriv +

      d.exc;

  d.rawPWM = u;

  if (!isfinite(u)) {

    fail("PID NONFINITE");

    return;
  }

  // --------------------------------------------------------------------------
  // FRICTION + SELECTIVE PWM FLOOR
  // --------------------------------------------------------------------------

  float compensated =
      frictionComp(u, s.dt);

  if (!isfinite(compensated)) {

    fail("PID NONFINITE");

    return;
  }

  float out = 0.0f;

  // Jangan memaksa PWM minimum
  // ketika PID meminta berhenti.
  //
  // Jangan mengikuti kompensasi
  // gesek yang masih berlawanan
  // dengan arah perintah PID.

  if (

      fabsf(u) > PWM_DEADBAND &&

      compensated * u > 0

  ) {

    out = minimumDrive(
        compensated
    );
  }

  // Final saturation.

  out = fclamp(

      out,

      -float(PWM_MAX),

      float(PWM_MAX)
  );

  precisePwm = out;

  preciseValid = true;

  d.pwm = int(
      lroundf(out)
  );

  stallCheck(
      s,
      "MOTOR/ENC STALL"
  );
}

// ============================================================================
// 36. START SWING UP
// ============================================================================

void Controller::startSwing(
    const Sample &s
) {

  if (
      const char *why =
          startReason(s)
  ) {

    d.status = why;

    return;
  }

  resetControl();

  swStartMs = s.ms;

  swPhaseMs = s.ms;

  if (!est.tracking)
    blindSince = s.ms;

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
// 37. SWING RECOVERY INITIALIZATION
// ============================================================================

bool Controller::swingRecover(
    const Sample &s,
    const char *why
) {

  if (d.menu != MODE_SWING)
    return false;

  if (
      hardwareReason(s, false)
  ) {

    return false;
  }

  if (d.page == BALANCING) {

    keepGoodTrim();

    if (!swCatching) {

      swStartMs = s.ms;

      d.swAttempts = 0;
    }
  }

  if (
      d.swAttempts >= SW_MAX_RETRIES
  ) {

    fail("SWING RETRY LIMIT");

    return true;
  }

  ++d.swAttempts;

  d.swRetryWhy = why;

  d.rPos = d.pos;

  d.rTheta = est.tracking

      ? est.theta

      : NAN;

  swCatching = false;

  capturedMs = 0;

  stallTracking = false;

  integral = 0;

  tiltState = 0;

  d.angleTarget = 0;

  fricLP = 0;

  precisePwm = 0;
  preciseValid = false;

  d.pwm = 0;

  d.page = SWINGING;

  swPhaseMs = s.ms;

  if (

      est.tracking &&

      fabsf(d.pos) <=
      SW_CAPTURE_POS + 5.0f &&

      fabsf(d.vel) <= 60.0f

  ) {

    d.swPhase = SW_PUMP;

    swReachedTop = false;

    eHold = -1.0f;

    d.status = "SWING ULANG";

  } else {

    d.swPhase = SW_REC;

    recStartMs = s.ms;

    recArrived = false;

    recQuiet = false;

    recDir = 0;

    recBestDistance =
        fabsf(d.pos);

    d.status = "PULIH: REM";
  }

  return true;
}

// ============================================================================
// 38. SWING RECOVERY CONTROL
// ============================================================================

void Controller::recoverTick(
    const Sample &s
) {

  if (

      d.page != SWINGING ||

      d.swPhase != SW_REC

  ) {

    return;
  }

  if (
      const char *why =
          hardwareReason(s, false)
  ) {

    fail(why, true);

    return;
  }

  if (!d.referenced) {

    fail("REC REF LOST", true);

    return;
  }

  if (

      fabsf(d.pos) >= EDGE_HARD_PCT ||

      edgeRisk(EDGE_HARD_PCT)

  ) {

    fail("REC EDGE RISK", true);

    return;
  }

  uint32_t el =
      s.ms - recStartMs;

  if (
      el >= SW_REC_TIMEOUT_MS
  ) {

    fail("SWING PULIH GAGAL");

    return;
  }

  d.pwm = 0;

  d.rawPWM = 0;

  precisePwm = 0;

  preciseValid = false;

  if (el < SW_REC_BRAKE_MS) {

    d.status = "PULIH: REM";

    return;
  }

  if (!recArrived) {

    if (recDir == 0) {

      recDir = d.pos > 0
          ? -1
          : 1;

      recBestDistance =
          fabsf(d.pos);
    }

    if (

        fabsf(d.pos) >

        recBestDistance +
        HOME_WRONG_PCT

    ) {

      fail("REC WRONG DIR", true);

      return;
    }

    recBestDistance = fminf(

        recBestDistance,

        fabsf(d.pos)
    );

    if (

        fabsf(d.pos) <= SW_REC_TOL_PCT ||

        d.pos * recDir >= 0

    ) {

      recArrived = true;

      recArriveMs = s.ms;

    } else {

      float frac = fclamp(

          (
              fabsf(d.pos) -
              HOME_SLOW_PCT
          ) /

          (
              100.0f -
              HOME_SLOW_PCT
          ),

          0.0f,

          1.0f
      );

      float output =

          HOME_PWM_SLOW +

          (
              HOME_PWM_FAST -
              HOME_PWM_SLOW
          ) * frac;

      // Recovery juga tunduk pada
      // maksimum PWM mode Swing.

      float recoveryMax = fminf(

          float(PWM_MAX),

          P.swPwmMax
      );

      precisePwm =

          recDir *

          fclamp(

              output,

              0.0f,

              recoveryMax
          );

      preciseValid = true;

      d.pwm = int(
          lroundf(precisePwm)
      );

      d.status =
          "PULIH: KE TENGAH";

      stallCheck(

          s,

          "SWING MOTOR STALL"
      );

      return;
    }
  }

  d.status = "PULIH: TUNGGU DIAM";

  if (fabsf(d.vel) <= 15.0f) {

    if (!recQuiet) {

      recQuiet = true;

      recQuietSince = s.ms;
    }

  } else {

    recQuiet = false;
  }

  bool settled =

      recQuiet &&

      uint32_t(
          s.ms - recQuietSince
      ) >= SW_REC_QUIET_MS;

  if (

      !settled &&

      uint32_t(
          s.ms - recArriveMs
      ) >= SW_REC_SETTLE_MAX_MS

  ) {

    fail("REC NOT SETTLED");

    return;
  }

  if (settled) {

    bool swingingNow =

        est.tracking &&

        energyOf(
            est.theta,
            est.omega
        ) > -1.0f + SW_KICK_EXIT_E;

    d.swPhase = swingingNow

        ? SW_PUMP

        : SW_KICK;

    swPhaseMs = s.ms;

    swReachedTop = false;

    eHold = -1.0f;

    fricLP = 0;

    stallTracking = false;

    d.status = swingingNow

        ? "SWING ULANG"

        : "SWING KICK";
  }
}

// ============================================================================
// 39. SWING UP CONTROL
// ============================================================================

void Controller::swingTick(
    const Sample &s
) {

  // --------------------------------------------------------------------------
  // HARDWARE AND TRACK SAFETY
  // --------------------------------------------------------------------------

  if (
      const char *why =
          hardwareReason(s, false)
  ) {

    fail(why, !s.encOK);

    return;
  }

  if (

      uint32_t(
          s.ms - swStartMs
      ) >= SW_TOTAL_TIMEOUT_MS

  ) {

    fail("SWING TIMEOUT");

    return;
  }

  if (
      fabsf(d.pos) >= EDGE_HARD_PCT
  ) {

    fail("SWING HARD EDGE", true);

    return;
  }

  if (!map.swingOK) {

    fail("SWING MAP BAD");

    return;
  }

  if (!d.referenced) {

    fail("ENC/REF FAULT", true);

    return;
  }

  // ADC DMA yang valid tidak selalu
  // berarti sudut dapat dipetakan.
  //
  // Sektor buta potensiometer tetap
  // ditangani oleh algoritma Swing.

  if (!est.tracking) {

    uint32_t since =

        int32_t(
            blindSince - swStartMs
        ) > 0

        ? blindSince

        : swStartMs;

    if (

        uint32_t(
            s.ms - since
        ) >= SW_NOANGLE_MS

    ) {

      fail("SUDUT TAK TERBACA");

      return;
    }
  }

  if (d.swPhase == SW_REC) {

    recoverTick(s);

    return;
  }

  if (
      fabsf(d.pos) >= P.swLimitPct
  ) {

    swingRecover(

        s,

        d.pos < 0

        ? "SWING LEFT LIMIT"

        : "SWING RIGHT LIMIT"
    );

    return;
  }

  if (
      const char *risk =
          edgeRisk(P.swLimitPct)
  ) {

    swingRecover(s, risk);

    return;
  }

  if (

      est.tracking &&

      fabsf(est.omega) > SW_MAX_DPS

  ) {

    fail("SWING OVERSPEED");

    return;
  }

  // --------------------------------------------------------------------------
  // SWING TO BALANCE CAPTURE
  // --------------------------------------------------------------------------

  if (

      est.tracking &&

      est.rawOK &&

      fabsf(est.theta) <= P.swCapDeg &&

      fabsf(est.raw) <=
      P.swCapDeg + 3.0f &&

      fabsf(est.omega) <= P.swCapDps &&

      fabsf(d.pos) <= SW_CAPTURE_POS &&

      fabsf(d.vel) <= SW_CAPTURE_VEL

  ) {

    integral = 0;

    stallTracking = false;

    d.angleTarget = 0;

    tiltState = 0;

    d.swPhase = SW_NONE;

    excNext = s.ms;

    capUntil =
        s.ms + SW_CAP_BLEND_MS;

    swCatching = true;

    capturedMs = s.ms;

    balStartMs =
        s.ms + SW_CATCH_MS;

    obsInit = false;

    d.page = BALANCING;

    d.status = "SWING CAPTURED";

    balanceTick(s);

    return;
  }

  // --------------------------------------------------------------------------
  // NATURAL PERIOD AND ENERGY PUMPING
  // --------------------------------------------------------------------------

  float w0 =
      sqrtf(GRAVITY / P.swL);

  float u = 0.0f;

  if (d.swPhase == SW_KICK) {

    float T0 =

        6.2831853f /

        w0 *

        1000.0f;

    float el =

        float(
            s.ms - swPhaseMs
        );

    int k =

        el < 0.25f * T0

        ? 0

        : 1 + int(

            (
                el - 0.25f * T0
            ) /

            (0.5f * T0)
          );

    u =

        (
            (k & 1)
            ? -1.0f
            : 1.0f
        ) *

        P.swKickPwm;

    d.status = "SWING KICK";

    bool big =

        est.tracking &&

        energyOf(
            est.theta,
            est.omega
        ) > -1.0f + SW_KICK_EXIT_E;

    if (

        big ||

        (
            k >= SW_KICK_HALVES &&
            est.tracking
        )

    ) {

      d.swPhase = SW_PUMP;

      swPhaseMs = s.ms;

    } else if (
        k >= SW_KICK_HALVES
    ) {

      d.status = "SWING KICK (SUDUT?)";
    }

  } else {

    if (est.tracking) {

      float Elive =
          energyOf(
              est.theta,
              est.omega
          );

      if (
          fabsf(est.theta) <
          SW_EHOLD_DEG
      ) {

        eHold = Elive;

        swReachedTop = true;

      } else if (!swReachedTop) {

        eHold = Elive;
      }

      float E = eHold;

      float dE =
          E - P.swEref;

      float sn =
          sinf(
              est.theta * DEG2RAD
          );

      if (E > d.swMaxE)
        d.swMaxE = E;

      u =

          P.swKe *

          dE *

          sn;

      if (

          fabsf(dE) > 0.01f &&

          fabsf(sn) > 0.15f &&

          fabsf(u) < P.swPumpMin

      ) {

        u = u < 0

            ? -P.swPumpMin

            : P.swPumpMin;
      }

      d.status = dE < 0

          ? "SWING PUMP"

          : "SWING NEAR TOP";

    } else {

      u = 0;

      d.status = "SWING BLIND";

      if (

          uint32_t(
              s.ms - blindSince
          ) > SW_BLIND_RESTART_MS

      ) {

        d.swPhase = SW_KICK;

        swPhaseMs = s.ms;
      }
    }
  }

  if (est.tracking)
    lastSwingU = u;

  // --------------------------------------------------------------------------
  // CART CENTERING
  // --------------------------------------------------------------------------

  u +=

      -P.swKx * d.pos -

      P.swKv * d.vel;

  if (!isfinite(u)) {

    fail("SWING NONFINITE");

    return;
  }

  // --------------------------------------------------------------------------
  // SWING SOFT LIMIT
  // --------------------------------------------------------------------------

  float pPred =
      d.pos + d.vel * 0.15f;

  float hardSoft =
      P.swLimitPct - 5.0f;

  float softScale = 1.0f;

  if (
      fabsf(pPred) > P.swSoftPct
  ) {

    softScale = fclamp(

        (
            hardSoft -
            fabsf(pPred)
        ) /

        fmaxf(

            hardSoft -
            P.swSoftPct,

            1.0f
        ),

        0.0f,

        1.0f
    );
  }

  // Pertahankan pengurangan
  // perintah energi seperti V8.

  if (u * pPred > 0) {

    u *= softScale;
  }

  d.rawPWM = u;

  // --------------------------------------------------------------------------
  // FRICTION COMPENSATION
  // --------------------------------------------------------------------------

  float out =
      frictionComp(u, s.dt);

  if (!isfinite(out)) {

    fail("SWING NONFINITE");

    return;
  }

  // --------------------------------------------------------------------------
  // SELECTIVE MINIMUM PWM
  // --------------------------------------------------------------------------

  if (

      fabsf(u) <= PWM_DEADBAND ||

      out * u <= 0

  ) {

    out = 0;

  } else {

    // Jangan menaikkan PWM minimum
    // apabila sedang dikurangi oleh
    // soft limit ke arah luar.

    bool outwardSoft =

        out * pPred > 0 &&

        softScale < 1.0f;

    if (!outwardSoft) {

      out = minimumDrive(out);
    }
  }

  // --------------------------------------------------------------------------
  // FINAL SWING LIMIT
  // --------------------------------------------------------------------------

  float swingMax = fminf(

      P.swPwmMax,

      float(PWM_MAX)
  );

  out = fclamp(

      out,

      -swingMax,

      swingMax
  );

  // Proteksi terakhir mencakup
  // friction compensation dan
  // minimum PWM.

  if (out * pPred > 0) {

    float allowed =

        swingMax *

        softScale;

    out = fclamp(

        out,

        -allowed,

        allowed
    );

    if (
        fabsf(pPred) >= hardSoft
    ) {

      out = 0;
    }
  }

  precisePwm = out;

  preciseValid = true;

  d.pwm = int(
      lroundf(out)
  );

  stallCheck(

      s,

      "SWING MOTOR STALL"
  );
}

// ============================================================================
// 40. SERIAL MODE COMMAND
// ============================================================================

void Controller::go(
    char cmd,
    const Sample &s
) {

  (void)s;

  if (

      motionPage() ||

      motorActive(nowMs) ||

      d.motorOn ||

      d.page == SETTLING ||

      d.page == SAVING ||

      d.page == PID_TUNE ||

      d.page == PID_SAVING

  ) {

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
// 41. MAIN STATE MACHINE
// ============================================================================

void Controller::tick(
    const Sample &s,
    char cmd
) {

  nowMs = s.ms;

  lastPwm = d.pwm;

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

    if (
        d.pidField >= PID_FIELD_COUNT
    ) {

      d.pidField = PID_KP;
    }

    if (cmd == '>') {

      d.pidField =

          (
              d.pidField + 1
          ) % PID_FIELD_COUNT;

      d.status = "EDIT PID";

    } else if (
        cmd == '+' ||
        cmd == '-'
    ) {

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

      int i =
          findParam(
              names[d.pidField]
          );

      if (i >= 0) {

        float step =
            steps[d.pidField];

        float delta =
            cmd == '+'
            ? step
            : -step;

        float v =

            *values[d.pidField] +

            delta;

        v = roundf(v * 10.0f)
            / 10.0f;

        *values[d.pidField] =

            fclamp(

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

      d.page = PID_SAVING;

      d.status = "SAVING PID";
    }

    return;
  }

  // --------------------------------------------------------------------------
  // STOP
  // --------------------------------------------------------------------------

  if (cmd == 'S') {

    stop();

    return;
  }

  // --------------------------------------------------------------------------
  // REAL-TIME HARDWARE SAFETY
  // --------------------------------------------------------------------------

  if (

      motionPage() ||

      d.page == SETTLING

  ) {

    if (
        const char *why =
            hardwareReason(s, true)
    ) {

      fail(

          why,

          !s.encOK ||
          s.limitL ||
          s.limitR
      );

      return;
    }
  }

  // --------------------------------------------------------------------------
  // HARD TRACK PROTECTION
  // --------------------------------------------------------------------------

  if (

      (
          d.page == BALANCING ||
          d.page == SWINGING
      ) &&

      d.referenced &&

      fabsf(d.pos) >= EDGE_HARD_PCT

  ) {

    fail("HARD EDGE", true);

    return;
  }

  // --------------------------------------------------------------------------
  // CLEAR SAVED TRACK SPAN
  // --------------------------------------------------------------------------

  if (cmd == 'X') {

    if (

        motionPage() ||

        d.page == SETTLING ||

        motorActive(nowMs) ||

        d.motorOn

    ) {

      d.status = "STOP DULU";

    } else {

      savedSpan = 0;

      savedSign = 0;

      d.savedSpan = 0;

      d.savedSign = 0;

      d.referenced = false;

      d.trackOK = false;

      posPrevOK = false;

      d.status = "SPAN DIHAPUS";
    }

    return;
  }

  // --------------------------------------------------------------------------
  // SERIAL MODE SELECTION
  // --------------------------------------------------------------------------

  if (

      cmd == 'B' ||

      cmd == 'W' ||

      cmd == 'T' ||

      cmd == 'K' ||

      cmd == 'C' ||

      cmd == 'M' ||

      cmd == 'P'

  ) {

    go(cmd, s);
  }

  updateReady(s);

  // --------------------------------------------------------------------------
  // NEXT MENU
  // --------------------------------------------------------------------------

  if (
      cmd == 'N' &&
      d.page == MENU
  ) {

    d.menu =
        (d.menu + 1) % MODE_COUNT;

    d.status = "SELECT MODE";
  }

  // --------------------------------------------------------------------------
  // START BUTTON
  // --------------------------------------------------------------------------

  if (cmd == 'A') {

    switch (d.page) {

      // ----------------------------------------------------------------------
      // SELECT MODE
      // ----------------------------------------------------------------------

      case MENU:

        openMode();

        return;

      // ----------------------------------------------------------------------
      // CALIBRATION
      // ----------------------------------------------------------------------

      case CAL_ANGLE:

        capture(s);

        return;

      // ----------------------------------------------------------------------
      // TRACK MANUAL
      // ----------------------------------------------------------------------

      case TRACKM:

        captureTrackM(s);

        return;

      // ----------------------------------------------------------------------
      // RIGHT END CONFIRMATION
      // ----------------------------------------------------------------------

      case CONFIRM:

        if (

            d.menu == MODE_BAL ||

            d.menu == MODE_SWING

        ) {

          if (!referenceRight(s))
            return;

          startHome(s, true);

        } else {

          if (
              forceTrack ||
              !d.trackOK
          ) {

            startTrack(s);

          } else {

            startHome(s);
          }
        }

        break;

      // ----------------------------------------------------------------------
      // START BALANCE / SWING
      // ----------------------------------------------------------------------

      case LIVE:

        if (
            motorActive(nowMs) ||
            d.motorOn
        ) {

          d.status = "WAIT MOTOR OFF";

          return;
        }

        if (!d.calibrated) {

          d.status = "NEED CAL";

          return;
        }

        if (

            !d.trackOK ||

            !d.referenced

        ) {

          // Jika referensi hilang,
          // kembali ke konfirmasi kanan.

          openMode();

          return;
        }

        if (
            const char *why =
                hardwareReason(s, true)
        ) {

          d.status = why;

          return;
        }

        // Jika cart bergeser jauh
        // dari tengah, homing ulang.

        if (
            fabsf(d.pos) > START_POS_PCT
        ) {

          startHome(s);

          break;
        }

        if (d.menu == MODE_SWING) {

          const char *why =
              startReason(s);

          if (why) {

            d.status = why;

            return;
          }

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
  // STATE EXECUTION
  // --------------------------------------------------------------------------

  if (d.page == TRACK) {

    trackTick(s);

  } else if (
      d.page == HOMING
  ) {

    homeTick(s);

  } else if (
      d.page == SETTLING
  ) {

    settleTick(s);

  } else if (
      d.page == BALANCING
  ) {

    balanceTick(s);

  } else if (
      d.page == SWINGING
  ) {

    swingTick(s);
  }

  if (d.page != LIVE)
    d.ready = false;
}

// ============================================================================
// 42. MOTOR ENABLE STATUS
// ============================================================================

bool Controller::motorActive(
    uint32_t ms
) const {

  if (

      d.page == PID_TUNE ||

      d.page == PID_SAVING

  ) {

    return false;
  }

  return

      motionPage() ||

      (

          brakeUntil != 0 &&

          int32_t(
              brakeUntil - ms
          ) > 0

      );
}
