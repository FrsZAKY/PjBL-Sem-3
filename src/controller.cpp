
#include "controller.h"
#include "calibration.h"
#include "params.h"
#include "utils.h"

#include <math.h>
#include <stdlib.h>

// ============================================================================
// GENERAL CONTROLLER
// ============================================================================

bool Controller::trackMenu() const {
  return d.menu == MODE_TRACK || d.menu == MODE_TRACKM;
}

bool Controller::motionPage() const {
  return d.page == TRACK ||
         d.page == HOMING ||
         d.page == BALANCING ||
         d.page == SWINGING;
}

float Controller::energyOf(float thDeg, float wDps) const {
  float w = wDps * DEG2RAD;

  return cosf(thDeg * DEG2RAD) +
         0.5f * P.swL / GRAVITY * w * w;
}

void Controller::refreshMap() {
  map = buildMap(d.active, d.calibrated);

  d.mapOK = map.ok;
  d.swingMapOK = map.swingOK;
  d.bottomVisible = map.bottomVisible;

  d.edgeLo = map.edgeLo;
  d.edgeHi = map.edgeHi;
  d.mapWhy = map.why;

  est.reset(nowMs);

  trim = trimObs = trimInt = goodObs = goodInt = 0;
}

void Controller::init(const BootInfo &boot) {
  d.page = MENU;
  d.menu = MODE_BAL;
  d.step = 0;

  P = boot.params;

  d.calibrated = boot.calOK;

  if (boot.calOK)
    d.active = boot.cal;

  d.status = boot.calOK ? "CAL LOADED" : "NEED CAL";

  d.reason = "INIT";
  d.trackSign = 1;

  if (boot.span >= MIN_TRACK_COUNTS &&
      (boot.spanSign == 1 || boot.spanSign == -1)) {

    savedSpan = boot.span;
    savedSign = boot.spanSign;
  }

  d.savedSpan = savedSpan;
  d.savedSign = savedSign;

  refreshMap();
}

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
// SENSOR PROCESSING
// ============================================================================

void Controller::updatePosition(const Sample &s) {

  if (d.referenced && s.encOK && d.span > 0) {

    d.pos = float(
        (double(s.count) - centerRaw) *
        d.trackSign * 200.0 / d.span
    );

    if (!posPrevOK || !s.timingOK) {

      d.vel = 0;
      edgeRawVel = 0;

    } else {

      edgeRawVel = (d.pos - prevPos) / s.dt;

      d.vel += lpfA(P.velHz, s.dt) *
               (edgeRawVel - d.vel);
    }

    prevPos = d.pos;
    posPrevOK = true;

    // Proteksi referensi salah atau belt slip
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

void Controller::updateSensors(const Sample &s) {

  d.adc = s.adc;
  d.count = s.count;

  d.encOK = s.encOK;
  d.adcOK = adcValid(s.adc);

  d.dtMs = s.dt * 1000.0f;

  if (!s.encOK) {
    d.referenced = false;
    d.trackOK = false;
  }

  bool wasTracking = est.tracking;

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

  if (wasTracking && !est.tracking)
    blindSince = s.ms;

  if (!est.tracking &&
      !wasTracking &&
      blindSince == 0)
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
// START VALIDATION
// ============================================================================

const char *Controller::startReason(
    const Sample &s
) const {

  if (!d.calibrated)
    return "NEED CAL";

  if (!s.encOK)
    return "ENC ERROR";

  if (!d.trackOK || !d.referenced)
    return "UKUR TRACK DULU";

  if (!s.timingOK)
    return "TIMING";

  if (s.limitL || s.limitR)
    return "LIMIT SWITCH";

  if (d.menu == MODE_SWING) {

    if (!map.swingOK)
      return "SWING MAP BAD";

    return nullptr;
  }

  if (!d.adcOK)
    return "ADC INVALID";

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
      (d.menu != MODE_BAL &&
       d.menu != MODE_SWING) ||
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

  d.ready =
      d.menu == MODE_SWING ||
      uint32_t(s.ms - readySince) >= START_STABLE_MS;

  d.reason = d.ready ? "READY" : "HOLD STILL";
}

// ============================================================================
// CONTROL RESET AND SAFETY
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

void Controller::fail(
    const char *reason,
    bool loseReference
) {

  if (d.page == BALANCING)
    keepGoodTrim();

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

  if (motionPage())
    brake();

  d.page = trackMenu() ? MENU : LIVE;

  d.status = reason;

  d.trackStep = T_IDLE;
  d.swPhase = SW_NONE;

  if (loseReference) {

    d.referenced = false;
    d.trackOK = false;
  }

  resetControl();
}

void Controller::stop() {

  if (d.page == BALANCING)
    keepGoodTrim();

  if (motionPage())
    brake();

  resetControl();

  d.trackStep = T_IDLE;
  d.swPhase = SW_NONE;

  if (d.page == SAVING)
    return;

  if (d.page == CAL_ANGLE) {

    d.step = 0;
    d.page = MENU;

    d.status = "CAL CANCELLED";

  } else if (
      d.page == HOMING ||
      d.page == SETTLING ||
      d.page == BALANCING ||
      d.page == SWINGING
  ) {

    d.page = trackMenu() ? MENU : LIVE;
    d.status = "STOPPED";

  } else if (d.page == TRACK) {

    d.page = MENU;
    d.status = "TRACK CANCELLED";

  } else if (d.page != MENU) {

    d.page = MENU;
    d.status = "SELECT MODE";
  }
}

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
// FRICTION COMPENSATION
// ============================================================================

float Controller::frictionComp(float u, float dt) {

  fricLP += lpfA(P.fricHz, dt) *
            (u - fricLP);

  float comp = P.fricWidth > 0.5f

      ? P.fricPwm *
        tanhf(fricLP / P.fricWidth)

      : (fricLP > 0
          ? P.fricPwm
          : (fricLP < 0
              ? -P.fricPwm
              : 0.0f));

  return u + comp;
}

// ============================================================================
// MOTOR STALL DETECTION
// ============================================================================

bool Controller::stallCheck(
    const Sample &s,
    const char *msg
) {

  if (abs(d.pwm) >= BALANCE_STALL_PWM) {

    if (!stallTracking ||
        abs(s.count - stallCount) >=
        BALANCE_PROGRESS_COUNTS) {

      stallTracking = true;

      stallSince = s.ms;
      stallCount = s.count;

    } else if (
        uint32_t(s.ms - stallSince) >=
        BALANCE_STALL_MS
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
// MENU AND MODE SELECTION
// ============================================================================

void Controller::openMode() {

  d.homeProgress = 0;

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

  if (d.menu == MODE_TRACKM) {

    d.referenced = false;
    d.trackOK = false;

    posPrevOK = false;

    d.step = 1;
    d.page = TRACKM;

    d.status = "GESER KE UJUNG KIRI";

    return;
  }

  // OPTIMIZED:
  // Automatic stall-based track measurement disabled by default

  if (!ALLOW_STALL_TRACK &&
      (d.menu == MODE_TRACK ||
       !d.trackOK ||
       !d.referenced)) {

    d.page = MENU;
    d.menu = MODE_TRACKM;

    d.status = "UKUR TRACK MANUAL";

    return;
  }

  if (d.menu != MODE_TRACK && !d.calibrated) {

    d.page = LIVE;
    d.status = "NEED CAL";

    return;
  }

  forceTrack = d.menu == MODE_TRACK;

  d.page = CONFIRM;

  d.status = (forceTrack || !d.trackOK)

      ? "START: UKUR TRACK"
      : "START: KE TENGAH";
}

// ============================================================================
// ANGLE CALIBRATION
// ============================================================================

void Controller::capture(const Sample &s) {

  if (d.step >= 1 && d.step <= CAL_STEPS) {

    if (const char *why = calStepWhy(
        d.step,
        d.draft.adc,
        s.adc
    )) {

      d.status = why;
      d.calWhy = why;

      ++d.calFailSeq;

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

    saveRequested = true;

    d.page = SAVING;
    d.step = 0;

    d.status = "SAVING CAL";
  }
}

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

    d.status = "SAVE FAILED - OLD KEPT";
  }

  refreshMap();

  if (result.ok && map.ok && map.n < 9)
    d.status = "CAL OK-JAUH DIBUANG";
}

// ============================================================================
// AUTOMATIC TRACK MEASUREMENT
// ============================================================================

void Controller::startTrack(const Sample &s) {

  if (!ALLOW_STALL_TRACK) {

    d.page = MENU;
    d.menu = MODE_TRACKM;

    d.status = "UKUR TRACK MANUAL";

    return;
  }

  if (!s.encOK || !s.timingOK) {

    fail("TRACK NOT READY");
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

  tRates[0] = tRates[1] = tRates[2] = 0;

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

void Controller::trackTick(const Sample &s) {

  if (s.limitL || s.limitR) {

    fail("TRACK LIMIT SWITCH", true);
    return;
  }

  if (!s.encOK) {

    fail("TRACK ENC ERROR", true);
    return;
  }

  if (!s.timingOK) {

    fail("TRACK TIMING", true);
    return;
  }

  if (d.trackStep == T_PAUSE) {

    d.pwm = 0;

    if (uint32_t(s.ms - tStepMs) >=
        TRACK_PAUSE_MS) {

      if (savedSpan > 0) {

        if (abs(tMovedLeft) > 50 &&
            ((tMovedLeft > 0) ==
             (savedSign > 0))) {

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

  if (uint32_t(s.ms - tStepMs) >=
      TRACK_TIMEOUT_MS) {

    trackEnd("TIMEOUT", s);

    fail("TRACK TIMEOUT", true);

    return;
  }

  if (tDir == 0) {

    if (abs(s.count - tStartCount) >= 30) {

      tDir = s.count > tStartCount ? 1 : -1;

      tBest = s.count;
      tBestMs = s.ms;
    }

  } else if (
      (s.count - tBest) * tDir >=
      TRACK_PROGRESS_COUNTS
  ) {

    tBest = s.count;
    tBestMs = s.ms;
  }

  int moved = abs(tBest - tStartCount);

  if (tDir == 0)
    moved = 0;

  // Measure cruise speed every 100 ms
  if (uint32_t(s.ms - tWinMs) >= 100) {

    float rate =
        float(abs(s.count - tWinCount)) *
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

  // Legacy impact detection
  bool impact = false;

  if (uint32_t(s.ms - tFastMs) >= 50) {

    float rate50 =
        float(
            (s.count - tFastCount) *
            (tDir ? tDir : 1)
        ) *
        1000.0f /
        float(s.ms - tFastMs);

    tFastMs = s.ms;
    tFastCount = s.count;

    if (tDir != 0 &&
        moved >= 50 &&
        rate50 > tCruise50) {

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

    tLowWin = armed ? tLowWin + 1 : 0;

    float avg150 =
        (tRates[0] +
         tRates[1] +
         tRates[2]) / 3.0f;

    impact = armed && (
        (tLowWin >= 3 &&
         avg150 < TRACK_IMPACT_FRAC * tCruise50) ||

        rate50 < TRACK_STOP_FRAC * tCruise50
    );
  }

  uint32_t window =
      moved >= MIN_TRACK_COUNTS / 4

      ? TRACK_STALL_MS
      : TRACK_START_MS;

  const char *why = nullptr;

  if (uint32_t(s.ms - tBestMs) >= window) {

    why = "TAK ADA KEMAJUAN";

  } else if (
      tSlowSince &&
      uint32_t(s.ms - tSlowSince) >= 300
  ) {

    why = "LAJU TURUN";

  } else if (
      tDir != 0 &&
      moved >= MIN_TRACK_COUNTS &&
      (tBest - s.count) * tDir >= TRACK_REV_COUNTS
  ) {

    why = "PANTUL";

  } else if (impact) {

    why = "BENTUR";
  }

  bool atEnd = why != nullptr;

  if (atEnd) {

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
// FINISH TRACK MEASUREMENT
// ============================================================================

void Controller::finishTrack(
    const Sample &s,
    int tRight,
    bool manual
) {

  int sp = tRight - tLeft;

  if (abs(sp) < MIN_TRACK_COUNTS) {

    fail("TRACK PENDEK/MOTOR?", true);
    return;
  }

  if (abs(tMovedLeft) > 50 &&
      ((tMovedLeft > 0) == (sp > 0))) {

    fail("ARAH ENC/MOTOR?", true);
    return;
  }

  if (manual) {

    savedSpan = abs(sp);
    savedSign = sp > 0 ? 1 : -1;
  }

  d.spanUsed =
      !manual &&
      d.status &&
      !strcmp(d.status, "PAKAI SPAN TERSIMPAN");

  d.trackLeft = tLeft;
  d.trackRight = tRight;

  d.span = float(abs(sp));

  d.trackSign = sp > 0 ? 1 : -1;

  centerRaw =
      (double(tLeft) + double(tRight)) / 2.0;

  d.referenced = true;
  d.trackOK = true;

  posPrevOK = false;

  d.trackStep = T_IDLE;

  d.status = "TRACK OK";

  updatePosition(s);

  // OPTIMIZED:
  // Jangan langsung gerakkan cart setelah kalibrasi manual

  if (manual) {

    d.page = MENU;
    d.menu = MODE_BAL;

    d.pwm = 0;

    d.status = "TRACK OK - START HOME";

    return;
  }

  startHome(s);
}

// ============================================================================
// MANUAL TRACK MEASUREMENT
// ============================================================================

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

  if (abs(s.count - mLeft) < MIN_TRACK_COUNTS) {

    d.status = "JARAK TERLALU PENDEK";

    return;
  }

  tLeft = mLeft;

  tMovedLeft = 0;

  d.step = 0;

  finishTrack(s, s.count, true);
}

// ============================================================================
// AUTO HOMING
// ============================================================================

void Controller::enterSettle(const Sample &s) {

  brake();

  d.pwm = 0;

  d.page = SETTLING;

  settleSince = s.ms;
  settleQuiet = false;

  d.status = "HOME SETTLING";
}

void Controller::startHome(const Sample &s) {

  if (!d.referenced ||
      !s.encOK ||
      !s.timingOK) {

    fail("HOME NOT READY");
    return;
  }

  if (s.limitL || s.limitR) {

    fail("LIMIT SWITCH");
    return;
  }

  if (!ALLOW_STALL_TRACK &&
      fabsf(d.pos) > 90.0f) {

    fail("GESER CART DARI UJUNG");
    return;
  }

  homeDir = d.pos > 0 ? -1 : 1;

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

  if (!s.encOK ||
      !d.referenced ||
      !s.timingOK) {

    fail("HOME SENSOR/TIME", true);
    return;
  }

  if (s.limitL || s.limitR) {

    fail("HOME LIMIT", true);
    return;
  }

  if (uint32_t(s.ms - homeSince) >=
      HOME_TIMEOUT_MS) {

    fail("HOME TIMEOUT", true);
    return;
  }

  float distance = fabsf(d.pos);

  if ((d.pos - homeStartPos) * homeDir <
      -HOME_WRONG_PCT ||

      distance > bestDistance +
      HOME_WRONG_PCT) {

    fail("HOME WRONG DIR", true);
    return;
  }

  if (distance <= HOME_TOL_PCT ||
      d.pos * homeDir >= 0) {

    enterSettle(s);
    return;
  }

  bestDistance = fminf(
      bestDistance,
      distance
  );

  d.homeProgress = fclamp(

      100.0f *
      (1.0f -
       distance /
       fmaxf(fabsf(homeStartPos), 1.0f)),

      0.0f,
      100.0f
  );

  if (double(s.count - homeProgressCount) *
      d.trackSign *
      homeDir >= HOME_PROGRESS_COUNTS) {

    progressSince = s.ms;

    homeProgressCount = s.count;
  }

  if (uint32_t(s.ms - progressSince) >=
      HOME_STALL_MS) {

    fail("HOME NO MOTION", true);
    return;
  }

  float frac = fclamp(

      (distance - HOME_SLOW_PCT) /
      (100.0f - HOME_SLOW_PCT),

      0.0f,
      1.0f
  );

  d.pwm = homeDir * int(lroundf(

      HOME_PWM_SLOW +
      (HOME_PWM_FAST - HOME_PWM_SLOW) *
      frac
  ));
}

void Controller::settleTick(const Sample &s) {

  if (!d.referenced ||
      !s.encOK ||
      !s.timingOK ||
      s.limitL ||
      s.limitR) {

    fail("HOME SETTLE ERR", true);

    return;
  }

  if (uint32_t(s.ms - settleSince) >=
      HOME_SETTLE_TIMEOUT_MS) {

    fail("HOME NOT SETTLED");

    return;
  }

  if (fabsf(d.vel) <= START_VEL_PCT) {

    if (!settleQuiet) {

      settleQuiet = true;

      settleQuietSince = s.ms;
    }

    if (uint32_t(s.ms - settleQuietSince) >=
        HOME_SETTLE_MS) {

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
// OUTER LOOP - POSITION CONTROL
// ============================================================================

float Controller::positionTilt(
    float dt,
    bool catching
) {

  float maxTilt = catching

      ? fmaxf(P.posMaxTilt, SW_CATCH_TILT)
      : P.posMaxTilt;

  float rate = catching

      ? fmaxf(P.posTiltRate, SW_CATCH_RATE)
      : P.posTiltRate;

  // Additional damping during fast cart movement
  float vx = fabsf(d.vel) > POS_KD_BOOST_DB

      ? (d.vel > 0
          ? d.vel - POS_KD_BOOST_DB
          : d.vel + POS_KD_BOOST_DB)

      : 0.0f;

  float desired = fclamp(

      P.posKp * (0.0f - d.pos) -
      P.posKd * d.vel -
      POS_KD_BOOST * vx,

      -maxTilt,
      maxTilt
  );

  float step = rate * fminf(
      dt,
      SAMPLE_MS * 0.001f
  );

  return tiltState + fclamp(

      desired - tiltState,

      -step,
      step
  );
}

// ============================================================================
// AUTOMATIC TRIM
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

  // Convert normalized cart velocity to m/s
  float v = d.vel * TRACK_MM * 5e-6f;

  float a1 = lpfA(
      TRIM_OBS_LPF_HZ,
      dt
  );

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

  float off = fclamp(

      obsTh -
      atanf(acc / GRAVITY) / DEG2RAD,

      -TRIM_MAX,
      TRIM_MAX
  );

  bool fast =
      uint32_t(nowMs - balStartMs) <
      TRIM_FAST_MS;

  bool quiet =
      fabsf(d.vel) < TRIM_QUIET_VEL &&
      fabsf(est.omega) < TRIM_QUIET_DPS &&
      fabsf(d.pos) < TRIM_QUIET_POS;

  if (!quiet)
    quietOn = false;

  if (!quiet &&
      !(fast &&
        fabsf(est.omega) <
        2.0f * TRIM_QUIET_DPS))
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

  if (fast ||
      (fabsf(d.pos) < TRIM_INT_POS &&
       fabsf(d.vel) < TRIM_INT_VEL)) {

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

  if (quietOn &&
      uint32_t(nowMs - quietSince) >=
      TRIM_GOOD_MS) {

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
// PRBS EXCITATION
// ============================================================================

int Controller::excitation(uint32_t ms) {

  if (P.excPwm < 0.5f) {

    excVal = 0;

    return 0;
  }

  if (int32_t(ms - excNext) >= 0) {

    excNext = ms + EXC_BIT_MS;

    uint16_t bit = (

        (lfsr >> 0) ^
        (lfsr >> 2) ^
        (lfsr >> 3) ^
        (lfsr >> 5)

    ) & 1u;

    lfsr = uint16_t(
        (lfsr >> 1) |
        (bit << 15)
    );

    excVal = (lfsr & 1u)

        ? int(P.excPwm)
        : -int(P.excPwm);
  }

  return excVal;
}

// ============================================================================
// START BALANCE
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
// SWING RECOVERY - OPTIMIZED
// ============================================================================

bool Controller::swingRecover(
    const Sample &s,
    const char *why
) {

  if (d.menu != MODE_SWING)
    return false;

  if (d.page == BALANCING) {

    keepGoodTrim();

    if (!swCatching) {

      swStartMs = s.ms;
      d.swAttempts = 0;
    }
  }

  // Limit recovery attempts
  if (d.swAttempts >= SW_MAX_RETRIES) {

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

  d.page = SWINGING;

  swPhaseMs = s.ms;

  // Cart masih cukup dekat center:
  // langsung kembali ke energy pumping

  if (est.tracking &&
      fabsf(d.pos) <= SW_CAPTURE_POS + 5.0f &&
      fabsf(d.vel) <= 60.0f) {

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

    recBestDistance = fabsf(d.pos);

    d.status = "PULIH: REM";
  }

  return true;
}

void Controller::recoverTick(const Sample &s) {

  // Prevent recovery logic from running in wrong phase
  if (d.page != SWINGING ||
      d.swPhase != SW_REC)
    return;

  if (!s.encOK ||
      !d.referenced ||
      !s.timingOK ||
      s.limitL ||
      s.limitR) {

    fail("REC SENSOR/LIMIT", true);

    return;
  }

  if (fabsf(d.pos) >= EDGE_HARD_PCT ||
      edgeRisk(EDGE_HARD_PCT)) {

    fail("REC EDGE RISK", true);

    return;
  }

  uint32_t el = s.ms - recStartMs;

  if (el >= SW_REC_TIMEOUT_MS) {

    fail("SWING PULIH GAGAL");

    return;
  }

  d.pwm = 0;
  d.rawPWM = 0;

  // Brake before recovery movement
  if (el < SW_REC_BRAKE_MS) {

    d.status = "PULIH: REM";

    return;
  }

  if (!recArrived) {

    if (recDir == 0) {

      recDir = d.pos > 0 ? -1 : 1;

      recBestDistance = fabsf(d.pos);
    }

    // OPTIMIZED - Detect wrong movement direction
    if (fabsf(d.pos) >
        recBestDistance + HOME_WRONG_PCT) {

      fail("REC WRONG DIR", true);

      return;
    }

    recBestDistance = fminf(

        recBestDistance,

        fabsf(d.pos)
    );

    if (fabsf(d.pos) <= SW_REC_TOL_PCT ||
        d.pos * recDir >= 0) {

      recArrived = true;

      recArriveMs = s.ms;

    } else {

      float frac = fclamp(

          (fabsf(d.pos) - HOME_SLOW_PCT) /
          (100.0f - HOME_SLOW_PCT),

          0.0f,
          1.0f
      );

      d.pwm = recDir * int(lroundf(

          HOME_PWM_SLOW +
          (HOME_PWM_FAST - HOME_PWM_SLOW) *
          frac
      ));

      d.status = "PULIH: KE TENGAH";

      stallCheck(s, "SWING MOTOR STALL");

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
      uint32_t(s.ms - recQuietSince) >=
      SW_REC_QUIET_MS;

  if (!settled &&
      uint32_t(s.ms - recArriveMs) >=
      SW_REC_SETTLE_MAX_MS) {

    fail("REC NOT SETTLED");

    return;
  }

  if (settled) {

    bool swingingNow =
        est.tracking &&
        energyOf(est.theta, est.omega) >
        -1.0f + SW_KICK_EXIT_E;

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
// INNER LOOP - CASCADE PID BALANCE
// OPTIMIZED FLOAT OUTPUT
// ============================================================================

void Controller::balanceTick(const Sample &s) {

  // Encoder safety
  if (!s.encOK || !d.referenced) {

    fail("ENC/REF FAULT", true);

    return;
  }

  // Control timing safety
  if (!s.timingOK) {

    fail("TIMING FAULT");

    return;
  }

  if (s.limitL || s.limitR) {

    fail("LIMIT SWITCH", true);

    return;
  }

  // Angle sensor loss
  if (!est.tracking) {

    if (!swingRecover(s, "ANGLE LOST"))
      fail("ANGLE LOST");

    return;
  }

  // Angle protection
  if ((est.rawOK &&
       fabsf(est.raw) >= ANGLE_LIMIT) ||

      fabsf(est.theta) >= ANGLE_LIMIT) {

    if (!swingRecover(s, "ANGLE LIMIT"))
      fail("ANGLE LIMIT");

    return;
  }

  if (swCatching &&
      uint32_t(s.ms - capturedMs) >
      SW_RETRY_WINDOW_MS) {

    swCatching = false;

    d.status = "SWING UP OK";
  }

  // Cart position safety
  if (d.pos <= -BALANCE_LIMIT_PCT) {

    if (!swingRecover(s, "LEFT LIMIT"))
      fail("LEFT LIMIT");

    return;
  }

  if (d.pos >= BALANCE_LIMIT_PCT) {

    if (!swingRecover(s, "RIGHT LIMIT"))
      fail("RIGHT LIMIT");

    return;
  }

  // Predictive edge protection
  if (const char *risk =
      edgeRisk(BALANCE_LIMIT_PCT)) {

    if (!swingRecover(s, risk))
      fail(risk);

    return;
  }

  // Swing capture stabilization
  bool catching =
      d.menu == MODE_SWING &&
      capturedMs != 0 &&
      uint32_t(s.ms - capturedMs) <
      SW_CATCH_MS;

  // ==========================================================
  // OUTER POSITION LOOP
  // ==========================================================

  tiltState = positionTilt(
      s.dt,
      catching
  );

  updateTrim(
      s.dt,
      catching
  );

  d.angleTarget = tiltState + trim;

  d.trim = trim;

  // ==========================================================
  // INNER ANGLE PID
  // ==========================================================

  float error = est.theta - d.angleTarget;

  float kd = P.kd;

  // Temporary derivative boost after swing capture
  int32_t capLeft =
      int32_t(capUntil - s.ms);

  if (capLeft > 0 &&
      P.swCapKd > P.kd) {

    kd +=
        (P.swCapKd - P.kd) *
        float(capLeft) /
        float(SW_CAP_BLEND_MS);
  }

  // Proportional
  float p = P.kp * error;

  // Derivative
  float deriv = kd * est.omega;

  // Integral candidate
  float cand = fclamp(

      integral + error * s.dt,

      -INTEGRAL_LIMIT,
      INTEGRAL_LIMIT
  );

  float prop = p + P.ki * cand + deriv;

  // Anti-windup
  if (P.ki > 0 && (

      fabsf(prop) <= PWM_LIMIT ||

      (prop > PWM_LIMIT && error < 0) ||

      (prop < -PWM_LIMIT && error > 0)

  )) {

    integral = cand;
  }

  // Optional system identification excitation
  d.exc = excitation(s.ms);

  float u =
      p +
      P.ki * integral +
      deriv +
      d.exc;

  d.rawPWM = u;

  // ==========================================================
  // FRICTION COMPENSATION
  // ==========================================================

  float out = fclamp(

      frictionComp(u, s.dt),

      -float(PWM_LIMIT),
      float(PWM_LIMIT)
  );

  // Validate output
  if (!isfinite(out)) {

    fail("PID NONFINITE");

    return;
  }

  // ==========================================================
  // OPTIMIZED - FULL FLOAT PRECISION
  // ==========================================================

  precisePwm = out;

  preciseValid = true;

  // Integer PWM retained for legacy telemetry and diagnostics
  d.pwm = int(lroundf(out));

  stallCheck(s, "MOTOR/ENC STALL");
}

// ============================================================================
// START SWING
// ============================================================================

void Controller::startSwing(const Sample &s) {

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
// ENERGY-BASED SWING UP - OPTIMIZED
// ============================================================================

void Controller::swingTick(const Sample &s) {

  // ==========================================================
  // GENERAL SWING SAFETY
  // ==========================================================

  if (uint32_t(s.ms - swStartMs) >=
      SW_TOTAL_TIMEOUT_MS) {

    fail("SWING TIMEOUT");

    return;
  }

  if (fabsf(d.pos) >= EDGE_HARD_PCT) {

    fail("SWING HARD EDGE", true);

    return;
  }

  if (!map.swingOK) {

    fail("SWING MAP BAD");

    return;
  }

  if (!s.encOK || !d.referenced) {

    fail("ENC/REF FAULT", true);

    return;
  }

  if (!s.timingOK) {

    fail("TIMING FAULT");

    return;
  }

  if (s.limitL || s.limitR) {

    fail("LIMIT SWITCH", true);

    return;
  }

  // ==========================================================
  // ANGLE SENSOR LOSS TIMEOUT
  // ==========================================================

  if (!est.tracking) {

    uint32_t since =
        int32_t(blindSince - swStartMs) > 0

        ? blindSince
        : swStartMs;

    if (uint32_t(s.ms - since) >=
        SW_NOANGLE_MS) {

      fail("SUDUT TAK TERBACA");

      return;
    }
  }

  // ==========================================================
  // RECOVERY PHASE
  // ==========================================================

  if (d.swPhase == SW_REC) {

    recoverTick(s);

    return;
  }

  // ==========================================================
  // CART LIMIT PROTECTION
  // ==========================================================

  if (fabsf(d.pos) >= P.swLimitPct) {

    swingRecover(

        s,

        d.pos < 0

            ? "SWING LEFT LIMIT"
            : "SWING RIGHT LIMIT"
    );

    return;
  }

  if (const char *risk =
      edgeRisk(P.swLimitPct)) {

    swingRecover(s, risk);

    return;
  }

  // Pendulum overspeed protection
  if (est.tracking &&
      fabsf(est.omega) > SW_MAX_DPS) {

    fail("SWING OVERSPEED");

    return;
  }

  // ==========================================================
  // SWING CAPTURE
  // ==========================================================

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

  // Natural angular frequency
  float w0 = sqrtf(GRAVITY / P.swL);

  float u = 0;

  // ==========================================================
  // SWING KICK
  // ==========================================================

  if (d.swPhase == SW_KICK) {

    float T0 = 6.2831853f / w0 * 1000.0f;

    float el = float(s.ms - swPhaseMs);

    int k = el < 0.25f * T0

        ? 0

        : 1 + int(

            (el - 0.25f * T0) /
            (0.5f * T0)
        );

    u = ((k & 1)

        ? -1.0f
        : 1.0f

    ) * P.swKickPwm;

    d.status = "SWING KICK";

    bool big =
        est.tracking &&

        energyOf(est.theta, est.omega) >
        -1.0f + SW_KICK_EXIT_E;

    if (big ||
        (k >= SW_KICK_HALVES &&
         est.tracking)) {

      d.swPhase = SW_PUMP;

      swPhaseMs = s.ms;

    } else if (k >= SW_KICK_HALVES) {

      d.status = "SWING KICK (SUDUT?)";
    }

  } else {

    // ========================================================
    // ENERGY PUMPING
    // ========================================================

    if (est.tracking) {

      float Elive =
          energyOf(est.theta, est.omega);

      if (fabsf(est.theta) < SW_EHOLD_DEG) {

        eHold = Elive;

        swReachedTop = true;

      } else if (!swReachedTop) {

        eHold = Elive;
      }

      float E = eHold;

      float dE = E - P.swEref;

      float sn = sinf(
          est.theta * DEG2RAD
      );

      if (E > d.swMaxE)
        d.swMaxE = E;

      // Original energy-based swing law
      u = P.swKe * dE * sn;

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

      // Blind sector:
      // Pendulum energy unavailable, pull cart toward center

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

  // ==========================================================
  // CART CENTERING CONTROL
  // ==========================================================

  u +=

      -P.swKx * d.pos

      -P.swKv * d.vel;

  // Predict cart position 150 ms ahead
  float pPred = d.pos + d.vel * 0.15f;

  float hardSoft = P.swLimitPct - 5.0f;

  // Gradually reduce outward motor command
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

  // ==========================================================
  // SWING MOTOR OUTPUT
  // ==========================================================

  float out = fclamp(

      frictionComp(u, s.dt),

      -P.swPwmMax,
      P.swPwmMax
  );

  if (!isfinite(out)) {

    fail("SWING NONFINITE");

    return;
  }

  // OPTIMIZED:
  // Friction compensation must obey soft edge protection

  if (out * pPred > 0 &&
      fabsf(pPred) >= hardSoft) {

    out = 0;
  }

  // Preserve float precision
  precisePwm = out;

  preciseValid = true;

  d.pwm = int(lroundf(out));

  stallCheck(s, "SWING MOTOR STALL");
}

// ============================================================================
// SERIAL COMMAND MODE SELECTION
// ============================================================================

void Controller::go(
    char cmd,
    const Sample &s
) {

  if (motionPage() ||
      d.page == SETTLING ||
      d.page == SAVING) {

    d.status = "STOP DULU";

    return;
  }

  (void)s;

  if (cmd == 'M') {

    d.page = MENU;

    d.status = "SELECT MODE";

    return;
  }

  d.menu = cmd == 'C'

      ? MODE_CAL

      : cmd == 'W'

          ? MODE_SWING

          : cmd == 'T'

              ? MODE_TRACK

              : cmd == 'K'

                  ? MODE_TRACKM

                  : MODE_BAL;

  d.page = MENU;

  openMode();
}

// ============================================================================
// MAIN CONTROL STATE MACHINE
// ============================================================================

void Controller::tick(
    const Sample &s,
    char cmd
) {

  nowMs = s.ms;

  lastPwm = d.pwm;

  // Reset precision output every control cycle
  preciseValid = false;
  precisePwm = 0;

  d.pwm = 0;
  d.rawPWM = 0;
  d.exc = 0;

  if (d.page != BALANCING)
    d.angleTarget = 0;

  updateSensors(s);

  // STOP receives priority
  if (cmd == 'S') {

    stop();

    return;
  }

  // Real-time timing fault protection
  if (motionPage() && !s.timingOK) {

    fail("TIMING FAULT");

    return;
  }

  // Global hard edge protection
  if ((d.page == BALANCING ||
       d.page == SWINGING) &&

      d.referenced &&

      fabsf(d.pos) >= EDGE_HARD_PCT) {

    fail("HARD EDGE", true);

    return;
  }

  // Clear stored track span
  if (cmd == 'X') {

    if (motionPage() ||
        d.page == SETTLING) {

      d.status = "STOP DULU";

    } else {

      savedSpan = 0;
      savedSign = 0;

      d.savedSpan = 0;
      d.savedSign = 0;

      d.status = "SPAN DIHAPUS";
    }

    return;
  }

  // Serial mode commands
  if (cmd == 'B' ||
      cmd == 'W' ||
      cmd == 'T' ||
      cmd == 'K' ||
      cmd == 'C' ||
      cmd == 'M') {

    go(cmd, s);
  }

  updateReady(s);

  // Menu navigation
  if (cmd == 'N' && d.page == MENU) {

    d.menu = (d.menu + 1) % MODE_COUNT;

    d.status = "SELECT MODE";
  }

  // START button / command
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

        if (forceTrack || !d.trackOK)
          startTrack(s);

        else
          startHome(s);

        break;

      case LIVE:

        if (!d.calibrated) {

          d.status = "NEED CAL";

          return;
        }

        if (!d.trackOK ||
            !d.referenced) {

          forceTrack = false;

          if (!ALLOW_STALL_TRACK) {

            d.page = MENU;

            d.menu = MODE_TRACKM;

            d.status = "UKUR TRACK MANUAL";

          } else {

            d.page = CONFIRM;

            d.status = "START: UKUR TRACK";
          }

          return;
        }

        // Bring cart to center if necessary
        if (fabsf(d.pos) > START_POS_PCT) {

          startHome(s);

          break;
        }

        // Start swing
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

        // Start balance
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

  // ==========================================================
  // EXECUTE ACTIVE STATE
  // ==========================================================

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
// MOTOR ACTIVE STATUS
// ============================================================================

bool Controller::motorActive(uint32_t ms) const {

  return motionPage() ||

         int32_t(brakeUntil - ms) > 0;
}
