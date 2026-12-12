
#include "controller.h"
#include "calibration.h"
#include "params.h"
#include "utils.h"

#include <math.h>
#include <string.h>
#include <stdlib.h>

// ============================================================================
// GENERAL CONTROLLER FUNCTIONS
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

  // Peta sudut baru: koreksi lama tidak berlaku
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

  // Jika nol sudut bergeser, estimator mengambil ulang data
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

    // Belt slip atau referensi salah
    if (fabsf(d.pos) > 100.0f + MAX_POS_OVERRUN_PCT) {

      d.referenced = d.trackOK = false;

      posPrevOK = false;

      d.vel = 0;
      edgeRawVel = 0;

      d.status = "POS OVERRUN - UKUR ULANG";
    }

  } else {

    d.pos = d.vel = 0;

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

  if (!s.encOK)
    d.referenced = d.trackOK = false;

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

  if (!est.tracking && !wasTracking && blindSince == 0)
    blindSince = s.ms;

  d.thetaOK = est.tracking;
  d.rawOK = est.rawOK;
  d.rawTheta = est.raw;

  d.theta = est.theta;
  d.omega = est.tracking ? est.omega : 0.0f;

  d.energy = est.tracking ?
             energyOf(est.theta, est.omega) : -9.0f;

  d.trim = trim;

  d.savedSpan = savedSpan;
  d.savedSign = savedSign;

  updatePosition(s);
}

const char *Controller::startReason(const Sample &s) const {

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

  // Swing dapat dimulai dari kondisi sudut apa pun
  if (d.menu == MODE_SWING) {

    if (!map.ok)
      return "ANGLE MAP BAD";

    return nullptr;
  }

  if (!d.adcOK)
    return "ADC INVALID";

  // Sudut dibandingkan dengan hasil automatic trim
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

  d.ready =
      d.menu == MODE_SWING ||
      uint32_t(s.ms - readySince) >= START_STABLE_MS;

  d.reason = d.ready ? "READY" : "HOLD STILL";
}

// ============================================================================
// GENERAL CONTROL AND SAFETY
// ============================================================================

void Controller::resetControl() {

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

  if (loseReference)
    d.referenced = d.trackOK = false;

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

// Proteksi ujung berdasarkan prediksi jarak pengereman
const char *Controller::edgeRisk(float limit) const {

  float v =
      fabsf(edgeRawVel) > fabsf(d.vel) ?
      edgeRawVel : d.vel;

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

// Kompensasi gesekan kontinu menggunakan tanh
float Controller::frictionComp(float u, float dt) {

  fricLP += lpfA(P.fricHz, dt) * (u - fricLP);

  float comp =
      P.fricWidth > 0.5f ?
      P.fricPwm * tanhf(fricLP / P.fricWidth) :
      (fricLP > 0 ?
       P.fricPwm :
       (fricLP < 0 ? -P.fricPwm : 0.0f));

  return u + comp;
}

// Proteksi motor atau encoder macet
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
// MODE SELECTION AND CALIBRATION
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

  // Pengukuran track manual
  if (d.menu == MODE_TRACKM) {

    d.referenced = d.trackOK = false;
    posPrevOK = false;

    d.step = 1;
    d.page = TRACKM;
    d.status = "GESER KE UJUNG KIRI";

    return;
  }

  if (d.menu != MODE_TRACK && !d.calibrated) {

    d.page = LIVE;
    d.status = "NEED CAL";

    return;
  }

  forceTrack = d.menu == MODE_TRACK;

  d.page = CONFIRM;

  d.status =
      (forceTrack || !d.trackOK) ?
      "START: UKUR TRACK" :
      "START: KE TENGAH";
}

void Controller::capture(const Sample &s) {

  if (d.step >= 1 && d.step <= CAL_STEPS) {

    if (const char *why =
        calStepWhy(d.step, d.draft.adc, s.adc)) {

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

    // Penyimpanan NVS dilakukan oleh Core 0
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

  if (!s.encOK || !s.timingOK) {

    fail("TRACK NOT READY");
    return;
  }

  d.referenced = d.trackOK = false;
  posPrevOK = false;

  d.trackStep = T_LEFT;

  beginSeek(s);

  d.page = TRACK;
  d.status = "CARI UJUNG KIRI";
}

void Controller::beginSeek(const Sample &s) {

  tStepMs = tBestMs = tWinMs = tFastMs = s.ms;

  tStartCount = tBest = tWinCount = tFastCount = s.count;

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

  if (!s.encOK) {

    fail("TRACK ENC ERROR", true);
    return;
  }

  if (!s.timingOK) {

    fail("TRACK TIMING", true);
    return;
  }

  // Berhenti sementara setelah mencapai ujung kiri
  if (d.trackStep == T_PAUSE) {

    d.pwm = 0;

    if (uint32_t(s.ms - tStepMs) >= TRACK_PAUSE_MS) {

      // Gunakan panjang lintasan yang tersimpan dalam NVS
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

  // Deteksi arah encoder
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

  // Pengukuran laju setiap 100 ms
  if (uint32_t(s.ms - tWinMs) >= 100) {

    float rate =
        float(abs(s.count - tWinCount)) *
        1000.0f / float(s.ms - tWinMs);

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

  // Deteksi benturan berdasarkan laju setiap 50 ms
  bool impact = false;

  if (uint32_t(s.ms - tFastMs) >= 50) {

    float rate50 =
        float((s.count - tFastCount) *
              (tDir ? tDir : 1)) *
        1000.0f / float(s.ms - tFastMs);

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
        ((tLowWin >= 3 &&
          avg150 < TRACK_IMPACT_FRAC * tCruise50) ||
         rate50 < TRACK_STOP_FRAC * tCruise50);
  }

  uint32_t window =
      moved >= MIN_TRACK_COUNTS / 4 ?
      TRACK_STALL_MS :
      TRACK_START_MS;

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

  // Pastikan arah kiri dan kanan berlawanan
  if (abs(tMovedLeft) > 50 &&
      ((tMovedLeft > 0) == (sp > 0))) {

    fail("ARAH ENC/MOTOR?", true);
    return;
  }

  // Simpan panjang track hasil kalibrasi manual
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

  d.referenced = d.trackOK = true;

  posPrevOK = false;

  d.trackStep = T_IDLE;
  d.status = "TRACK OK";

  updatePosition(s);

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

  // Simpan panjang lintasan, kemudian homing ke tengah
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

  if (!d.referenced || !s.encOK || !s.timingOK) {

    fail("HOME NOT READY");
    return;
  }

  if (s.limitL || s.limitR) {

    fail("LIMIT SWITCH");
    return;
  }

  homeDir = d.pos > 0 ? -1 : 1;

  homeSince = progressSince = s.ms;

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

  if (!s.encOK || !d.referenced || !s.timingOK) {

    fail("HOME SENSOR/TIME", true);
    return;
  }

  if (s.limitL || s.limitR) {

    fail("HOME LIMIT", true);
    return;
  }

  if (uint32_t(s.ms - homeSince) >= HOME_TIMEOUT_MS) {

    fail("HOME TIMEOUT", true);
    return;
  }

  float distance = fabsf(d.pos);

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

  if (double(s.count - homeProgressCount) *
      d.trackSign * homeDir >= HOME_PROGRESS_COUNTS) {

    progressSince = s.ms;
    homeProgressCount = s.count;
  }

  if (uint32_t(s.ms - progressSince) >= HOME_STALL_MS) {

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
      (HOME_PWM_FAST - HOME_PWM_SLOW) * frac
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

        d.status =
            d.spanUsed ?
            "TRACK OK (SPAN)" :
            "TRACK OK";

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
// CASCADE PID - OUTER POSITION CONTROL
// ============================================================================

float Controller::positionTilt(
    float dt,
    bool catching
) {

  float maxTilt =
      catching ?
      fmaxf(P.posMaxTilt, SW_CATCH_TILT) :
      P.posMaxTilt;

  float rate =
      catching ?
      fmaxf(P.posTiltRate, SW_CATCH_RATE) :
      P.posTiltRate;

  // Redaman tambahan ketika kecepatan cart tinggi
  float vx =
      fabsf(d.vel) > POS_KD_BOOST_DB ?
      (d.vel > 0 ?
       d.vel - POS_KD_BOOST_DB :
       d.vel + POS_KD_BOOST_DB) :
      0.0f;

  float desired = fclamp(
      P.posKp * (0.0f - d.pos) -
      P.posKd * d.vel -
      POS_KD_BOOST * vx,
      -maxTilt,
      maxTilt
  );

  float step =
      rate * fminf(dt, SAMPLE_MS * 0.001f);

  return tiltState +
         fclamp(desired - tiltState, -step, step);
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

  // Jangan belajar ketika baru menangkap Swing
  if (catching) {

    obsInit = false;
    return;
  }

  // Konversi kecepatan %/s menjadi m/s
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

  // Estimasi kesalahan nol sudut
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
      !(fast &&
        fabsf(est.omega) < 2.0f * TRIM_QUIET_DPS))

    return;

  if (quiet && !quietOn) {

    quietOn = true;
    quietSince = nowMs;
  }

  // Adaptasi offset sudut
  trimObs += lpfA(
      fast ? TRIM_OBS_ADAPT_HZ : TRIM_OBS_SLOW_HZ,
      dt
  ) * (off - trimObs);

  // Integral posisi
  if (fast ||
      (fabsf(d.pos) < TRIM_INT_POS &&
       fabsf(d.vel) < TRIM_INT_VEL)) {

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

  // Simpan hasil trim terakhir ketika kondisi tenang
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
// PRBS - SYSTEM IDENTIFICATION
// ============================================================================

int Controller::excitation(uint32_t ms) {

  if (P.excPwm < 0.5f) {

    excVal = 0;
    return 0;
  }

  if (int32_t(ms - excNext) >= 0) {

    excNext = ms + EXC_BIT_MS;

    uint16_t bit =
        ((lfsr >> 0) ^
         (lfsr >> 2) ^
         (lfsr >> 3) ^
         (lfsr >> 5)) & 1u;

    lfsr = uint16_t(
        (lfsr >> 1) | (bit << 15)
    );

    excVal =
        (lfsr & 1u) ?
        int(P.excPwm) :
        -int(P.excPwm);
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
// SWING RECOVERY
// ============================================================================

bool Controller::swingRecover(
    const Sample &s,
    const char *why
) {

  if (d.menu != MODE_SWING)
    return false;

  if (d.page == BALANCING)
    keepGoodTrim();

  ++d.swAttempts;

  d.swRetryWhy = why;

  d.rPos = d.pos;

  d.rTheta =
      est.tracking ? est.theta : NAN;

  swCatching = false;
  capturedMs = 0;

  stallTracking = false;

  integral = 0;
  tiltState = 0;
  d.angleTarget = 0;
  fricLP = 0;

  d.page = SWINGING;
  swPhaseMs = s.ms;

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

    recArrived = recQuiet = false;

    recDir = 0;

    d.status = "PULIH: REM";
  }

  return true;
}

void Controller::recoverTick(const Sample &s) {

  uint32_t el = s.ms - recStartMs;

  if (el >= SW_REC_TIMEOUT_MS) {

    fail("SWING PULIH GAGAL");
    return;
  }

  d.pwm = 0;
  d.rawPWM = 0;

  // Rem terlebih dahulu
  if (el < SW_REC_BRAKE_MS) {

    d.status = "PULIH: REM";
    return;
  }

  // Bawa cart menuju tengah
  if (!recArrived) {

    if (recDir == 0)
      recDir = d.pos > 0 ? -1 : 1;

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
          (HOME_PWM_FAST - HOME_PWM_SLOW) * frac
      ));

      d.status = "PULIH: KE TENGAH";

      stallCheck(s, "SWING MOTOR STALL");

      return;
    }
  }

  // Tunggu hingga cart cukup tenang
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
      uint32_t(s.ms - recQuietSince) >= SW_REC_QUIET_MS;

  if (settled ||
      uint32_t(s.ms - recArriveMs) >=
      SW_REC_SETTLE_MAX_MS) {

    bool swingingNow =
        est.tracking &&
        energyOf(est.theta, est.omega) >
        -1.0f + SW_KICK_EXIT_E;

    d.swPhase =
        swingingNow ? SW_PUMP : SW_KICK;

    swPhaseMs = s.ms;

    swReachedTop = false;

    eHold = -1.0f;
    fricLP = 0;

    stallTracking = false;

    d.status =
        swingingNow ?
        "SWING ULANG" :
        "SWING KICK";
  }
}

// ============================================================================
// BALANCE - INNER ANGLE PID
// ============================================================================

void Controller::balanceTick(const Sample &s) {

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

  if (!est.tracking) {

    if (!swingRecover(s, "ANGLE LOST"))
      fail("ANGLE LOST");

    return;
  }

  // Proteksi sudut pendulum
  if ((est.rawOK &&
       fabsf(est.raw) >= ANGLE_LIMIT) ||
      fabsf(est.theta) >= ANGLE_LIMIT) {

    if (!swingRecover(s, "ANGLE LIMIT"))
      fail("ANGLE LIMIT");

    return;
  }

  if (swCatching &&
      uint32_t(s.ms - capturedMs) > SW_RETRY_WINDOW_MS) {

    swCatching = false;

    d.status = "SWING UP OK";
  }

  // Proteksi posisi cart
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

  if (const char *risk = edgeRisk(BALANCE_LIMIT_PCT)) {

    if (!swingRecover(s, risk))
      fail(risk);

    return;
  }

  bool catching =
      d.menu == MODE_SWING &&
      capturedMs != 0 &&
      uint32_t(s.ms - capturedMs) < SW_CATCH_MS;

  // Outer loop posisi
  tiltState = positionTilt(s.dt, catching);

  // Automatic trim
  updateTrim(s.dt, catching);

  d.angleTarget = tiltState + trim;
  d.trim = trim;

  float error = est.theta - d.angleTarget;

  // KD sementara setelah Swing Capture
  float kd = P.kd;

  int32_t capLeft = int32_t(capUntil - s.ms);

  if (capLeft > 0 && P.swCapKd > P.kd) {

    kd += (P.swCapKd - P.kd) *
          float(capLeft) / float(SW_CAP_BLEND_MS);
  }

  // Proportional dan Derivative
  float p = P.kp * error;
  float deriv = kd * est.omega;

  // Integral dengan anti-windup
  float cand = fclamp(
      integral + error * s.dt,
      -INTEGRAL_LIMIT,
      INTEGRAL_LIMIT
  );

  float prop = p + P.ki * cand + deriv;

  if (P.ki > 0 &&
      (fabsf(prop) <= PWM_LIMIT ||
       (prop > PWM_LIMIT && error < 0) ||
       (prop < -PWM_LIMIT && error > 0))) {

    integral = cand;
  }

  // PRBS excitation
  d.exc = excitation(s.ms);

  // Total output PID
  float u =
      p +
      P.ki * integral +
      deriv +
      d.exc;

  d.rawPWM = u;

  // Kompensasi gesekan dan pembatasan PWM
  float out = fclamp(
      frictionComp(u, s.dt),
      -float(PWM_LIMIT),
      float(PWM_LIMIT)
  );

  d.pwm = int(lroundf(out));

  stallCheck(s, "MOTOR/ENC STALL");
}

// ============================================================================
// START SWING UP
// ============================================================================

void Controller::startSwing(const Sample &s) {

  resetControl();

  swStartMs = swPhaseMs = s.ms;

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
// ENERGY-BASED SWING UP
// ============================================================================

void Controller::swingTick(const Sample &s) {

  if (!map.ok) {

    fail("ANGLE MAP BAD");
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

  // Proteksi kehilangan pembacaan sudut
  if (!est.tracking) {

    uint32_t since =
        int32_t(blindSince - swStartMs) > 0 ?
        blindSince :
        swStartMs;

    if (uint32_t(s.ms - since) >= SW_NOANGLE_MS) {

      fail("SUDUT TAK TERBACA");
      return;
    }
  }

  // Jalankan fase recovery
  if (d.swPhase == SW_REC) {

    recoverTick(s);
    return;
  }

  // Proteksi posisi Swing
  if (fabsf(d.pos) >= P.swLimitPct) {

    swingRecover(
        s,
        d.pos < 0 ?
        "SWING LEFT LIMIT" :
        "SWING RIGHT LIMIT"
    );

    recoverTick(s);

    return;
  }

  if (const char *risk = edgeRisk(P.swLimitPct)) {

    swingRecover(s, risk);

    recoverTick(s);

    return;
  }

  // Proteksi kecepatan sudut
  if (est.tracking &&
      fabsf(est.omega) > SW_MAX_DPS) {

    swingRecover(s, "SWING OVERSPEED");

    recoverTick(s);

    return;
  }

  // ==========================================================================
  // SWING CAPTURE
  // ==========================================================================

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

  float w0 = sqrtf(GRAVITY / P.swL);

  float u = 0;

  // ==========================================================================
  // SWING KICK - NATURAL FREQUENCY
  // ==========================================================================

  if (d.swPhase == SW_KICK) {

    // Periode alami pendulum dalam milidetik
    float T0 = 6.2831853f / w0 * 1000.0f;

    float el = float(s.ms - swPhaseMs);

    int k =
        el < 0.25f * T0 ?
        0 :
        1 + int(
            (el - 0.25f * T0) /
            (0.5f * T0)
        );

    u = ((k & 1) ? -1.0f : 1.0f) *
        P.swKickPwm;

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

      d.status = "SWING KICK (SUDUT?)";
    }

  } else {

    // ========================================================================
    // ENERGY PUMP
    // ========================================================================

    if (est.tracking) {

      float Elive =
          energyOf(est.theta, est.omega);

      // Gunakan energi terakhir dari bagian atas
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

      // Energy-based velocity control
      u = P.swKe * dE * sn;

      if (fabsf(dE) > 0.01f &&
          fabsf(sn) > 0.15f &&
          fabsf(u) < P.swPumpMin) {

        u = u < 0 ?
            -P.swPumpMin :
            P.swPumpMin;
      }

      d.status =
          dE < 0 ?
          "SWING PUMP" :
          "SWING NEAR TOP";

    } else {

      // Sektor buta potensiometer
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

  // Tarik cart menuju tengah
  u += -P.swKx * d.pos -
       P.swKv * d.vel;

  // ==========================================================================
  // SWING SOFT LIMIT
  // ==========================================================================

  float pPred = d.pos + d.vel * 0.15f;

  float hardSoft = P.swLimitPct - 5.0f;

  if (u * pPred > 0 &&
      fabsf(pPred) > P.swSoftPct) {

    u *= fclamp(
        (hardSoft - fabsf(pPred)) /
        fmaxf(hardSoft - P.swSoftPct, 1.0f),
        0.0f,
        1.0f
    );
  }

  d.rawPWM = u;

  float out = fclamp(
      frictionComp(u, s.dt),
      -P.swPwmMax,
      P.swPwmMax
  );

  d.pwm = int(lroundf(out));

  stallCheck(s, "SWING MOTOR STALL");
}

// ============================================================================
// COMMAND HANDLER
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

  d.menu =
      cmd == 'C' ? MODE_CAL :
      cmd == 'W' ? MODE_SWING :
      cmd == 'T' ? MODE_TRACK :
      cmd == 'K' ? MODE_TRACKM :
                   MODE_BAL;

  d.page = MENU;

  openMode();
}

// ============================================================================
// MAIN CONTROLLER STATE MACHINE
// ============================================================================

void Controller::tick(
    const Sample &s,
    char cmd
) {

  nowMs = s.ms;

  lastPwm = d.pwm;

  d.pwm = 0;
  d.rawPWM = 0;
  d.exc = 0;

  if (d.page != BALANCING)
    d.angleTarget = 0;

  updateSensors(s);

  // STOP
  if (cmd == 'S') {

    stop();
    return;
  }

  // Hapus panjang lintasan yang tersimpan
  if (cmd == 'X') {

    if (motionPage() || d.page == SETTLING) {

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

  // Perintah pemilihan mode
  if (cmd == 'B' ||
      cmd == 'W' ||
      cmd == 'T' ||
      cmd == 'K' ||
      cmd == 'C' ||
      cmd == 'M') {

    go(cmd, s);
  }

  updateReady(s);

  // Navigasi menu
  if (cmd == 'N' && d.page == MENU) {

    d.menu = (d.menu + 1) % MODE_COUNT;

    d.status = "SELECT MODE";
  }

  // START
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

        if (!d.trackOK || !d.referenced) {

          forceTrack = false;

          d.page = CONFIRM;

          d.status = "START: UKUR TRACK";

          return;
        }

        // Jika cart jauh dari tengah, homing dahulu
        if (fabsf(d.pos) > START_POS_PCT) {

          startHome(s);

          break;
        }

        // START mode Swing
        if (d.menu == MODE_SWING) {

          if (!map.ok) {

            d.status = "ANGLE MAP BAD";

            return;
          }

          startSwing(s);

          break;
        }

        // START mode Balance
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

  // Jalankan state machine
  if (d.page == TRACK)

    trackTick(s);

  else if (d.page == HOMING)

    homeTick(s);

  else if (d.page == SETTLING)

    settleTick(s);

  else if (d.page == BALANCING)

    balanceTick(s);

  else if (d.page == SWINGING)

    swingTick(s);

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
