
#include "params.h"
#include <math.h>
#include <strings.h>

// ============================================================================
// LIVE TUNING PARAMETER TABLE
// ============================================================================

// Format:
// {"Nama parameter", alamat parameter, nilai minimum, nilai maksimum}

const ParamInfo PTAB[30] = {

  // Inner PID - Angle Control
  {"KP", &Params::kp, 0, 3000},
  {"KI", &Params::ki, 0, 500},
  {"KD", &Params::kd, 0, 100},

  // Outer PID - Position Control
  {"PKP", &Params::posKp, 0, 1},
  {"PKD", &Params::posKd, 0, 1},
  {"PTILT", &Params::posMaxTilt, 0, 12},
  {"PRATE", &Params::posTiltRate, 0.1f, 100},

  // Friction Compensation
  {"FRIC", &Params::fricPwm, 0, 400},
  {"FRICW", &Params::fricWidth, 0, 500},
  {"FRICHZ", &Params::fricHz, 0.5f, 90},

  // Sensor Filter
  {"AHZ", &Params::angleHz, 1, 90},
  {"WHZ", &Params::omegaHz, 1, 90},
  {"VHZ", &Params::velHz, 0.5f, 50},

  // Automatic Track
  {"SEEK", &Params::seekPwm, 200, 600},

  // Energy-Based Swing Up
  {"SKE", &Params::swKe, 0, 5000},
  {"SEREF", &Params::swEref, 0.8f, 1.2f},
  {"SKX", &Params::swKx, 0, 50},
  {"SKV", &Params::swKv, 0, 20},

  // Swing PWM
  {"SPMAX", &Params::swPwmMax, 200, 1023},
  {"SPMIN", &Params::swPumpMin, 0, 400},
  {"SKICK", &Params::swKickPwm, 0, 800},

  // Swing Capture
  {"SCAPD", &Params::swCapDeg, 3, 30},
  {"SCAPW", &Params::swCapDps, 30, 600},
  {"SCAPKD", &Params::swCapKd, 0, 100},

  // Swing Safety
  {"SSOFT", &Params::swSoftPct, 10, 70},
  {"SLIM", &Params::swLimitPct, 20, 80},

  // Effective Pendulum Length
  {"SL", &Params::swL, 0.05f, 1.0f},

  // PRBS Excitation
  {"EXC", &Params::excPwm, 0, 300},

  // Zero Angle Offset
  {"ZOFF", &Params::zoff, -15, 15},

  // Position Integral / Automatic Trim
  {"PKI", &Params::posKi, 0, 0.2f}
};

// ============================================================================
// DEFAULT PARAMETERS
// ============================================================================

Params defaultParams() {
  Params p;

  // Inner PID
  p.kp = DEF_KP;
  p.ki = DEF_KI;
  p.kd = DEF_KD;

  // Outer PID
  p.posKp = DEF_POS_KP;
  p.posKd = DEF_POS_KD;
  p.posMaxTilt = DEF_POS_MAX_TILT;
  p.posTiltRate = DEF_POS_TILT_RATE;

  // Friction Compensation
  p.fricPwm = DEF_FRIC_PWM;
  p.fricWidth = DEF_FRIC_WIDTH;
  p.fricHz = DEF_FRIC_HZ;

  // Sensor Filter
  p.angleHz = DEF_ANGLE_HZ;
  p.omegaHz = DEF_OMEGA_HZ;
  p.velHz = DEF_VEL_HZ;

  // Automatic Track
  p.seekPwm = DEF_SEEK_PWM;

  // Swing Up
  p.swKe = DEF_SW_KE;
  p.swEref = DEF_SW_EREF;
  p.swKx = DEF_SW_KX;
  p.swKv = DEF_SW_KV;

  // Swing PWM
  p.swPwmMax = DEF_SW_PWM_MAX;
  p.swPumpMin = DEF_SW_PUMP_MIN;
  p.swKickPwm = DEF_SW_KICK_PWM;

  // Swing Capture
  p.swCapDeg = DEF_SW_CAP_DEG;
  p.swCapDps = DEF_SW_CAP_DPS;
  p.swCapKd = DEF_SW_CAP_KD;

  // Swing Safety
  p.swSoftPct = DEF_SW_SOFT_PCT;
  p.swLimitPct = DEF_SW_LIMIT_PCT;

  // Pendulum Length
  p.swL = DEF_SW_L;

  // PRBS Excitation
  p.excPwm = DEF_EXC_PWM;

  // Zero Offset
  p.zoff = 0.0f;

  // Automatic Trim
  p.posKi = DEF_POS_KI;

  return p;
}

// ============================================================================
// PARAMETER VALIDATION
// ============================================================================

bool paramsValid(const Params &p) {

  for (int i = 0; i < PTAB_N; ++i) {

    float v = p.*(PTAB[i].field);

    if (!isfinite(v) ||
        v < PTAB[i].lo ||
        v > PTAB[i].hi) {
      return false;
    }
  }

  return p.swSoftPct < p.swLimitPct &&
         p.posMaxTilt < 0.5f * ANGLE_LIMIT;
}

// ============================================================================
// FIND PARAMETER BY NAME
// ============================================================================

int findParam(const char *name) {

  for (int i = 0; i < PTAB_N; ++i) {

    if (strcasecmp(name, PTAB[i].name) == 0) {
      return i;
    }
  }

  return -1;
}
