
#pragma once
#include <Arduino.h>

// ============================================================================
// BALANCE - CASCADE PID
// ============================================================================

constexpr float DEF_KP = 250.0f;
constexpr float DEF_KI = 0.0f;
constexpr float DEF_KD = 5.0f;

constexpr float DEF_POS_KP = 0.050f;
constexpr float DEF_POS_KD = 0.025f;
constexpr float DEF_POS_MAX_TILT = 4.5f;
constexpr float DEF_POS_TILT_RATE = 25.0f;

constexpr float POS_KD_BOOST = 0.08f;
constexpr float POS_KD_BOOST_DB = 60.0f;
constexpr float DEF_POS_KI = 0.012f;
constexpr float INTEGRAL_LIMIT = 50.0f;

// ============================================================================
// AUTOMATIC TRIM
// ============================================================================

constexpr float TRIM_MAX = 8.0f;
constexpr float TRIM_OBS_LPF_HZ = 1.0f;
constexpr float TRIM_OBS_ADAPT_HZ = 0.15f;
constexpr float TRIM_OBS_SLOW_HZ = 0.03f;

constexpr uint32_t TRIM_FAST_MS = 2500;

constexpr float TRIM_QUIET_VEL = 100.0f;
constexpr float TRIM_QUIET_DPS = 100.0f;
constexpr float TRIM_QUIET_POS = 50.0f;

constexpr uint32_t TRIM_GOOD_MS = 1000;

constexpr float TRIM_INT_POS = 25.0f;
constexpr float TRIM_INT_VEL = 40.0f;

// ============================================================================
// FRICTION COMPENSATION
// ============================================================================

constexpr float DEF_FRIC_PWM = 200.0f;
constexpr float DEF_FRIC_WIDTH = 50.0f;
constexpr float DEF_FRIC_HZ = 15.0f;

// ============================================================================
// SENSOR FILTER
// ============================================================================

constexpr float DEF_ANGLE_HZ = 30.0f;
constexpr float DEF_OMEGA_HZ = 15.0f;
constexpr float DEF_VEL_HZ = 8.0f;

// ============================================================================
// AUTOMATIC TRACK MEASUREMENT
// ============================================================================

constexpr float DEF_SEEK_PWM = 330.0f;

constexpr uint32_t TRACK_STALL_MS = 250;
constexpr uint32_t TRACK_START_MS = 600;
constexpr uint32_t TRACK_TIMEOUT_MS = 15000;
constexpr uint32_t TRACK_PAUSE_MS = 300;

constexpr int TRACK_PROGRESS_COUNTS = 4;
constexpr int TRACK_BOOST_PWM = 50;
constexpr int TRACK_MAX_BOOST = 2;
constexpr int MIN_TRACK_COUNTS = 200;
constexpr int TRACK_REV_COUNTS = 30;

constexpr float TRACK_IMPACT_FRAC = 0.70f;
constexpr float TRACK_STOP_FRAC = 0.30f;
constexpr float TRACK_MM = 555.0f;

// ============================================================================
// ENERGY-BASED SWING UP
// ============================================================================

constexpr float DEF_SW_KE = 350.0f;
constexpr float DEF_SW_EREF = 0.985f;
constexpr float DEF_SW_KX = 4.0f;
constexpr float DEF_SW_KV = 0.2f;

constexpr float DEF_SW_PWM_MAX = 650.0f;
constexpr float DEF_SW_PUMP_MIN = 130.0f;
constexpr float DEF_SW_KICK_PWM = 450.0f;

constexpr float DEF_SW_CAP_DEG = 14.0f;
constexpr float DEF_SW_CAP_DPS = 90.0f;
constexpr float DEF_SW_CAP_KD = 15.0f;

constexpr uint32_t SW_CAP_BLEND_MS = 600;
constexpr uint32_t SW_RETRY_WINDOW_MS = 2000;
constexpr uint32_t SW_CATCH_MS = 2500;

constexpr float SW_CATCH_TILT = 8.0f;
constexpr float SW_CATCH_RATE = 60.0f;

constexpr float DEF_SW_SOFT_PCT = 50.0f;
constexpr float DEF_SW_LIMIT_PCT = 75.0f;
constexpr float DEF_SW_L = 0.2533f;

constexpr float SW_CAPTURE_POS = 30.0f;
constexpr float SW_CAPTURE_VEL = 80.0f;

constexpr uint32_t SW_NOANGLE_MS = 20000;

// ============================================================================
// SWING RECOVERY
// ============================================================================

constexpr uint32_t SW_REC_BRAKE_MS = 200;
constexpr float SW_REC_TOL_PCT = 8.0f;

constexpr uint32_t SW_REC_QUIET_MS = 150;
constexpr uint32_t SW_REC_SETTLE_MAX_MS = 1000;
constexpr uint32_t SW_REC_TIMEOUT_MS = 8000;

constexpr float SW_MAX_DPS = 1100.0f;
constexpr float SW_KICK_EXIT_E = 0.13f;
constexpr float SW_EHOLD_DEG = 60.0f;

constexpr int SW_KICK_HALVES = 10;

constexpr uint32_t SW_BLIND_RESTART_MS = 2500;
constexpr uint32_t SW_BLIND_HOLD_MS = 250;

constexpr float SW_START_MIN_DEG = 120.0f;
constexpr float SW_START_MAX_E = -0.5f;

constexpr float GRAVITY = 9.81f;

// ============================================================================
// PRBS - SYSTEM IDENTIFICATION
// ============================================================================

constexpr float DEF_EXC_PWM = 0.0f;
constexpr uint32_t EXC_BIT_MS = 20;

// ============================================================================
// MOTOR PWM
// ============================================================================

constexpr int PWM_FREQ = 20000;
constexpr int PWM_BITS = 10;
constexpr int PWM_LIMIT = 1023;
constexpr int MOTOR_SIGN = -1;

constexpr uint32_t BRAKE_MS = 300;

// ============================================================================
// AUTO HOMING
// ============================================================================

constexpr int HOME_PWM_FAST = 450;
constexpr int HOME_PWM_SLOW = 400;

constexpr float HOME_SLOW_PCT = 20.0f;
constexpr float HOME_TOL_PCT = 3.0f;

constexpr uint32_t HOME_TIMEOUT_MS = 10000;
constexpr uint32_t HOME_STALL_MS = 700;
constexpr uint32_t HOME_SETTLE_MS = 300;
constexpr uint32_t HOME_SETTLE_TIMEOUT_MS = 2000;

constexpr int HOME_PROGRESS_COUNTS = 3;
constexpr float HOME_WRONG_PCT = 2.0f;

// ============================================================================
// SAFETY AND START CONDITIONS
// ============================================================================

constexpr float START_ANGLE = 4.0f;
constexpr float ANGLE_LIMIT = 40.0f;

constexpr float EDGE_MARGIN = 0.10f;
constexpr float BALANCE_LIMIT_PCT =
    100.0f * (1.0f - 2.0f * EDGE_MARGIN);

constexpr float EDGE_STOP_S = 0.07f;
constexpr float EDGE_PRED_EXTRA_PCT = 16.0f;
constexpr float EDGE_HARD_PCT = 96.0f;

constexpr float START_POS_PCT = 20.0f;
constexpr float START_OMEGA = 45.0f;
constexpr float START_VEL_PCT = 8.0f;

constexpr float MAX_POS_OVERRUN_PCT = 4.0f;
constexpr uint32_t START_STABLE_MS = 150;

constexpr int BALANCE_STALL_PWM = 250;
constexpr uint32_t BALANCE_STALL_MS = 400;
constexpr int BALANCE_PROGRESS_COUNTS = 3;

// ============================================================================
// SAMPLING AND ANGLE SENSOR
// ============================================================================

constexpr int SAMPLE_MS = 5;

constexpr float DT_MIN = 0.001f;
constexpr float DT_MAX = 0.020f;

constexpr int ADC_SAMPLES = 16;
constexpr int ADC_TRIM = 4;

constexpr int ADC_MIN = 60;
constexpr int ADC_MAX = 4035;

constexpr int ADC_MIN_30_DELTA = 50;
constexpr int ADC_MIN_60_DELTA = 30;
constexpr int ADC_MAX_30_DELTA = 1000;

constexpr float MAP_SLOPE_MIN = 2.0f;
constexpr float MAP_SLOPE_MAX = 25.0f;

constexpr float EST_JUMP_DEG = 15.0f;
constexpr int EST_MISS_LIMIT = 3;
constexpr int EST_ACQ_N = 3;

constexpr float EST_ACQ_STEP_DEG = 8.0f;
constexpr float EST_REACQ_EDGE_DEG = 35.0f;
constexpr float DEG2RAD = 0.0174532925f;

// ============================================================================
// BUTTON, OLED AND SERIAL
// ============================================================================

constexpr uint32_t DEBOUNCE_MS = 30;

constexpr uint32_t OLED_MENU_MS = 80;
constexpr uint32_t OLED_LIVE_MS = 100;
constexpr uint32_t STATUS_MS = 200;

constexpr uint32_t SERIAL_BAUD = 460800;

// ============================================================================
// FREERTOS QUEUE
// ============================================================================

constexpr int TELEM_QUEUE_LEN = 256;
constexpr int TELEM_DRAIN = 32;
constexpr int CMD_QUEUE_LEN = 8;

// ============================================================================
// CALIBRATION AND NVS
// ============================================================================

constexpr int CAL_STEPS = 8;

constexpr uint32_t CAL_MAGIC = 0x50454E44u;
constexpr uint32_t CAL_VERSION_V1 = 1u;
constexpr uint32_t CAL_VERSION = 2u;

constexpr uint32_t PAR_MAGIC = 0x50415231u;
constexpr uint32_t PAR_VERSION = 4u;

constexpr uint32_t SPAN_MAGIC = 0x5350414Eu;
constexpr uint32_t SPAN_VERSION = 1u;

// ============================================================================
// PCB PIN CONFIGURATION
// ============================================================================

constexpr int RPWM = 25;
constexpr int LPWM = 26;
constexpr int EN = 23;

constexpr int R_IS = 32;
constexpr int L_IS = 33;

constexpr int ANGLE_PIN = 34;

constexpr int ENC_A = 18;
constexpr int ENC_B = 19;

constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;

constexpr int BTN_START = 13;
constexpr int BTN_STOP = 14;

constexpr int LIMIT_L = -1;
constexpr int LIMIT_R = -1;

// ============================================================================
// COMPILE-TIME VALIDATION
// ============================================================================

static_assert(MOTOR_SIGN == 1 || MOTOR_SIGN == -1,
              "MOTOR_SIGN invalid");

static_assert(PWM_LIMIT > 0 && PWM_LIMIT < (1 << PWM_BITS),
              "PWM invalid");

static_assert(ADC_SAMPLES > 2 * ADC_TRIM,
              "ADC trim invalid");

static_assert(START_POS_PCT < BALANCE_LIMIT_PCT &&
              HOME_TOL_PCT < START_POS_PCT,
              "Limit invalid");

static_assert(DEF_POS_MAX_TILT < ANGLE_LIMIT &&
              START_ANGLE < ANGLE_LIMIT,
              "Angle limit invalid");

static_assert(DEF_SW_SOFT_PCT < DEF_SW_LIMIT_PCT &&
              DEF_SW_LIMIT_PCT <= BALANCE_LIMIT_PCT &&
              SW_CAPTURE_POS < DEF_SW_LIMIT_PCT,
              "Swing limit invalid");
