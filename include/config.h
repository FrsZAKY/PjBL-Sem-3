
#pragma once

#include <Arduino.h>
#include <stdint.h>

// ============================================================================
// IP570 V9.1 - OPTIMIZED ORIGINAL LOGIC
// Algorithm V8 + Hardware V9
// Control 500 Hz | ADC DMA 32 kHz | PWM 11-bit
// ============================================================================

// ============================================================================
// 01. CPU AND FREERTOS
// ============================================================================

constexpr uint32_t CPU_FREQ_MHZ = 240;

constexpr int CONTROL_CORE = 1;
constexpr int MONITOR_CORE = 0;

constexpr int CONTROL_PRIORITY = 4;
constexpr int MONITOR_PRIORITY = 1;

constexpr uint32_t CONTROL_STACK_SIZE = 8192;
constexpr uint32_t MONITOR_STACK_SIZE = 8192;

// ============================================================================
// 02. CONTROL TIMING - GPTIMER 500 Hz
// ============================================================================

constexpr uint32_t SAMPLE_MS = 2;
constexpr uint32_t SAMPLE_US = SAMPLE_MS * 1000u;

constexpr uint32_t CONTROL_HZ = 1000000u / SAMPLE_US;

constexpr uint32_t CONTROL_TIMER_HZ = 1000000u;

constexpr uint64_t CONTROL_TIMER_ALARM =
    uint64_t(CONTROL_TIMER_HZ) * SAMPLE_US / 1000000u;

constexpr uint32_t CONTROL_DEADLINE_US = SAMPLE_US;

constexpr uint32_t CONTROL_WAKE_TIMEOUT_MS = SAMPLE_MS * 2u;

constexpr uint32_t TIMING_READY_MS = 100;

constexpr float DT_MIN = 0.001f;
constexpr float DT_MAX = 0.020f;

// ============================================================================
// 03. CASCADE PID - ORIGINAL V8
// ============================================================================

// Inner loop: angle PID.

constexpr float DEF_KP = 300.0f;
constexpr float DEF_KI = 0.0f;
constexpr float DEF_KD = 25.0f;

// Outer loop: cart position control.

constexpr float DEF_POS_KP = 0.0325f;
constexpr float DEF_POS_KD = 0.045f;
constexpr float DEF_POS_KI = 0.0f;

constexpr float DEF_POS_MAX_TILT = 4.5f;
constexpr float DEF_POS_TILT_RATE = 25.0f;

constexpr float POS_KD_BOOST = 0.08f;
constexpr float POS_KD_BOOST_DB = 60.0f;

constexpr float INTEGRAL_LIMIT = 50.0f;

// ============================================================================
// 04. AUTOMATIC TRIM - ORIGINAL V8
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
// 05. CONTINUOUS FRICTION COMPENSATION - ORIGINAL V8
// ============================================================================

// out = u + FRIC * tanh(LPF(u) / FRICW)
//
// Tidak menggunakan minimum PWM paksa.
// Ambang gerak motor aktual sekitar PWM 250.

constexpr float DEF_FRIC_PWM = 200.0f;
constexpr float DEF_FRIC_WIDTH = 50.0f;
constexpr float DEF_FRIC_HZ = 15.0f;

// ============================================================================
// 06. SENSOR FILTER - ORIGINAL V8
// ============================================================================

// Cutoff tetap dalam Hz.
// Koefisien filter dihitung berdasarkan dt aktual.

constexpr float DEF_ANGLE_HZ = 30.0f;
constexpr float DEF_OMEGA_HZ = 15.0f;
constexpr float DEF_VEL_HZ = 8.0f;

// ============================================================================
// 07. PWM HARDWARE - 11 BIT
// ============================================================================

constexpr int PWM_FREQ = 20000;
constexpr int PWM_BITS = 11;

constexpr int PWM_HW_LIMIT = (1 << PWM_BITS) - 1;

// Skala algoritma V8 tetap 10-bit.

constexpr int PWM_LIMIT = 1023;
constexpr int PWM_MAX = PWM_LIMIT;
constexpr int PWM_MIN = 0;

constexpr float PWM_DEADBAND = 0.0f;

constexpr float PWM_HW_SCALE =
    float(PWM_HW_LIMIT) / float(PWM_LIMIT);

constexpr int MOTOR_SIGN = -1;

constexpr uint32_t BRAKE_MS = 300;

// ============================================================================
// 08. ADC CONTINUOUS DMA
// ============================================================================

constexpr int ADC_BITS = 12;

constexpr uint32_t ADC_SAMPLE_HZ = 32000;

constexpr int ADC_SAMPLES = 16;
constexpr int ADC_TRIM = 4;

constexpr int ADC_DMA_FRAME_SAMPLES = 16;

constexpr uint32_t ADC_DMA_POOL_BYTES = 2048;

constexpr int ADC_DMA_MAX_FRAMES = 24;

constexpr uint32_t ADC_MAX_AGE_US = 2000;

// ADC calibration limits.

constexpr int ADC_MIN = 60;
constexpr int ADC_MAX = 4035;

constexpr int ADC_MIN_30_DELTA = 50;
constexpr int ADC_MIN_60_DELTA = 30;
constexpr int ADC_MAX_30_DELTA = 1000;

constexpr float MAP_SLOPE_MIN = 2.0f;
constexpr float MAP_SLOPE_MAX = 25.0f;

// ============================================================================
// 09. ANGLE ESTIMATOR - ADJUSTED FOR 500 Hz
// ============================================================================

// V8 reference period: 5 ms.

constexpr uint32_t V8_SAMPLE_MS = 5;

// Maximum prediction residual.
//
// Tetap 15 derajat karena merupakan selisih
// pengukuran dengan hasil prediksi estimator,
// bukan sekadar batas kecepatan per sampel.

constexpr float EST_JUMP_DEG = 15.0f;

// V8: 3 samples x 5 ms = 15 ms.
// V9.1: 8 samples x 2 ms = 16 ms.

constexpr int EST_MISS_LIMIT =
    (3 * V8_SAMPLE_MS + SAMPLE_MS - 1) / SAMPLE_MS;

// V8: 3 samples = 2 intervals = 10 ms.
// V9.1: 6 samples = 5 intervals = 10 ms.

constexpr int EST_ACQ_N =
    (2 * V8_SAMPLE_MS + SAMPLE_MS - 1) / SAMPLE_MS + 1;

// V8: maximum 8 degrees between samples at 5 ms.
// V9.1: equivalent 3.2 degrees at 2 ms.

constexpr float EST_ACQ_STEP_DEG =
    8.0f * float(SAMPLE_MS) / float(V8_SAMPLE_MS);

constexpr float EST_REACQ_EDGE_DEG = 35.0f;

constexpr float DEG2RAD = 0.0174532925f;

// ============================================================================
// 10. TRACK CALIBRATION
// ============================================================================

constexpr bool ALLOW_STALL_TRACK = false;

constexpr float DEF_SEEK_PWM = 330.0f;

constexpr uint32_t TRACK_STALL_MS = 250;
constexpr uint32_t TRACK_START_MS = 600;

constexpr int TRACK_PROGRESS_COUNTS = 4;

constexpr uint32_t TRACK_TIMEOUT_MS = 15000;
constexpr uint32_t TRACK_PAUSE_MS = 300;

constexpr int TRACK_BOOST_PWM = 50;
constexpr int TRACK_MAX_BOOST = 2;

constexpr int MIN_TRACK_COUNTS = 200;
constexpr int TRACK_REV_COUNTS = 30;

constexpr float TRACK_IMPACT_FRAC = 0.70f;
constexpr float TRACK_STOP_FRAC = 0.30f;

constexpr float TRACK_MM = 555.0f;

// ============================================================================
// 11. HOMING - ORIGINAL V8
// ============================================================================

constexpr int HOME_PWM_FAST = 450;
constexpr int HOME_PWM_SLOW = 400;

constexpr float HOME_SLOW_PCT = 20.0f;
constexpr float HOME_TOL_PCT = 3.0f;

constexpr float HOME_RIGHT_OVERRUN_PCT = 0.5f;

constexpr uint32_t HOME_TIMEOUT_MS = 10000;
constexpr uint32_t HOME_STALL_MS = 700;

constexpr uint32_t HOME_SETTLE_MS = 300;
constexpr uint32_t HOME_SETTLE_TIMEOUT_MS = 2000;

constexpr int HOME_PROGRESS_COUNTS = 3;

constexpr float HOME_WRONG_PCT = 2.0f;

// ============================================================================
// 12. BALANCE SAFETY - ORIGINAL V8
// ============================================================================

constexpr float START_ANGLE = 4.0f;
constexpr float ANGLE_LIMIT = 25.0f;

constexpr float EDGE_MARGIN = 0.10f;

// Balance travel protection, measured from calibrated track center.
constexpr float BALANCE_LIMIT_MM = 170.0f;
constexpr float BALANCE_LIMIT_PCT =
    200.0f * BALANCE_LIMIT_MM / TRACK_MM;

// Preserve the existing Swing Up travel envelope (not the Balance limit).
constexpr float SW_LEGACY_LIMIT_PCT =
    100.0f * (1.0f - 2.0f * EDGE_MARGIN);

constexpr float EDGE_STOP_S = 0.07f;

constexpr float EDGE_PRED_EXTRA_PCT = 16.0f;
constexpr float EDGE_HARD_PCT = 96.0f;

constexpr float START_POS_PCT = 20.0f;
constexpr float START_OMEGA = 45.0f;
constexpr float START_VEL_PCT = 8.0f;

constexpr float MAX_POS_OVERRUN_PCT = 4.0f;

constexpr uint32_t START_STABLE_MS = 150;

// Stall detection, bukan minimum PWM paksa.

constexpr int BALANCE_STALL_PWM = 250;

constexpr uint32_t BALANCE_STALL_MS = 400;

constexpr int BALANCE_PROGRESS_COUNTS = 3;

// ============================================================================
// 13. ENERGY-BASED SWING UP - ORIGINAL V8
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

// Effective pendulum length.

constexpr float DEF_SW_L = 0.2533f;

constexpr float GRAVITY = 9.81f;

constexpr float SW_CAPTURE_POS = 30.0f;
constexpr float SW_CAPTURE_VEL = 80.0f;

constexpr uint32_t SW_NOANGLE_MS = 20000;

constexpr float SW_MAX_DPS = 1100.0f;

constexpr float SW_KICK_EXIT_E = 0.13f;
constexpr float SW_EHOLD_DEG = 60.0f;

constexpr int SW_KICK_HALVES = 10;

constexpr uint32_t SW_BLIND_RESTART_MS = 2500;
constexpr uint32_t SW_BLIND_HOLD_MS = 250;

constexpr float SW_START_MIN_DEG = 120.0f;
constexpr float SW_START_MAX_E = -0.5f;

// ============================================================================
// 14. SWING RECOVERY - ORIGINAL V8
// ============================================================================

constexpr uint32_t SW_REC_BRAKE_MS = 200;

constexpr float SW_REC_TOL_PCT = 8.0f;

constexpr uint32_t SW_REC_QUIET_MS = 150;

constexpr uint32_t SW_REC_SETTLE_MAX_MS = 1000;

constexpr uint32_t SW_REC_TIMEOUT_MS = 8000;

// ============================================================================
// 15. PRBS - SYSTEM IDENTIFICATION
// ============================================================================

// Default OFF.

constexpr float DEF_EXC_PWM = 0.0f;

// PRBS period for low-frequency closed-loop identification.
constexpr uint32_t EXC_BIT_MS = 80;

// ============================================================================
// 16. TELEMETRY - 500 Hz
// ============================================================================

// Target satu data per periode kontrol.

constexpr uint32_t TELEM_US = SAMPLE_US;

constexpr uint32_t SERIAL_BAUD = 921600;

constexpr int TELEM_QUEUE_LEN = 256;
constexpr int TELEM_DRAIN = 32;

constexpr int CMD_QUEUE_LEN = 8;

constexpr uint32_t PERF_MS = 1000;
constexpr uint32_t STATUS_MS = 200;

// ============================================================================
// 17. OLED AND BUTTONS
// ============================================================================

constexpr uint32_t DEBOUNCE_MS = 30;

constexpr uint32_t OLED_MENU_MS = 80;
constexpr uint32_t OLED_LIVE_MS = 100;

// ============================================================================
// 18. NVS STORAGE
// ============================================================================

// Format NVS tidak diubah.

constexpr int CAL_STEPS = 8;

constexpr uint32_t CAL_MAGIC = 0x50454E44u;

constexpr uint32_t CAL_VERSION_V1 = 1u;
constexpr uint32_t CAL_VERSION = 2u;

constexpr uint32_t PAR_MAGIC = 0x50415231u;

constexpr uint32_t PAR_VERSION = 4u;

constexpr uint32_t SPAN_MAGIC = 0x5350414Eu;

constexpr uint32_t SPAN_VERSION = 1u;

// ============================================================================
// 19. PCB PIN CONFIGURATION - UNCHANGED
// ============================================================================

// Motor driver BTS7960.

constexpr int RPWM = 25;
constexpr int LPWM = 26;
constexpr int EN = 23;

// Current sense.

constexpr int R_IS = 32;
constexpr int L_IS = 33;

// Pendulum potentiometer.

constexpr int ANGLE_PIN = 34;

// Cart encoder.

constexpr int ENC_A = 18;
constexpr int ENC_B = 19;

// OLED I2C.

constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;

// Buttons - active LOW.

constexpr int BTN_START = 13;
constexpr int BTN_STOP = 14;

// Optional limit switches.

constexpr int LIMIT_L = -1;
constexpr int LIMIT_R = -1;

// ============================================================================
// 20. COMPILE-TIME CONFIGURATION VALIDATION
// ============================================================================

static_assert(
    MOTOR_SIGN == 1 || MOTOR_SIGN == -1,
    "MOTOR_SIGN invalid"
);

static_assert(
    SAMPLE_MS > 0,
    "Sample period invalid"
);

static_assert(
    CONTROL_TIMER_ALARM > 0,
    "GPTimer alarm invalid"
);

static_assert(
    CONTROL_HZ == 500,
    "Control frequency must be 500 Hz"
);

static_assert(
    PWM_HW_LIMIT == 2047 && PWM_LIMIT == 1023,
    "PWM scale invalid"
);

static_assert(
    PWM_MIN == 0,
    "Forced minimum PWM must remain disabled"
);

static_assert(
    ADC_BITS == 12,
    "ADC resolution invalid"
);

static_assert(
    ADC_SAMPLES > 2 * ADC_TRIM,
    "ADC trim invalid"
);

static_assert(
    ADC_DMA_FRAME_SAMPLES >= ADC_SAMPLES,
    "ADC DMA frame invalid"
);

static_assert(
    START_POS_PCT < BALANCE_LIMIT_PCT &&
    HOME_TOL_PCT < START_POS_PCT,
    "Position limit invalid"
);

static_assert(
    DEF_POS_MAX_TILT < ANGLE_LIMIT &&
    START_ANGLE < ANGLE_LIMIT,
    "Angle limit invalid"
);

static_assert(
    DEF_SW_SOFT_PCT < DEF_SW_LIMIT_PCT &&
    DEF_SW_LIMIT_PCT <= SW_LEGACY_LIMIT_PCT &&
    SW_CAPTURE_POS < DEF_SW_LIMIT_PCT,
    "Swing limit invalid"
);