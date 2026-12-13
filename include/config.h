
#pragma once
#include <Arduino.h>

// ============================================================================
// IP570 INVERTED PENDULUM V8 OPTIMIZED
// ESP32 DUAL CORE
//
// PWM        : 20 kHz / 11-bit
// Control    : 500 Hz / 2 ms (target)
// Telemetry  : 200 Hz
// Controller : Cascade PID
// ============================================================================

// ============================================================================
// 01. INNER PID - ANGLE CONTROL
// ============================================================================

constexpr float DEF_KP = 210.0f;
constexpr float DEF_KI = 0.0f;
constexpr float DEF_KD = 5.0f;

constexpr float INTEGRAL_LIMIT = 50.0f;

// ============================================================================
// 02. OUTER LOOP - POSITION CONTROL
// ============================================================================

constexpr float DEF_POS_KP = 0.050f;
constexpr float DEF_POS_KD = 0.025f;
constexpr float DEF_POS_KI = 0.012f;

constexpr float DEF_POS_MAX_TILT = 4.5f;
constexpr float DEF_POS_TILT_RATE = 25.0f;

// Redaman tambahan saat cart bergerak cepat
constexpr float POS_KD_BOOST = 0.08f;
constexpr float POS_KD_BOOST_DB = 60.0f;

// ============================================================================
// 03. AUTOMATIC TRIM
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
// 04. FRICTION COMPENSATION
// ============================================================================

// Satuan PWM kontrol tetap menggunakan skala V8 (0-1023)

constexpr float DEF_FRIC_PWM = 200.0f;
constexpr float DEF_FRIC_WIDTH = 50.0f;
constexpr float DEF_FRIC_HZ = 15.0f;

// ============================================================================
// 05. SENSOR FILTER
// ============================================================================

constexpr float DEF_ANGLE_HZ = 30.0f;
constexpr float DEF_OMEGA_HZ = 15.0f;
constexpr float DEF_VEL_HZ = 8.0f;

// ============================================================================
// 06. AUTOMATIC TRACK MEASUREMENT
// ============================================================================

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

// Panjang lintasan cart dalam milimeter
constexpr float TRACK_MM = 555.0f;

// ============================================================================
// 07. ENERGY-BASED SWING UP
// ============================================================================

constexpr float DEF_SW_KE = 350.0f;
constexpr float DEF_SW_EREF = 0.985f;

constexpr float DEF_SW_KX = 4.0f;
constexpr float DEF_SW_KV = 0.2f;

constexpr float DEF_SW_PWM_MAX = 650.0f;
constexpr float DEF_SW_PUMP_MIN = 130.0f;
constexpr float DEF_SW_KICK_PWM = 450.0f;

// ============================================================================
// 08. SWING CAPTURE
// ============================================================================

constexpr float DEF_SW_CAP_DEG = 14.0f;
constexpr float DEF_SW_CAP_DPS = 90.0f;
constexpr float DEF_SW_CAP_KD = 15.0f;

constexpr uint32_t SW_CAP_BLEND_MS = 600;
constexpr uint32_t SW_RETRY_WINDOW_MS = 2000;
constexpr uint32_t SW_CATCH_MS = 2500;

constexpr float SW_CATCH_TILT = 8.0f;
constexpr float SW_CATCH_RATE = 60.0f;

constexpr float SW_CAPTURE_POS = 30.0f;
constexpr float SW_CAPTURE_VEL = 80.0f;

// ============================================================================
// 09. SWING SAFETY
// ============================================================================

constexpr float DEF_SW_SOFT_PCT = 50.0f;
constexpr float DEF_SW_LIMIT_PCT = 75.0f;

// Panjang efektif pendulum 38 cm
// Batang seragam: L efektif = 2/3 panjang fisik

constexpr float DEF_SW_L = 0.2533f;

// OPTIMIZED: batas kehilangan pembacaan sensor
constexpr uint32_t SW_NOANGLE_MS = 1200;

// ============================================================================
// 10. SWING RECOVERY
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

// OPTIMIZED: proteksi Swing tambahan
constexpr uint32_t SW_BLIND_RESTART_MS = 900;
constexpr uint32_t SW_TOTAL_TIMEOUT_MS = 30000;
constexpr unsigned SW_MAX_RETRIES = 5;

constexpr uint32_t SW_BLIND_HOLD_MS = 250;

constexpr float SW_START_MIN_DEG = 120.0f;
constexpr float SW_START_MAX_E = -0.5f;

constexpr float GRAVITY = 9.81f;

// ============================================================================
// 11. PRBS EXCITATION
// ============================================================================

constexpr float DEF_EXC_PWM = 0.0f;
constexpr uint32_t EXC_BIT_MS = 20;

// ============================================================================
// 12. PWM MOTOR - OPTIMIZED 11-BIT
// ============================================================================

constexpr int PWM_FREQ = 20000;

// Resolusi PWM hardware
constexpr int PWM_BITS = 11;

// Maksimum duty hardware = 2047
constexpr int PWM_HW_LIMIT = (1 << PWM_BITS) - 1;

// Skala kontrol legacy V8
// Dipertahankan agar PID dan NVS tetap kompatibel
constexpr int PWM_LIMIT = 1023;

// Konversi output kontrol ke PWM hardware
constexpr float PWM_HW_SCALE =
    float(PWM_HW_LIMIT) / PWM_LIMIT;

// Arah motor
constexpr int MOTOR_SIGN = -1;

// Active brake setelah STOP / fault
constexpr uint32_t BRAKE_MS = 300;

// ============================================================================
// 13. AUTO HOMING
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
// 14. BALANCE SAFETY AND START CONDITIONS
// ============================================================================

constexpr float START_ANGLE = 4.0f;

// Proteksi sudut pendulum
constexpr float ANGLE_LIMIT = 40.0f;

// Margin setiap ujung lintasan
constexpr float EDGE_MARGIN = 0.10f;

constexpr float BALANCE_LIMIT_PCT =
    100.0f * (1.0f - 2.0f * EDGE_MARGIN);

// Prediksi jarak pengereman
constexpr float EDGE_STOP_S = 0.07f;

constexpr float EDGE_PRED_EXTRA_PCT = 16.0f;
constexpr float EDGE_HARD_PCT = 96.0f;

// Syarat START
constexpr float START_POS_PCT = 20.0f;
constexpr float START_OMEGA = 45.0f;
constexpr float START_VEL_PCT = 8.0f;

constexpr float MAX_POS_OVERRUN_PCT = 4.0f;

constexpr uint32_t START_STABLE_MS = 150;

// Proteksi motor dan encoder macet
constexpr int BALANCE_STALL_PWM = 250;

constexpr uint32_t BALANCE_STALL_MS = 400;

constexpr int BALANCE_PROGRESS_COUNTS = 3;

// ============================================================================
// 15. REAL-TIME CONTROL - OPTIMIZED 500 Hz
// ============================================================================

// Periode kontrol nominal = 2 ms
constexpr int SAMPLE_MS = 2;

// Periode dalam mikrodetik
constexpr uint32_t SAMPLE_US = SAMPLE_MS * 1000u;

// Validasi interval sampling
// DT_MIN = 1 ms
// DT_MAX = 3.5 ms

constexpr float DT_MIN = SAMPLE_MS * 0.0005f;
constexpr float DT_MAX = SAMPLE_MS * 0.00175f;

// Telemetry rata-rata 200 Hz
// Independen dari frekuensi kontrol
constexpr uint32_t TELEM_US = 5000;

// Performance monitoring setiap 1 detik
constexpr uint32_t PERF_MS = 1000;

// ============================================================================
// 16. ADC CONFIGURATION
// ============================================================================

// 16 sampel, buang 4 terkecil dan 4 terbesar
constexpr int ADC_SAMPLES = 16;
constexpr int ADC_TRIM = 4;

constexpr int ADC_MIN = 60;
constexpr int ADC_MAX = 4035;

// Validasi kalibrasi sudut
constexpr int ADC_MIN_30_DELTA = 50;
constexpr int ADC_MIN_60_DELTA = 30;
constexpr int ADC_MAX_30_DELTA = 1000;

// Batas kemiringan peta ADC
constexpr float MAP_SLOPE_MIN = 2.0f;
constexpr float MAP_SLOPE_MAX = 25.0f;

// ============================================================================
// 17. ANGLE ESTIMATOR
// ============================================================================

constexpr float EST_JUMP_DEG = 15.0f;

// Pertahankan durasi toleransi kehilangan sensor
// sekitar 15 ms meskipun sampling berubah

constexpr int EST_MISS_LIMIT =
    (15 + SAMPLE_MS - 1) / SAMPLE_MS;

// Pertahankan jendela reacquisition sekitar 10 ms

constexpr int EST_ACQ_N =
    (10 + SAMPLE_MS - 1) / SAMPLE_MS + 1;

constexpr float EST_ACQ_STEP_DEG = 8.0f;
constexpr float EST_REACQ_EDGE_DEG = 35.0f;

constexpr float DEG2RAD = 0.0174532925f;

// ============================================================================
// 18. BUTTON, OLED AND SERIAL
// ============================================================================

constexpr uint32_t DEBOUNCE_MS = 30;

constexpr uint32_t OLED_MENU_MS = 80;
constexpr uint32_t OLED_LIVE_MS = 100;

constexpr uint32_t STATUS_MS = 200;

constexpr uint32_t SERIAL_BAUD = 460800;

// ============================================================================
// 19. FREERTOS QUEUE
// ============================================================================

constexpr int TELEM_QUEUE_LEN = 256;
constexpr int TELEM_DRAIN = 32;

constexpr int CMD_QUEUE_LEN = 8;

// ============================================================================
// 20. NVS STORAGE
// ============================================================================

constexpr int CAL_STEPS = 8;

// Angle calibration
constexpr uint32_t CAL_MAGIC = 0x50454E44u;

constexpr uint32_t CAL_VERSION_V1 = 1u;
constexpr uint32_t CAL_VERSION = 2u;

// Live tuning parameters
constexpr uint32_t PAR_MAGIC = 0x50415231u;
constexpr uint32_t PAR_VERSION = 4u;

// Track span
constexpr uint32_t SPAN_MAGIC = 0x5350414Eu;
constexpr uint32_t SPAN_VERSION = 1u;

// ============================================================================
// 21. PCB PIN CONFIGURATION
// ============================================================================

// BTS7960 motor driver
constexpr int RPWM = 25;
constexpr int LPWM = 26;
constexpr int EN = 23;

// Current sense (belum digunakan)
constexpr int R_IS = 32;
constexpr int L_IS = 33;

// Potentiometer
constexpr int ANGLE_PIN = 34;

// Incremental encoder
constexpr int ENC_A = 18;
constexpr int ENC_B = 19;

// OLED I2C
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;

// Pushbutton - active LOW
constexpr int BTN_START = 13;
constexpr int BTN_STOP = 14;

// ============================================================================
// 22. TRACK SAFETY CONFIGURATION
// ============================================================================

// Nonaktifkan pencarian ujung berdasarkan motor macet
// karena limit switch belum dipasang.
// Gunakan TRACK MANUAL.

constexpr bool ALLOW_STALL_TRACK = false;

// Limit switch - belum terpasang
constexpr int LIMIT_L = -1;
constexpr int LIMIT_R = -1;

// ============================================================================
// 23. COMPILE-TIME CONFIGURATION VALIDATION
// ============================================================================

static_assert(
    MOTOR_SIGN == 1 || MOTOR_SIGN == -1,
    "MOTOR_SIGN invalid"
);

static_assert(
    PWM_HW_LIMIT == 2047 && PWM_LIMIT == 1023,
    "PWM scale invalid"
);

static_assert(
    ADC_SAMPLES > 2 * ADC_TRIM,
    "ADC trim invalid"
);

static_assert(
    START_POS_PCT < BALANCE_LIMIT_PCT &&
    HOME_TOL_PCT < START_POS_PCT,
    "Limit invalid"
);

static_assert(
    DEF_POS_MAX_TILT < ANGLE_LIMIT &&
    START_ANGLE < ANGLE_LIMIT,
    "Angle limit invalid"
);

static_assert(
    DEF_SW_SOFT_PCT < DEF_SW_LIMIT_PCT &&
    DEF_SW_LIMIT_PCT <= BALANCE_LIMIT_PCT &&
    SW_CAPTURE_POS < DEF_SW_LIMIT_PCT,
    "Swing limit invalid"
);
