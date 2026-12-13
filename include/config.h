
#pragma once

#include <Arduino.h>

// ============================================================================
// IP570 V9 HARDWARE OPTIMIZED
// ESP32-WROOM-32E
//
// CPU             : 240 MHz Dual Core
// Control         : 500 Hz
// Scheduler       : GPTimer
// ADC             : Continuous DMA 12-bit
// Encoder         : Hardware PCNT
// PWM             : 11-bit / 20 kHz
// Telemetry       : 200 Hz
// ============================================================================

// ============================================================================
// 01. CPU AND CORE CONFIGURATION
// ============================================================================

constexpr uint32_t CPU_FREQ_MHZ = 240;

constexpr int CONTROL_CORE = 1;
constexpr int MONITOR_CORE = 0;

constexpr int CONTROL_PRIORITY = 4;
constexpr int MONITOR_PRIORITY = 1;

constexpr uint32_t CONTROL_STACK_SIZE = 8192;
constexpr uint32_t MONITOR_STACK_SIZE = 8192;

// ============================================================================
// 02. REAL-TIME CONTROL SAMPLING
// ============================================================================

// Target awal 500 Hz.
// Ubah menjadi 1 setelah performa 500 Hz tervalidasi.

constexpr int SAMPLE_MS = 2;

constexpr uint32_t SAMPLE_US =
    SAMPLE_MS * 1000u;

constexpr uint32_t CONTROL_HZ =
    1000000u / SAMPLE_US;

// Hardware GPTimer menggunakan resolusi 1 MHz.
// 1 timer tick = 1 mikrodetik.

constexpr uint32_t CONTROL_TIMER_HZ = 1000000u;

constexpr uint64_t CONTROL_TIMER_ALARM =
    uint64_t(CONTROL_TIMER_HZ) *
    SAMPLE_US / 1000000u;

// Validasi interval sampling aktual.

constexpr float DT_MIN =
    SAMPLE_MS * 0.0005f;

constexpr float DT_MAX =
    SAMPLE_MS * 0.00175f;

// Deadline kontrol.

constexpr uint32_t CONTROL_DEADLINE_US =
    SAMPLE_US;

// Batas menunggu trigger timer.
// Jika trigger hilang, motor harus dihentikan.

constexpr uint32_t CONTROL_WAKE_TIMEOUT_MS =
    SAMPLE_MS * 2u;

// Stabilitas timing sebelum motor diizinkan bergerak.

constexpr uint32_t TIMING_READY_MS = 100;

// ============================================================================
// 03. ADC CONTINUOUS DMA
// ============================================================================

// GPIO34 menggunakan ADC1.
// Pemetaan channel dilakukan saat inisialisasi driver.

constexpr int ADC_BITS = 12;

// Target sampling ADC hardware 32 kS/s.

constexpr uint32_t ADC_SAMPLE_HZ = 32000;

// Trimmed mean:
// 16 sampel terbaru.
// Buang 4 terkecil dan 4 terbesar.
// Rata-rata 8 sampel tengah.

constexpr int ADC_SAMPLES = 16;
constexpr int ADC_TRIM = 4;

// Jumlah konversi ADC setiap frame DMA.

constexpr int ADC_DMA_FRAME_SAMPLES = 16;

// Internal storage DMA driver dalam byte.

constexpr uint32_t ADC_DMA_POOL_BYTES = 2048;

// Batasi jumlah frame yang diproses per siklus
// agar pembacaan ADC tidak menghambat kontrol.

constexpr int ADC_DMA_MAX_FRAMES = 12;

// Batas usia data ADC.

constexpr uint32_t ADC_MAX_AGE_US = SAMPLE_US;

// Validasi sensor sudut.

constexpr int ADC_MIN = 60;
constexpr int ADC_MAX = 4035;

constexpr int ADC_MIN_30_DELTA = 50;
constexpr int ADC_MIN_60_DELTA = 30;
constexpr int ADC_MAX_30_DELTA = 1000;

constexpr float MAP_SLOPE_MIN = 2.0f;
constexpr float MAP_SLOPE_MAX = 25.0f;

// ============================================================================
// 04. BALANCE CASCADE PID
// ============================================================================

constexpr float DEF_KP = 210.0f;
constexpr float DEF_KI = 0.0f;
constexpr float DEF_KD = 5.0f;

// Outer loop posisi cart.

constexpr float DEF_POS_KP = 0.050f;
constexpr float DEF_POS_KD = 0.025f;
constexpr float DEF_POS_KI = 0.012f;

constexpr float DEF_POS_MAX_TILT = 4.5f;
constexpr float DEF_POS_TILT_RATE = 25.0f;

// Tambahan damping ketika cart bergerak cepat.

constexpr float POS_KD_BOOST = 0.08f;
constexpr float POS_KD_BOOST_DB = 60.0f;

// Anti-windup integral.

constexpr float INTEGRAL_LIMIT = 50.0f;

// ============================================================================
// 05. AUTOMATIC TRIM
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
// 06. FRICTION COMPENSATION
// ============================================================================

constexpr float DEF_FRIC_PWM = 200.0f;
constexpr float DEF_FRIC_WIDTH = 50.0f;
constexpr float DEF_FRIC_HZ = 15.0f;

// ============================================================================
// 07. SENSOR FILTER
// ============================================================================

// Frekuensi cutoff filter dalam Hz.

constexpr float DEF_ANGLE_HZ = 30.0f;
constexpr float DEF_OMEGA_HZ = 15.0f;
constexpr float DEF_VEL_HZ = 8.0f;

// ============================================================================
// 08. ANGLE ESTIMATOR
// ============================================================================

constexpr float EST_JUMP_DEG = 15.0f;

constexpr int EST_MISS_LIMIT =
    (15 + SAMPLE_MS - 1) / SAMPLE_MS;

constexpr int EST_ACQ_N =
    (10 + SAMPLE_MS - 1) / SAMPLE_MS + 1;

constexpr float EST_ACQ_STEP_DEG = 8.0f;
constexpr float EST_REACQ_EDGE_DEG = 35.0f;

constexpr float DEG2RAD = 0.0174532925f;

// ============================================================================
// 09. PWM MOTOR
// ============================================================================

// Frekuensi switching BTS7960.

constexpr int PWM_FREQ = 20000;

// Resolusi hardware LEDC.

constexpr int PWM_BITS = 11;

constexpr int PWM_HW_LIMIT =
    (1 << PWM_BITS) - 1;

// Skala kontrol legacy agar parameter PID,
// serial dan NVS tetap kompatibel.

constexpr int PWM_LIMIT = 1023;

// ==================================================
// MINIMUM DAN MAKSIMUM PWM CART
// ==================================================

constexpr int PWM_MIN = 250;
constexpr int PWM_MAX = 1023;

// Deadband output kontrol.
// Digunakan saat penerapan minimum PWM yang aman.
// Bukan deadband sudut pendulum.

constexpr float PWM_DEADBAND = 5.0f;

// Konversi PWM kontrol ke hardware 11-bit.

constexpr float PWM_HW_SCALE =
    float(PWM_HW_LIMIT) / PWM_LIMIT;

// Arah motor sesuai konfigurasi sebelumnya.

constexpr int MOTOR_SIGN = -1;

// Active brake setelah STOP atau fault.

constexpr uint32_t BRAKE_MS = 300;

// ============================================================================
// 10. TRACK CALIBRATION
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

// Panjang lintasan cart.

constexpr float TRACK_MM = 555.0f;

// ============================================================================
// 11. HOMING CONTROL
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

// Proteksi ketika homing meninggalkan ujung kanan.

constexpr float HOME_RIGHT_OVERRUN_PCT = 0.5f;

// ============================================================================
// 12. SWING UP CONTROL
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

// Panjang efektif pendulum batang seragam.
// Panjang fisik 0.38 m.

constexpr float DEF_SW_L = 0.2533f;

constexpr float SW_CAPTURE_POS = 30.0f;
constexpr float SW_CAPTURE_VEL = 80.0f;

constexpr uint32_t SW_NOANGLE_MS = 1200;

constexpr float SW_MAX_DPS = 1100.0f;

constexpr float SW_KICK_EXIT_E = 0.13f;
constexpr float SW_EHOLD_DEG = 60.0f;

constexpr int SW_KICK_HALVES = 10;

constexpr uint32_t SW_BLIND_RESTART_MS = 900;
constexpr uint32_t SW_TOTAL_TIMEOUT_MS = 30000;

constexpr unsigned SW_MAX_RETRIES = 5;

constexpr uint32_t SW_BLIND_HOLD_MS = 250;

constexpr float SW_START_MIN_DEG = 120.0f;
constexpr float SW_START_MAX_E = -0.5f;

constexpr float GRAVITY = 9.81f;

// ============================================================================
// 13. SWING RECOVERY
// ============================================================================

constexpr uint32_t SW_REC_BRAKE_MS = 200;

constexpr float SW_REC_TOL_PCT = 8.0f;

constexpr uint32_t SW_REC_QUIET_MS = 150;
constexpr uint32_t SW_REC_SETTLE_MAX_MS = 1000;
constexpr uint32_t SW_REC_TIMEOUT_MS = 8000;

// ============================================================================
// 14. SAFETY AND START CONDITION
// ============================================================================

constexpr float START_ANGLE = 4.0f;

// Proteksi sudut pendulum.

constexpr float ANGLE_LIMIT = 40.0f;

// Batas aman cart.

constexpr float EDGE_MARGIN = 0.10f;

constexpr float BALANCE_LIMIT_PCT =
    100.0f * (1.0f - 2.0f * EDGE_MARGIN);

constexpr float EDGE_STOP_S = 0.07f;

constexpr float EDGE_PRED_EXTRA_PCT = 16.0f;
constexpr float EDGE_HARD_PCT = 96.0f;

// Kondisi awal Balance.

constexpr float START_POS_PCT = 20.0f;

constexpr float START_OMEGA = 45.0f;
constexpr float START_VEL_PCT = 8.0f;

constexpr float MAX_POS_OVERRUN_PCT = 4.0f;

constexpr uint32_t START_STABLE_MS = 150;

// Deteksi motor macet.

constexpr int BALANCE_STALL_PWM = 250;

constexpr uint32_t BALANCE_STALL_MS = 400;

constexpr int BALANCE_PROGRESS_COUNTS = 3;

// ============================================================================
// 15. PRBS EXCITATION
// ============================================================================

constexpr float DEF_EXC_PWM = 0.0f;

constexpr uint32_t EXC_BIT_MS = 20;

// ============================================================================
// 16. BUTTON AND OLED
// ============================================================================

constexpr uint32_t DEBOUNCE_MS = 30;

constexpr uint32_t OLED_MENU_MS = 80;
constexpr uint32_t OLED_LIVE_MS = 100;

constexpr uint32_t STATUS_MS = 200;

// ============================================================================
// 17. SERIAL AND TELEMETRY
// ============================================================================

constexpr uint32_t SERIAL_BAUD = 460800;

// Telemetry tetap 200 Hz,
// terpisah dari frekuensi kontrol.

constexpr uint32_t TELEM_US = 5000;

constexpr uint32_t PERF_MS = 1000;

constexpr int TELEM_QUEUE_LEN = 256;
constexpr int TELEM_DRAIN = 32;

constexpr int CMD_QUEUE_LEN = 8;

// ============================================================================
// 18. CALIBRATION AND NVS
// ============================================================================

// Format penyimpanan dipertahankan.

constexpr int CAL_STEPS = 8;

constexpr uint32_t CAL_MAGIC = 0x50454E44u;

constexpr uint32_t CAL_VERSION_V1 = 1u;
constexpr uint32_t CAL_VERSION = 2u;

constexpr uint32_t PAR_MAGIC = 0x50415231u;
constexpr uint32_t PAR_VERSION = 4u;

constexpr uint32_t SPAN_MAGIC = 0x5350414Eu;
constexpr uint32_t SPAN_VERSION = 1u;

// ============================================================================
// 19. PIN CONFIGURATION
// ============================================================================

// BTS7960.

constexpr int RPWM = 25;
constexpr int LPWM = 26;
constexpr int EN = 23;

constexpr int R_IS = 32;
constexpr int L_IS = 33;

// Potensiometer sudut.

constexpr int ANGLE_PIN = 34;

// Hardware quadrature encoder.

constexpr int ENC_A = 18;
constexpr int ENC_B = 19;

// OLED I2C.

constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;

// Push button aktif LOW.

constexpr int BTN_START = 13;
constexpr int BTN_STOP = 14;

// Track otomatis berdasarkan deteksi macet
// tetap dinonaktifkan.

constexpr bool ALLOW_STALL_TRACK = false;

// Limit switch belum dipasang.

constexpr int LIMIT_L = -1;
constexpr int LIMIT_R = -1;

// ============================================================================
// 20. CONFIGURATION VALIDATION
// ============================================================================

static_assert(
    CPU_FREQ_MHZ == 240,
    "CPU frequency invalid"
);

static_assert(
    CONTROL_CORE != MONITOR_CORE,
    "Control and monitor core must be different"
);

static_assert(
    SAMPLE_MS >= 1 && SAMPLE_MS <= 5,
    "Control sampling invalid"
);

static_assert(
    CONTROL_TIMER_ALARM > 0,
    "Control timer alarm invalid"
);

static_assert(
    CONTROL_DEADLINE_US <= SAMPLE_US,
    "Control deadline invalid"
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
    "ADC DMA frame too small"
);

static_assert(
    ADC_SAMPLE_HZ >= CONTROL_HZ * ADC_SAMPLES,
    "ADC sample rate too low"
);

static_assert(
    ADC_DMA_POOL_BYTES > 0 &&
    ADC_DMA_MAX_FRAMES > 0,
    "ADC DMA configuration invalid"
);

static_assert(
    MOTOR_SIGN == 1 || MOTOR_SIGN == -1,
    "MOTOR_SIGN invalid"
);

static_assert(
    PWM_HW_LIMIT == 2047 &&
    PWM_LIMIT == 1023,
    "PWM scale invalid"
);

static_assert(
    PWM_MIN >= 0 &&
    PWM_MAX >= PWM_MIN &&
    PWM_MAX <= PWM_LIMIT,
    "PWM range invalid"
);

static_assert(
    PWM_DEADBAND >= 0 &&
    PWM_DEADBAND < PWM_MIN,
    "PWM deadband invalid"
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
    DEF_SW_LIMIT_PCT <= BALANCE_LIMIT_PCT &&
    SW_CAPTURE_POS < DEF_SW_LIMIT_PCT,
    "Swing limit invalid"
);
