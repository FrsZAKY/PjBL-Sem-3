
#pragma once

#include <Arduino.h>
#include <stdint.h>

// ============================================================================
// IP570 V9.1 - OPTIMIZED ORIGINAL LOGIC
//
// Control Algorithm : Original V8
// Hardware          : V9 Optimized
//
// ESP32-WROOM-32E
// Dual Core 240 MHz
// Hardware GPTimer
// ADC Continuous DMA
// Hardware PCNT
// PWM 11-bit 20 kHz
//
// Tidak mengubah karakteristik algoritma V8
// tanpa pengujian terlebih dahulu.
// ============================================================================


// ============================================================================
// 01. ESP32 CPU AND TASK CONFIGURATION
// ============================================================================

constexpr uint32_t CPU_FREQ_MHZ = 240;

constexpr int CONTROL_CORE = 1;
constexpr int MONITOR_CORE = 0;

constexpr int CONTROL_PRIORITY = 4;
constexpr int MONITOR_PRIORITY = 1;

constexpr uint32_t CONTROL_STACK_SIZE = 8192;
constexpr uint32_t MONITOR_STACK_SIZE = 8192;


// ============================================================================
// 02. CONTROL SAMPLING AND HARDWARE TIMER
// ============================================================================

// Validasi awal menggunakan 5 ms (200 Hz),
// sama dengan algoritma V8.
//
// Setelah hardware tervalidasi,
// ubah menjadi 2 ms untuk 500 Hz.

constexpr uint32_t SAMPLE_MS = 5;

constexpr uint32_t SAMPLE_US =
    SAMPLE_MS * 1000u;

constexpr uint32_t CONTROL_HZ =
    1000000u / SAMPLE_US;

// GPTimer resolution = 1 MHz.

constexpr uint32_t CONTROL_TIMER_HZ =
    1000000u;

constexpr uint64_t CONTROL_TIMER_ALARM =
    uint64_t(CONTROL_TIMER_HZ) *
    SAMPLE_US / 1000000u;

// Batas dt asli V8.

constexpr float DT_MIN = 0.001f;
constexpr float DT_MAX = 0.020f;

// Hardware deadline tetap mengikuti
// periode kontrol yang sebenarnya.

constexpr uint32_t CONTROL_DEADLINE_US =
    SAMPLE_US;

constexpr uint32_t CONTROL_WAKE_TIMEOUT_MS =
    SAMPLE_MS * 2u;

constexpr uint32_t TIMING_READY_MS = 100;


// ============================================================================
// 03. CASCADE PID - ORIGINAL V8
// ============================================================================

// INNER LOOP:
// Sudut pendulum -> PWM motor.

constexpr float DEF_KP = 210.0f;
constexpr float DEF_KI = 0.0f;
constexpr float DEF_KD = 5.0f;

// OUTER LOOP:
// Posisi cart -> target sudut pendulum.

constexpr float DEF_POS_KP = 0.050f;
constexpr float DEF_POS_KD = 0.025f;
constexpr float DEF_POS_KI = 0.012f;

constexpr float DEF_POS_MAX_TILT = 4.5f;
constexpr float DEF_POS_TILT_RATE = 25.0f;

// Tambahan redaman ketika cart
// bergerak dengan kecepatan tinggi.

constexpr float POS_KD_BOOST = 0.08f;
constexpr float POS_KD_BOOST_DB = 60.0f;

// Integral anti-windup.

constexpr float INTEGRAL_LIMIT = 50.0f;


// ============================================================================
// 04. AUTOMATIC TRIM - ORIGINAL V8
// ============================================================================

// Koreksi otomatis terhadap offset
// sudut dan perpindahan cart.

constexpr float TRIM_MAX = 8.0f;

// Observer acceleration.

constexpr float TRIM_OBS_LPF_HZ = 1.0f;

constexpr float TRIM_OBS_ADAPT_HZ = 0.15f;
constexpr float TRIM_OBS_SLOW_HZ = 0.03f;

constexpr uint32_t TRIM_FAST_MS = 2500;

// Trim hanya belajar saat sistem
// berada pada kondisi yang sesuai.

constexpr float TRIM_QUIET_VEL = 100.0f;
constexpr float TRIM_QUIET_DPS = 100.0f;
constexpr float TRIM_QUIET_POS = 50.0f;

constexpr uint32_t TRIM_GOOD_MS = 1000;

constexpr float TRIM_INT_POS = 25.0f;
constexpr float TRIM_INT_VEL = 40.0f;


// ============================================================================
// 05. CONTINUOUS FRICTION COMPENSATION - ORIGINAL V8
// ============================================================================

// Rumus asli:
//
// out = u + FRIC * tanh(LPF(u) / FRICW)
//
// Tidak menggunakan lompatan minimum
// PWM 250 karena dapat menimbulkan
// osilasi di sekitar sudut nol.

constexpr float DEF_FRIC_PWM = 200.0f;

constexpr float DEF_FRIC_WIDTH = 50.0f;

constexpr float DEF_FRIC_HZ = 15.0f;


// ============================================================================
// 06. SENSOR FILTER - ORIGINAL V8
// ============================================================================

// Filter berbasis frekuensi (Hz),
// bukan koefisien tetap per sampel.

constexpr float DEF_ANGLE_HZ = 30.0f;

constexpr float DEF_OMEGA_HZ = 15.0f;

constexpr float DEF_VEL_HZ = 8.0f;


// ============================================================================
// 07. AUTOMATIC TRACK MEASUREMENT
// ============================================================================

// Automatic track masih tersedia
// dalam kode, tetapi penggunaan
// stall-based tracking dinonaktifkan.
//
// Gunakan TRACK MANUAL untuk
// menghindari benturan fisik.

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

// Panjang lintasan 55.5 cm.

constexpr float TRACK_MM = 555.0f;


// ============================================================================
// 08. ENERGY-BASED SWING UP - ORIGINAL V8
// ============================================================================

// Energi:
//
// E = cos(theta) + L * omega^2 / (2*g)
//
// Tegak diam      : E = +1
// Tergantung diam : E = -1

constexpr float DEF_SW_KE = 350.0f;

constexpr float DEF_SW_EREF = 0.985f;

// Cart centering.

constexpr float DEF_SW_KX = 4.0f;
constexpr float DEF_SW_KV = 0.2f;

// Motor output.

constexpr float DEF_SW_PWM_MAX = 650.0f;

constexpr float DEF_SW_PUMP_MIN = 130.0f;

constexpr float DEF_SW_KICK_PWM = 450.0f;

// Capture menuju PID Balance.

constexpr float DEF_SW_CAP_DEG = 14.0f;

constexpr float DEF_SW_CAP_DPS = 90.0f;

constexpr float DEF_SW_CAP_KD = 15.0f;

constexpr uint32_t SW_CAP_BLEND_MS = 600;

constexpr uint32_t SW_RETRY_WINDOW_MS = 2000;

// Catching compensation.

constexpr uint32_t SW_CATCH_MS = 2500;

constexpr float SW_CATCH_TILT = 8.0f;

constexpr float SW_CATCH_RATE = 60.0f;

// Proteksi lintasan Swing.

constexpr float DEF_SW_SOFT_PCT = 50.0f;

constexpr float DEF_SW_LIMIT_PCT = 75.0f;

// Panjang efektif pendulum.
//
// Batang seragam:
// 2/3 x 0.38 m = 0.2533 m.

constexpr float DEF_SW_L = 0.2533f;

constexpr float SW_CAPTURE_POS = 30.0f;

constexpr float SW_CAPTURE_VEL = 80.0f;

// Batas waktu kehilangan pembacaan sudut.

constexpr uint32_t SW_NOANGLE_MS = 20000;


// ============================================================================
// 09. SWING RECOVERY - ORIGINAL V8
// ============================================================================

// Jika gagal menangkap pendulum:
//
// 1. Rem cart.
// 2. Kembali menuju tengah.
// 3. Ayunkan kembali.
//
// Percobaan ulang mengikuti logika V8.
// Tidak diberikan batas retry atau
// timeout keseluruhan Swing yang baru.
//
// STOP dan proteksi hardware tetap aktif.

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

// Parameter asli V8 dipertahankan.
// Penggunaan mengikuti algoritma aslinya.

constexpr float SW_START_MIN_DEG = 120.0f;

constexpr float SW_START_MAX_E = -0.5f;

constexpr float GRAVITY = 9.81f;


// ============================================================================
// 10. PRBS SYSTEM IDENTIFICATION
// ============================================================================

// Default OFF.
//
// Digunakan untuk Black Box
// System Identification setelah
// Balance berhasil divalidasi.

constexpr float DEF_EXC_PWM = 0.0f;

constexpr uint32_t EXC_BIT_MS = 20;


// ============================================================================
// 11. MOTOR PWM - V9 HARDWARE OPTIMIZED
// ============================================================================

// Hardware LEDC menggunakan 11-bit.
// Skala perhitungan algoritma
// tetap mengikuti V8 (0-1023).

constexpr int PWM_FREQ = 20000;

constexpr int PWM_BITS = 11;

// Hardware range 0-2047.

constexpr int PWM_HW_LIMIT =
    (1 << PWM_BITS) - 1;

// Logical control range 0-1023.

constexpr int PWM_LIMIT = 1023;

constexpr int PWM_MAX = PWM_LIMIT;

// Tidak menggunakan minimum PWM paksa.

constexpr int PWM_MIN = 0;

constexpr float PWM_DEADBAND = 0.0f;

// Konversi skala kontrol ke hardware.

constexpr float PWM_HW_SCALE =
    float(PWM_HW_LIMIT) /
    float(PWM_LIMIT);

// Polaritas motor mengikuti
// hasil pengujian sebelumnya.

constexpr int MOTOR_SIGN = -1;

// STOP/fault: rem aktif 300 ms,
// kemudian motor coast.

constexpr uint32_t BRAKE_MS = 300;


// ============================================================================
// 12. HOMING TO CENTER
// ============================================================================

// Parameter kecepatan homing asli V8.
//
// Referensi kanan tetap dipertahankan
// sebagai fitur workflow terbaru.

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

// Proteksi tambahan ketika homing
// dimulai dari ujung kanan.

constexpr float HOME_RIGHT_OVERRUN_PCT = 0.5f;


// ============================================================================
// 13. START AND SAFETY PROTECTION - ORIGINAL V8
// ============================================================================

constexpr float START_ANGLE = 4.0f;

constexpr float ANGLE_LIMIT = 40.0f;

// Margin 10% dari total lintasan
// pada masing-masing ujung.

constexpr float EDGE_MARGIN = 0.10f;

constexpr float BALANCE_LIMIT_PCT =
    100.0f * (1.0f - 2.0f * EDGE_MARGIN);

// Prediksi jarak pengereman.

constexpr float EDGE_STOP_S = 0.07f;

constexpr float EDGE_PRED_EXTRA_PCT = 16.0f;

constexpr float EDGE_HARD_PCT = 96.0f;

// Syarat mulai Balance.

constexpr float START_POS_PCT = 20.0f;

constexpr float START_OMEGA = 45.0f;

constexpr float START_VEL_PCT = 8.0f;

constexpr float MAX_POS_OVERRUN_PCT = 4.0f;

constexpr uint32_t START_STABLE_MS = 150;

// Deteksi motor macet.
//
// Nilai 250 di bawah ini adalah
// ambang pemeriksaan stall,
// BUKAN minimum PWM motor.

constexpr int BALANCE_STALL_PWM = 250;

constexpr uint32_t BALANCE_STALL_MS = 400;

constexpr int BALANCE_PROGRESS_COUNTS = 3;


// ============================================================================
// 14. ADC CONTINUOUS DMA - V9 HARDWARE OPTIMIZED
// ============================================================================

// ADC1 GPIO34.
// Target hardware sampling 32 kHz.

constexpr int ADC_BITS = 12;

constexpr uint32_t ADC_SAMPLE_HZ = 32000;

// Trimmed mean asli V8:
// 16 sampel, buang 4 terbawah
// dan 4 teratas.

constexpr int ADC_SAMPLES = 16;

constexpr int ADC_TRIM = 4;

// DMA frame configuration.

constexpr int ADC_DMA_FRAME_SAMPLES = 16;

constexpr uint32_t ADC_DMA_POOL_BYTES = 2048;

// Diperbesar agar cukup untuk
// pembacaan awal kontrol 200 Hz.
//
// Pada 32 kHz:
// 5 ms menghasilkan sekitar 160 sampel,
// atau 10 frame berisi 16 sampel.

constexpr int ADC_DMA_MAX_FRAMES = 24;

// Umur maksimum data ADC
// berdasarkan timestamp akuisisi.

constexpr uint32_t ADC_MAX_AGE_US = 2000;


// ============================================================================
// 15. ANGLE CALIBRATION AND ESTIMATOR - ORIGINAL V8
// ============================================================================

// ADC clipping dan sektor buta.

constexpr int ADC_MIN = 60;

constexpr int ADC_MAX = 4035;

// Validasi titik kalibrasi.

constexpr int ADC_MIN_30_DELTA = 50;

constexpr int ADC_MIN_60_DELTA = 30;

constexpr int ADC_MAX_30_DELTA = 1000;

// Validasi slope ADC terhadap sudut.

constexpr float MAP_SLOPE_MIN = 2.0f;

constexpr float MAP_SLOPE_MAX = 25.0f;

// Angle estimator.

// Nilai berikut mengikuti V8 pada 200 Hz.
// Perlu divalidasi kembali saat 500 Hz.

constexpr float EST_JUMP_DEG = 15.0f;

constexpr int EST_MISS_LIMIT = 3;

constexpr int EST_ACQ_N = 3;

constexpr float EST_ACQ_STEP_DEG = 8.0f;

constexpr float EST_REACQ_EDGE_DEG = 35.0f;

// Konversi degree ke radian.

constexpr float DEG2RAD = 0.0174532925f;


// ============================================================================
// 16. BUTTON AND OLED
// ============================================================================

constexpr uint32_t DEBOUNCE_MS = 30;

constexpr uint32_t OLED_MENU_MS = 80;

constexpr uint32_t OLED_LIVE_MS = 100;

constexpr uint32_t STATUS_MS = 200;


// ============================================================================
// 17. SERIAL AND PERFORMANCE MONITORING
// ============================================================================

constexpr uint32_t SERIAL_BAUD = 460800;

// Telemetri target 200 Hz.

constexpr uint32_t TELEM_US = 5000;

constexpr int TELEM_QUEUE_LEN = 256;

constexpr int TELEM_DRAIN = 32;

constexpr int CMD_QUEUE_LEN = 8;

// Hardware performance diagnostics.

constexpr uint32_t PERF_MS = 1000;


// ============================================================================
// 18. NVS STORAGE - ORIGINAL FORMAT
// ============================================================================

// Format data tidak diubah,
// agar kalibrasi dan parameter
// sebelumnya tetap kompatibel.

constexpr int CAL_STEPS = 8;

constexpr uint32_t CAL_MAGIC =
    0x50454E44u;

constexpr uint32_t CAL_VERSION_V1 = 1u;

constexpr uint32_t CAL_VERSION = 2u;

constexpr uint32_t PAR_MAGIC =
    0x50415231u;

constexpr uint32_t PAR_VERSION = 4u;

constexpr uint32_t SPAN_MAGIC =
    0x5350414Eu;

constexpr uint32_t SPAN_VERSION = 1u;


// ============================================================================
// 19. PCB PIN CONFIGURATION - UNCHANGED
// ============================================================================

// BTS7960 MOTOR DRIVER.

constexpr int RPWM = 25;

constexpr int LPWM = 26;

constexpr int EN = 23;

// Current sense - belum digunakan.

constexpr int R_IS = 32;

constexpr int L_IS = 33;

// Potentiometer.

constexpr int ANGLE_PIN = 34;

// Hardware quadrature encoder.

constexpr int ENC_A = 18;

constexpr int ENC_B = 19;

// OLED I2C.

constexpr int SDA_PIN = 21;

constexpr int SCL_PIN = 22;

// Push button - active LOW.

constexpr int BTN_START = 13;

constexpr int BTN_STOP = 14;

// Limit switch belum terpasang.

constexpr int LIMIT_L = -1;

constexpr int LIMIT_R = -1;


// ============================================================================
// 20. COMPILE-TIME VALIDATION
// ============================================================================

static_assert(
    MOTOR_SIGN == 1 ||
    MOTOR_SIGN == -1,
    "MOTOR_SIGN invalid"
);

static_assert(
    PWM_LIMIT > 0 &&
    PWM_LIMIT <= PWM_HW_LIMIT,
    "PWM control range invalid"
);

static_assert(
    PWM_HW_LIMIT ==
    (1 << PWM_BITS) - 1,
    "PWM hardware range invalid"
);

static_assert(
    PWM_MIN == 0,
    "V8 logic requires no forced minimum PWM"
);

static_assert(
    PWM_MAX <= PWM_LIMIT,
    "PWM maximum invalid"
);

static_assert(
    ADC_SAMPLES > 2 * ADC_TRIM,
    "ADC trim invalid"
);

static_assert(
    ADC_BITS == 12,
    "ADC resolution invalid"
);

static_assert(
    ADC_DMA_FRAME_SAMPLES > 0,
    "ADC DMA frame invalid"
);

static_assert(
    ADC_DMA_MAX_FRAMES > 0,
    "ADC DMA drain invalid"
);

static_assert(
    SAMPLE_MS > 0 &&
    SAMPLE_US > 0,
    "Control period invalid"
);

static_assert(
    CONTROL_TIMER_ALARM > 0,
    "GPTimer alarm invalid"
);

static_assert(
    CONTROL_CORE != MONITOR_CORE,
    "Dual core configuration invalid"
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
