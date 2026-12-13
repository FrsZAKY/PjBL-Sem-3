
#include "motor.h"
#include "config.h"
#include "utils.h"

#include <esp_adc/adc_continuous.h>
#include <esp_timer.h>
#include <esp_attr.h>
#include <soc/soc_caps.h>

#include <math.h>
#include <string.h>

// ============================================================================
// IP570 V9 HARDWARE OPTIMIZED
// MOTOR + ADC CONTINUOUS DMA + HARDWARE PCNT
// ============================================================================

// ============================================================================
// 01. HARDWARE HANDLES
// ============================================================================

pcnt_unit_handle_t encoder = nullptr;

static adc_continuous_handle_t adcHandle = nullptr;

static adc_channel_t angleChannel;

static bool adcStarted = false;

static MotorOutput motorOutput = {};

// ============================================================================
// 02. ADC DMA CONFIGURATION
// ============================================================================

static constexpr uint32_t ADC_FRAME_BYTES =
    ADC_DMA_FRAME_SAMPLES *
    SOC_ADC_DIGI_RESULT_BYTES;

static_assert(
    ADC_FRAME_BYTES %
    SOC_ADC_DIGI_DATA_BYTES_PER_CONV == 0,
    "ADC frame alignment invalid"
);

static_assert(
    ADC_DMA_POOL_BYTES >= ADC_FRAME_BYTES * 2,
    "ADC DMA pool too small"
);

static_assert(
    ADC_SAMPLE_HZ >= SOC_ADC_SAMPLE_FREQ_THRES_LOW &&
    ADC_SAMPLE_HZ <= SOC_ADC_SAMPLE_FREQ_THRES_HIGH,
    "ADC sampling frequency invalid"
);

static_assert(
    PWM_MIN >= 0 &&
    PWM_MAX >= PWM_MIN &&
    PWM_MAX <= PWM_LIMIT,
    "PWM range invalid"
);

// Buffer dibaca oleh task kontrol Core 1.

alignas(4) static uint8_t adcFrame[ADC_FRAME_BYTES];

// ============================================================================
// 03. ADC INTERRUPT STATISTICS
// ============================================================================

// Melindungi data yang dibagikan antara ISR dan task.

static portMUX_TYPE adcMux =
    portMUX_INITIALIZER_UNLOCKED;

static volatile uint32_t adcFrameSequence = 0;

static volatile uint32_t adcFrameTimestampUs = 0;

static volatile uint32_t adcOverflowCounter = 0;

// Statistik milik task kontrol.

static uint32_t adcTotalSamples = 0;

static uint32_t adcReadErrors = 0;

static uint32_t adcOverflowBaseline = 0;

struct AdcEventSnapshot {

  uint32_t sequence;

  uint32_t timestampUs;

  uint32_t overflowCount;
};

// ============================================================================
// 04. ADC DMA INTERRUPT CALLBACKS
// ============================================================================

// ISR hanya merekam timestamp dan counter.
// Tidak melakukan sorting, filtering, Serial,
// OLED, PID, maupun operasi blocking.

static bool IRAM_ATTR onADCFrame(
    adc_continuous_handle_t handle,
    const adc_continuous_evt_data_t *edata,
    void *userData
) {

  (void)handle;
  (void)edata;
  (void)userData;

  uint32_t timestamp =
      uint32_t(esp_timer_get_time());

  portENTER_CRITICAL_ISR(&adcMux);

  adcFrameSequence = adcFrameSequence + 1u;

  adcFrameTimestampUs = timestamp;

  portEXIT_CRITICAL_ISR(&adcMux);

  return false;
}

static bool IRAM_ATTR onADCOverflow(
    adc_continuous_handle_t handle,
    const adc_continuous_evt_data_t *edata,
    void *userData
) {

  (void)handle;
  (void)edata;
  (void)userData;

  portENTER_CRITICAL_ISR(&adcMux);

  adcOverflowCounter = adcOverflowCounter + 1u;

  portEXIT_CRITICAL_ISR(&adcMux);

  return false;
}

// ============================================================================
// 05. ADC EVENT SNAPSHOT
// ============================================================================

static AdcEventSnapshot getADCEvents() {

  AdcEventSnapshot snapshot = {};

  portENTER_CRITICAL(&adcMux);

  snapshot.sequence =
      adcFrameSequence;

  snapshot.timestampUs =
      adcFrameTimestampUs;

  snapshot.overflowCount =
      adcOverflowCounter;

  portEXIT_CRITICAL(&adcMux);

  return snapshot;
}

// ============================================================================
// 06. MOTOR OUTPUT - COAST
// ============================================================================

void motorCoast() {

  // Disable driver terlebih dahulu.

  digitalWrite(EN, LOW);

  // Kedua jalur PWM dikosongkan.

  bool okR = ledcWrite(RPWM, 0);

  bool okL = ledcWrite(LPWM, 0);

  motorOutput = {};

  motorOutput.valid = okR && okL;

  motorOutput.enabled = false;

  motorOutput.braking = false;
}

// ============================================================================
// 07. MOTOR OUTPUT - 11 BIT LEDC
// ============================================================================

bool motorDrive(float command) {

  // Perintah NaN atau Infinity tidak boleh
  // diteruskan ke hardware.

  if (!isfinite(command)) {

    motorCoast();

    motorOutput.valid = false;

    return false;
  }

  // --------------------------------------------------------------------------
  // FINAL OUTPUT LIMIT
  // --------------------------------------------------------------------------
  //
  // Driver tidak memaksakan PWM_MIN.
  //
  // Minimum PWM akan diterapkan oleh controller
  // sebelum proteksi akhir dan soft limit.
  //
  // Driver hanya menjamin batas maksimum.
  // --------------------------------------------------------------------------

  float limited = fclamp(
      command,
      -float(PWM_MAX),
      float(PWM_MAX)
  );

  // Konversi langsung float kontrol
  // ke integer hardware 11-bit.

  int logicalPWM = int(
      lroundf(limited * PWM_HW_SCALE)
  );

  logicalPWM = iclamp(
      logicalPWM,
      -PWM_HW_LIMIT,
      PWM_HW_LIMIT
  );

  // Sesuaikan polaritas fisik motor.

  int hardwarePWM =
      logicalPWM * MOTOR_SIGN;

  bool ok = false;

  // --------------------------------------------------------------------------
  // ROTATION DIRECTION
  // --------------------------------------------------------------------------

  if (hardwarePWM > 0) {

    // Kosongkan sisi lawan terlebih dahulu.

    ok =
        ledcWrite(LPWM, 0) &&
        ledcWrite(RPWM, hardwarePWM);

  } else if (hardwarePWM < 0) {

    ok =
        ledcWrite(RPWM, 0) &&
        ledcWrite(LPWM, -hardwarePWM);

  } else {

    // PWM 0 ketika driver aktif = brake.

    bool okR = ledcWrite(RPWM, 0);

    bool okL = ledcWrite(LPWM, 0);

    ok = okR && okL;
  }

  // --------------------------------------------------------------------------
  // OUTPUT VALIDATION
  // --------------------------------------------------------------------------

  if (!ok) {

    motorCoast();

    motorOutput.valid = false;

    return false;
  }

  digitalWrite(EN, HIGH);

  // --------------------------------------------------------------------------
  // MOTOR OUTPUT DIAGNOSTICS
  // --------------------------------------------------------------------------

  motorOutput.command = command;

  motorOutput.applied =
      float(logicalPWM) / PWM_HW_SCALE;

  motorOutput.hardware = hardwarePWM;

  motorOutput.dutyPct =
      fabsf(float(hardwarePWM)) *
      100.0f / float(PWM_HW_LIMIT);

  motorOutput.enabled = true;

  motorOutput.braking =
      hardwarePWM == 0;

  motorOutput.valid = true;

  return true;
}

// ============================================================================
// 08. MOTOR DIAGNOSTIC INTERFACE
// ============================================================================

MotorOutput getMotorOutput() {

  return motorOutput;
}

// ============================================================================
// 09. ADC CONTINUOUS INITIALIZATION
// ============================================================================

bool setupADC() {

  if (adcHandle != nullptr)
    return true;

  adc_unit_t adcUnit;

  esp_err_t err;

  // --------------------------------------------------------------------------
  // GPIO TO ADC CHANNEL
  // --------------------------------------------------------------------------

  err = adc_continuous_io_to_channel(
      ANGLE_PIN,
      &adcUnit,
      &angleChannel
  );

  if (err != ESP_OK) {

    ++adcReadErrors;

    return false;
  }

  // ESP32 klasik menggunakan ADC1
  // untuk konfigurasi DMA ini.

  if (adcUnit != ADC_UNIT_1) {

    ++adcReadErrors;

    return false;
  }

  // --------------------------------------------------------------------------
  // DMA DRIVER CONFIGURATION
  // --------------------------------------------------------------------------

  adc_continuous_handle_cfg_t handleConfig = {};

  handleConfig.max_store_buf_size =
      ADC_DMA_POOL_BYTES;

  handleConfig.conv_frame_size =
      ADC_FRAME_BYTES;

  // Jangan sembunyikan overflow dengan
  // membuang data lama secara otomatis.

  handleConfig.flags.flush_pool = false;

  err = adc_continuous_new_handle(
      &handleConfig,
      &adcHandle
  );

  if (err != ESP_OK) {

    adcHandle = nullptr;

    ++adcReadErrors;

    return false;
  }

  // --------------------------------------------------------------------------
  // ADC PATTERN
  // --------------------------------------------------------------------------

  adc_digi_pattern_config_t pattern = {};

  pattern.atten = ADC_ATTEN_DB_12;

  pattern.channel =
      uint8_t(angleChannel);

  pattern.unit = ADC_UNIT_1;

  pattern.bit_width = ADC_BITS;

  // --------------------------------------------------------------------------
  // ADC DIGITAL CONTROLLER
  // --------------------------------------------------------------------------

  adc_continuous_config_t config = {};

  config.sample_freq_hz =
      ADC_SAMPLE_HZ;

  config.conv_mode =
      ADC_CONV_SINGLE_UNIT_1;

  // Format ADC DMA untuk ESP32 klasik.

  config.format =
      ADC_DIGI_OUTPUT_FORMAT_TYPE1;

  config.pattern_num = 1;

  config.adc_pattern = &pattern;

  err = adc_continuous_config(
      adcHandle,
      &config
  );

  if (err != ESP_OK) {

    adc_continuous_deinit(adcHandle);

    adcHandle = nullptr;

    ++adcReadErrors;

    return false;
  }

  // --------------------------------------------------------------------------
  // ADC INTERRUPT CALLBACKS
  // --------------------------------------------------------------------------

  adc_continuous_evt_cbs_t callbacks = {};

  callbacks.on_conv_done =
      onADCFrame;

  callbacks.on_pool_ovf =
      onADCOverflow;

  err = adc_continuous_register_event_callbacks(
      adcHandle,
      &callbacks,
      nullptr
  );

  if (err != ESP_OK) {

    adc_continuous_deinit(adcHandle);

    adcHandle = nullptr;

    ++adcReadErrors;

    return false;
  }

  return true;
}

// ============================================================================
// 10. START ADC DMA
// ============================================================================

bool startADC() {

  if (adcHandle == nullptr)
    return false;

  if (adcStarted)
    return true;

  // Buang data lama sebelum memulai akuisisi.

  if (adc_continuous_flush_pool(adcHandle) != ESP_OK) {

    ++adcReadErrors;

    return false;
  }

  portENTER_CRITICAL(&adcMux);

  adcFrameSequence = 0;

  adcFrameTimestampUs = 0;

  adcOverflowBaseline =
      adcOverflowCounter;

  portEXIT_CRITICAL(&adcMux);

  esp_err_t err =
      adc_continuous_start(adcHandle);

  if (err != ESP_OK) {

    ++adcReadErrors;

    adcStarted = false;

    return false;
  }

  adcStarted = true;

  return true;
}

// ============================================================================
// 11. STOP ADC DMA
// ============================================================================

bool stopADC() {

  if (adcHandle == nullptr)
    return false;

  if (!adcStarted)
    return true;

  // Tidak boleh menghentikan ADC saat
  // driver motor masih aktif.

  if (motorOutput.enabled)
    return false;

  esp_err_t err =
      adc_continuous_stop(adcHandle);

  if (err != ESP_OK) {

    ++adcReadErrors;

    return false;
  }

  adcStarted = false;

  return true;
}

// ============================================================================
// 12. ADC DRIVER STATUS
// ============================================================================

bool adcRunning() {

  return
      adcHandle != nullptr &&
      adcStarted;
}

// ============================================================================
// 13. ADC BUFFER RESET
// ============================================================================

bool resetADCBuffer() {

  if (adcHandle == nullptr)
    return false;

  // Reset hanya ketika motor benar-benar OFF.

  if (motorOutput.enabled)
    return false;

  bool wasRunning = adcStarted;

  if (wasRunning) {

    if (!stopADC())
      return false;
  }

  // ESP-IDF mengharuskan driver berhenti
  // sebelum internal pool dikosongkan.

  if (adc_continuous_flush_pool(adcHandle) != ESP_OK) {

    ++adcReadErrors;

    return false;
  }

  portENTER_CRITICAL(&adcMux);

  adcFrameSequence = 0;

  adcFrameTimestampUs = 0;

  adcOverflowBaseline =
      adcOverflowCounter;

  portEXIT_CRITICAL(&adcMux);

  if (wasRunning)
    return startADC();

  return true;
}

// ============================================================================
// 14. ADC TRIMMED MEAN
// ============================================================================

static int filterADC(int *values) {

  // Insertion sort untuk array kecil.
  // Tidak menggunakan dynamic allocation.

  for (int i = 1; i < ADC_SAMPLES; ++i) {

    int value = values[i];

    int j = i;

    while (
        j > 0 &&
        values[j - 1] > value
    ) {

      values[j] = values[j - 1];

      --j;
    }

    values[j] = value;
  }

  int sum = 0;

  // Buang nilai ekstrem bawah dan atas.

  for (
      int i = ADC_TRIM;
      i < ADC_SAMPLES - ADC_TRIM;
      ++i
  ) {

    sum += values[i];
  }

  constexpr int validSamples =
      ADC_SAMPLES - 2 * ADC_TRIM;

  return
      (sum + validSamples / 2) /
      validSamples;
}

// ============================================================================
// 15. ADC DMA NON-BLOCKING ACQUISITION
// ============================================================================

AdcReading readADCContinuous() {

  AdcReading result = {};

  result.ageUs = UINT32_MAX;

  result.totalSamples =
      adcTotalSamples;

  result.readErrors =
      adcReadErrors;

  AdcEventSnapshot before =
      getADCEvents();

  result.overflowCount =
      before.overflowCount;

  result.overflow =
      before.overflowCount !=
      adcOverflowBaseline;

  if (!adcRunning())
    return result;

  // Overflow tidak boleh dianggap data valid.
  // Driver perlu di-reset dalam keadaan motor OFF.

  if (result.overflow)
    return result;

  // --------------------------------------------------------------------------
  // LOCAL SAMPLE WINDOW
  // --------------------------------------------------------------------------

  int values[ADC_SAMPLES];

  uint32_t received = 0;

  int writeIndex = 0;

  bool drained = false;

  bool readFailed = false;

  // --------------------------------------------------------------------------
  // DRAIN DMA POOL
  // --------------------------------------------------------------------------
  //
  // Timeout 0 = non-blocking.
  //
  // Ambil seluruh frame yang tersedia,
  // dengan jumlah iterasi yang dibatasi.
  //
  // Simpan hanya 16 sampel paling akhir.
  // --------------------------------------------------------------------------

  for (
      int frame = 0;
      frame < ADC_DMA_MAX_FRAMES;
      ++frame
  ) {

    uint32_t bytesRead = 0;

    esp_err_t err =
        adc_continuous_read(
            adcHandle,
            adcFrame,
            sizeof(adcFrame),
            &bytesRead,
            0
        );

    // Buffer sudah kosong.

    if (err == ESP_ERR_TIMEOUT) {

      drained = true;

      break;
    }

    if (err != ESP_OK) {

      ++adcReadErrors;

      readFailed = true;

      break;
    }

    // Validasi ukuran data.

    if (
        bytesRead == 0 ||
        bytesRead > sizeof(adcFrame) ||
        bytesRead %
        SOC_ADC_DIGI_RESULT_BYTES != 0
    ) {

      ++adcReadErrors;

      readFailed = true;

      break;
    }

    // ------------------------------------------------------------------------
    // PARSE ADC DATA
    // ------------------------------------------------------------------------

    for (
        uint32_t offset = 0;
        offset < bytesRead;
        offset += SOC_ADC_DIGI_RESULT_BYTES
    ) {

      adc_digi_output_data_t raw = {};

      memcpy(
          &raw,
          adcFrame + offset,
          SOC_ADC_DIGI_RESULT_BYTES
      );

      uint32_t channel =
          raw.type1.channel;

      int value =
          int(raw.type1.data);

      // Pastikan data berasal dari channel
      // potensiometer yang digunakan.

      if (
          channel != uint32_t(angleChannel) ||
          value < 0 ||
          value >= (1 << ADC_BITS)
      ) {

        ++adcReadErrors;

        readFailed = true;

        continue;
      }

      values[writeIndex] = value;

      ++writeIndex;

      if (writeIndex >= ADC_SAMPLES)
        writeIndex = 0;

      ++received;

      ++adcTotalSamples;
    }
  }

  // --------------------------------------------------------------------------
  // CHECK DMA EVENT STATUS
  // --------------------------------------------------------------------------

  AdcEventSnapshot after =
      getADCEvents();

  result.totalSamples =
      adcTotalSamples;

  result.readErrors =
      adcReadErrors;

  result.overflowCount =
      after.overflowCount;

  result.overflow =
      after.overflowCount !=
      adcOverflowBaseline;

  result.sampleCount =
      received >= uint32_t(ADC_SAMPLES) ?
      uint32_t(ADC_SAMPLES) :
      received;

  // --------------------------------------------------------------------------
  // VALIDATE FRESH ADC WINDOW
  // --------------------------------------------------------------------------

  if (
      readFailed ||
      result.overflow ||
      !drained ||
      received < uint32_t(ADC_SAMPLES) ||
      before.sequence == 0
  ) {

    return result;
  }

  // Gunakan timestamp frame yang sudah tersedia
  // sebelum pembacaan sebagai estimasi konservatif.
  //
  // Jangan memakai timestamp saat selesai membaca,
  // karena data di buffer bisa lebih tua.

  result.timestampUs =
      before.timestampUs;

  uint32_t nowUs =
      uint32_t(esp_timer_get_time());

  result.ageUs =
      nowUs - result.timestampUs;

  // Tolak data kedaluwarsa.

  if (result.ageUs > ADC_MAX_AGE_US)
    return result;

  // --------------------------------------------------------------------------
  // FILTER VALID DATA
  // --------------------------------------------------------------------------

  result.value =
      filterADC(values);

  result.fresh = true;

  result.valid = true;

  return result;
}

// ============================================================================
// 16. LEGACY ADC INTERFACE
// ============================================================================

int readADC() {

  AdcReading reading =
      readADCContinuous();

  if (!reading.valid)
    return -1;

  return reading.value;
}

// ============================================================================
// 17. HARDWARE QUADRATURE ENCODER - PCNT
// ============================================================================

void setupEncoder() {

  pinMode(ENC_A, INPUT);

  pinMode(ENC_B, INPUT);

  // --------------------------------------------------------------------------
  // PCNT UNIT CONFIGURATION
  // --------------------------------------------------------------------------

  pcnt_unit_config_t unitConfig = {};

  unitConfig.high_limit = 30000;

  unitConfig.low_limit = -30000;

  unitConfig.flags.accum_count = true;

  ESP_ERROR_CHECK(
      pcnt_new_unit(
          &unitConfig,
          &encoder
      )
  );

  // --------------------------------------------------------------------------
  // HARDWARE GLITCH FILTER
  // --------------------------------------------------------------------------

  pcnt_glitch_filter_config_t filter = {};

  filter.max_glitch_ns = 1000;

  ESP_ERROR_CHECK(
      pcnt_unit_set_glitch_filter(
          encoder,
          &filter
      )
  );

  // --------------------------------------------------------------------------
  // QUADRATURE CHANNEL CONFIGURATION
  // --------------------------------------------------------------------------

  pcnt_chan_config_t channelA = {};

  pcnt_chan_config_t channelB = {};

  channelA.edge_gpio_num = ENC_A;

  channelA.level_gpio_num = ENC_B;

  channelB.edge_gpio_num = ENC_B;

  channelB.level_gpio_num = ENC_A;

  pcnt_channel_handle_t pcntA = nullptr;

  pcnt_channel_handle_t pcntB = nullptr;

  ESP_ERROR_CHECK(
      pcnt_new_channel(
          encoder,
          &channelA,
          &pcntA
      )
  );

  ESP_ERROR_CHECK(
      pcnt_new_channel(
          encoder,
          &channelB,
          &pcntB
      )
  );

  // --------------------------------------------------------------------------
  // CHANNEL A EDGE ACTION
  // --------------------------------------------------------------------------

  ESP_ERROR_CHECK(
      pcnt_channel_set_edge_action(
          pcntA,
          PCNT_CHANNEL_EDGE_ACTION_DECREASE,
          PCNT_CHANNEL_EDGE_ACTION_INCREASE
      )
  );

  ESP_ERROR_CHECK(
      pcnt_channel_set_level_action(
          pcntA,
          PCNT_CHANNEL_LEVEL_ACTION_KEEP,
          PCNT_CHANNEL_LEVEL_ACTION_INVERSE
      )
  );

  // --------------------------------------------------------------------------
  // CHANNEL B EDGE ACTION
  // --------------------------------------------------------------------------

  ESP_ERROR_CHECK(
      pcnt_channel_set_edge_action(
          pcntB,
          PCNT_CHANNEL_EDGE_ACTION_INCREASE,
          PCNT_CHANNEL_EDGE_ACTION_DECREASE
      )
  );

  ESP_ERROR_CHECK(
      pcnt_channel_set_level_action(
          pcntB,
          PCNT_CHANNEL_LEVEL_ACTION_KEEP,
          PCNT_CHANNEL_LEVEL_ACTION_INVERSE
      )
  );

  // --------------------------------------------------------------------------
  // HARDWARE COUNT ACCUMULATION
  // --------------------------------------------------------------------------

  ESP_ERROR_CHECK(
      pcnt_unit_add_watch_point(
          encoder,
          30000
      )
  );

  ESP_ERROR_CHECK(
      pcnt_unit_add_watch_point(
          encoder,
          -30000
      )
  );

  // --------------------------------------------------------------------------
  // START ENCODER
  // --------------------------------------------------------------------------

  ESP_ERROR_CHECK(
      pcnt_unit_enable(encoder)
  );

  ESP_ERROR_CHECK(
      pcnt_unit_clear_count(encoder)
  );

  ESP_ERROR_CHECK(
      pcnt_unit_start(encoder)
  );
}
