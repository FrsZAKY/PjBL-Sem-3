
#include "motor.h"
#include "config.h"
#include "types.h"
#include "utils.h"

#include <Arduino.h>

#include <driver/pulse_cnt.h>
#include <esp_adc/adc_continuous.h>

#include <esp_timer.h>
#include <esp_attr.h>
#include <esp_err.h>

#include <soc/soc_caps.h>

#include <math.h>
#include <stdint.h>
#include <string.h>

// ============================================================================
// IP570 V9.1 - OPTIMIZED ORIGINAL LOGIC
//
// Hardware:
// ESP32-WROOM-32E
// BTS7960 Motor Driver
// LEDC PWM 11-bit / 20 kHz
// Hardware PCNT Quadrature x4
// ADC1 Continuous DMA 32 kHz
//
// Control:
// Original V8 PWM scale: -1023 ... +1023
// No forced minimum PWM
// No additional PWM deadband
// ============================================================================


// ============================================================================
// 01. HARDWARE ENCODER HANDLE
// ============================================================================

pcnt_unit_handle_t encoder = nullptr;


// ============================================================================
// 02. MOTOR OUTPUT DIAGNOSTICS
// ============================================================================

static MotorOutput motorOutput = {};


// ============================================================================
// 03. ADC CONTINUOUS DMA CONFIGURATION
// ============================================================================

static adc_continuous_handle_t adcHandle = nullptr;

static adc_unit_t adcUnit = ADC_UNIT_1;

static adc_channel_t adcChannel = ADC_CHANNEL_6;

static bool adcInitialized = false;

static bool adcStarted = false;

// Ukuran satu hasil konversi ADC,
// mengikuti hardware ESP32.

static constexpr uint32_t ADC_RESULT_BYTES =
    SOC_ADC_DIGI_RESULT_BYTES;

// Ukuran satu frame DMA.

static constexpr uint32_t ADC_FRAME_BYTES =
    ADC_DMA_FRAME_SAMPLES * ADC_RESULT_BYTES;

static_assert(
    ADC_FRAME_BYTES %
    SOC_ADC_DIGI_DATA_BYTES_PER_CONV == 0,
    "ADC DMA frame alignment invalid"
);

static_assert(
    ADC_DMA_FRAME_SAMPLES >= ADC_SAMPLES,
    "ADC DMA frame too small"
);

static_assert(
    ADC_DMA_POOL_BYTES >= ADC_FRAME_BYTES * 2,
    "ADC DMA pool too small"
);


// ============================================================================
// 04. ADC DMA INTERRUPT DATA
// ============================================================================

// ISR hanya memperbarui frame terbaru,
// timestamp, dan counter.
//
// Filtering dilakukan di task Core 1,
// bukan di interrupt.

static portMUX_TYPE adcMux =
    portMUX_INITIALIZER_UNLOCKED;

static uint8_t adcLatestFrame[ADC_FRAME_BYTES] = {};

static volatile uint32_t adcFrameSequence = 0;

static volatile uint32_t adcFrameTimestampUs = 0;

static volatile uint32_t adcOverflowCounter = 0;

static volatile uint32_t adcTotalSamples = 0;

static volatile bool adcFrameAvailable = false;

static uint32_t adcLastConsumedSequence = 0;

static uint32_t adcOverflowBaseline = 0;

static uint32_t adcReadErrorCounter = 0;

static bool adcReadFault = false;


// ============================================================================
// 05. ADC FRAME SNAPSHOT
// ============================================================================

struct AdcFrameSnapshot {

  uint8_t bytes[ADC_FRAME_BYTES];

  uint32_t sequence;

  uint32_t timestampUs;

  uint32_t overflowCount;

  uint32_t totalSamples;

  bool available;
};


// ============================================================================
// 06. MOTOR COAST
// ============================================================================

// EN LOW:
// Driver tidak menggerakkan motor.
//
// Cart dapat digeser dengan tangan
// saat Calibration dan Track Manual.

void motorCoast() {

  // Disable terlebih dahulu.

  digitalWrite(EN, LOW);

  // Kosongkan kedua PWM.

  bool okR = ledcWrite(RPWM, 0);

  bool okL = ledcWrite(LPWM, 0);

  motorOutput.command = 0.0f;

  motorOutput.applied = 0.0f;

  motorOutput.hardware = 0;

  motorOutput.dutyPct = 0.0f;

  motorOutput.enabled = false;

  motorOutput.braking = false;

  motorOutput.valid = okR && okL;
}


// ============================================================================
// 07. MOTOR DRIVE - ORIGINAL V8 LOGIC
// ============================================================================

// Input:
// -1023 ... +1023
//
// Hardware:
// -2047 ... +2047
//
// Tidak menggunakan:
//
// - Minimum PWM 250
// - Deadband PWM 5
// - PWM ramp
// - MinimumDrive()
//
// Kompensasi gesekan sepenuhnya
// ditangani oleh controller.cpp.

bool motorDrive(float command) {

  // --------------------------------------------------------------------------
  // VALIDATE COMMAND
  // --------------------------------------------------------------------------

  if (!isfinite(command)) {

    motorCoast();

    motorOutput.valid = false;

    return false;
  }

  // --------------------------------------------------------------------------
  // LOGICAL PWM LIMIT
  // --------------------------------------------------------------------------

  float logical = fclamp(

      command,

      -float(PWM_LIMIT),

      float(PWM_LIMIT)
  );

  // --------------------------------------------------------------------------
  // HARDWARE PWM CONVERSION
  // --------------------------------------------------------------------------

  int hardware = int(

      lroundf(
          logical * PWM_HW_SCALE
      )
  );

  hardware = iclamp(

      hardware,

      -PWM_HW_LIMIT,

      PWM_HW_LIMIT
  );

  // Polaritas motor hasil pengujian sebelumnya.

  hardware *= MOTOR_SIGN;

  // --------------------------------------------------------------------------
  // MOTOR DIRECTION
  // --------------------------------------------------------------------------

  bool ok = false;

  if (hardware > 0) {

    // Matikan arah lawan terlebih dahulu.

    ok = ledcWrite(LPWM, 0);

    if (ok) {

      ok = ledcWrite(
          RPWM,
          uint32_t(hardware)
      );
    }

  } else if (hardware < 0) {

    // Matikan arah lawan terlebih dahulu.

    ok = ledcWrite(RPWM, 0);

    if (ok) {

      ok = ledcWrite(
          LPWM,
          uint32_t(-hardware)
      );
    }

  } else {

    // PWM 0 dengan EN HIGH.
    // Active brake untuk konfigurasi BTS7960.

    bool okR = ledcWrite(RPWM, 0);

    bool okL = ledcWrite(LPWM, 0);

    ok = okR && okL;
  }

  // --------------------------------------------------------------------------
  // PWM OUTPUT ERROR
  // --------------------------------------------------------------------------

  if (!ok) {

    motorCoast();

    motorOutput.valid = false;

    return false;
  }

  // --------------------------------------------------------------------------
  // ENABLE MOTOR DRIVER
  // --------------------------------------------------------------------------

  digitalWrite(EN, HIGH);

  // --------------------------------------------------------------------------
  // MOTOR OUTPUT TELEMETRY
  // --------------------------------------------------------------------------

  motorOutput.command = logical;

  // Konversi kembali ke skala algoritma V8.
  //
  // MOTOR_SIGN dikembalikan agar nilai applied
  // mengikuti arah logis controller.

  motorOutput.applied =

      float(hardware * MOTOR_SIGN)

      / PWM_HW_SCALE;

  motorOutput.hardware = hardware;

  motorOutput.dutyPct =

      100.0f *

      float(abs(hardware)) /

      float(PWM_HW_LIMIT);

  motorOutput.enabled = true;

  motorOutput.braking = hardware == 0;

  motorOutput.valid = true;

  return true;
}


// ============================================================================
// 08. GET MOTOR OUTPUT
// ============================================================================

MotorOutput getMotorOutput() {

  return motorOutput;
}


// ============================================================================
// 09. ADC DMA CONVERSION CALLBACK
// ============================================================================

// Callback berjalan dalam interrupt.
//
// Tidak melakukan:
// - Serial print
// - Floating point filtering
// - Dynamic memory allocation
// - PID calculation

static bool IRAM_ATTR onAdcConversionDone(

    adc_continuous_handle_t handle,

    const adc_continuous_evt_data_t *event,

    void *userData
) {

  (void)handle;
  (void)userData;

  if (event == nullptr ||
      event->conv_frame_buffer == nullptr)
    return false;

  if (event->size < ADC_FRAME_BYTES ||
      event->size % ADC_RESULT_BYTES != 0)
    return false;

  uint32_t timestamp =
      uint32_t(esp_timer_get_time());

  // Apabila frame lebih panjang daripada
  // ukuran yang dibutuhkan, ambil bagian terakhir.

  const uint8_t *source =

      event->conv_frame_buffer

      + event->size

      - ADC_FRAME_BYTES;

  portENTER_CRITICAL_ISR(&adcMux);

  for (uint32_t i = 0;
       i < ADC_FRAME_BYTES;
       ++i) {

    adcLatestFrame[i] = source[i];
  }

  adcFrameTimestampUs = timestamp;

  // FIX:
  // Tidak menggunakan ++ pada volatile.

  adcFrameSequence =
      adcFrameSequence + 1u;

  adcTotalSamples =

      adcTotalSamples +

      event->size / ADC_RESULT_BYTES;

  adcFrameAvailable = true;

  portEXIT_CRITICAL_ISR(&adcMux);

  // Tidak membangunkan task secara langsung.
  // Task kontrol tetap dijadwalkan GPTimer.

  return false;
}


// ============================================================================
// 10. ADC DMA OVERFLOW CALLBACK
// ============================================================================

static bool IRAM_ATTR onAdcPoolOverflow(

    adc_continuous_handle_t handle,

    const adc_continuous_evt_data_t *event,

    void *userData
) {

  (void)handle;
  (void)event;
  (void)userData;

  portENTER_CRITICAL_ISR(&adcMux);

  // FIX volatile increment.

  adcOverflowCounter =
      adcOverflowCounter + 1u;

  portEXIT_CRITICAL_ISR(&adcMux);

  return false;
}


// ============================================================================
// 11. ATOMIC ADC FRAME SNAPSHOT
// ============================================================================

static AdcFrameSnapshot getAdcSnapshot() {

  AdcFrameSnapshot snapshot = {};

  portENTER_CRITICAL(&adcMux);

  snapshot.sequence =
      adcFrameSequence;

  snapshot.timestampUs =
      adcFrameTimestampUs;

  snapshot.overflowCount =
      adcOverflowCounter;

  snapshot.totalSamples =
      adcTotalSamples;

  snapshot.available =
      adcFrameAvailable;

  if (snapshot.available) {

    for (uint32_t i = 0;
         i < ADC_FRAME_BYTES;
         ++i) {

      snapshot.bytes[i] =
          adcLatestFrame[i];
    }
  }

  portEXIT_CRITICAL(&adcMux);

  return snapshot;
}


// ============================================================================
// 12. CLEAR ADC FRAME STATE
// ============================================================================

static void clearAdcFrameState() {

  // Dipanggil ketika ADC sudah dihentikan,
  // atau sebelum ADC pertama kali dimulai.

  portENTER_CRITICAL(&adcMux);

  adcFrameAvailable = false;

  adcFrameTimestampUs = 0;

  adcLastConsumedSequence =
      adcFrameSequence;

  adcOverflowBaseline =
      adcOverflowCounter;

  portEXIT_CRITICAL(&adcMux);

  adcReadFault = false;
}


// ============================================================================
// 13. ADC INITIALIZATION ERROR HANDLER
// ============================================================================

static bool adcSetupFailed(

    const char *stage,

    esp_err_t error
) {

  motorCoast();

  Serial.printf(

      "I,ADC INIT FAIL stage=%s err=%s\n",

      stage,

      esp_err_to_name(error)
  );

  if (adcHandle != nullptr) {

    esp_err_t deinitError =
        adc_continuous_deinit(adcHandle);

    if (deinitError != ESP_OK) {

      Serial.printf(

          "I,ADC DEINIT FAIL err=%s\n",

          esp_err_to_name(deinitError)
      );

    } else {

      adcHandle = nullptr;
    }
  }

  adcInitialized = false;

  adcStarted = false;

  return false;
}


// ============================================================================
// 14. ADC CONTINUOUS DMA INITIALIZATION
// ============================================================================

bool setupADC() {

  if (adcInitialized &&
      adcHandle != nullptr)
    return true;

  // Setup ADC hanya ketika motor OFF.

  motorCoast();

  if (adcHandle != nullptr) {

    esp_err_t err =
        adc_continuous_deinit(adcHandle);

    if (err != ESP_OK)
      return false;

    adcHandle = nullptr;
  }

  // --------------------------------------------------------------------------
  // GPIO TO ADC CHANNEL
  // --------------------------------------------------------------------------

  esp_err_t err =
      adc_continuous_io_to_channel(

          ANGLE_PIN,

          &adcUnit,

          &adcChannel
      );

  if (err != ESP_OK) {

    return adcSetupFailed(
        "GPIO_CHANNEL",
        err
    );
  }

  // GPIO34 ESP32 harus menggunakan ADC1.

  if (adcUnit != ADC_UNIT_1) {

    return adcSetupFailed(

        "ADC_UNIT",

        ESP_ERR_INVALID_ARG
    );
  }

  // --------------------------------------------------------------------------
  // DMA HANDLE CONFIGURATION
  // --------------------------------------------------------------------------

  adc_continuous_handle_cfg_t handleConfig = {};

  handleConfig.max_store_buf_size =
      ADC_DMA_POOL_BYTES;

  handleConfig.conv_frame_size =
      ADC_FRAME_BYTES;

  // Overflow tidak boleh diabaikan.
  // Data yang hilang akan dilaporkan
  // melalui callback overflow.

  handleConfig.flags.flush_pool = false;

  err = adc_continuous_new_handle(

      &handleConfig,

      &adcHandle
  );

  if (err != ESP_OK) {

    return adcSetupFailed(
        "NEW_HANDLE",
        err
    );
  }

  // --------------------------------------------------------------------------
  // ADC CONVERSION PATTERN
  // --------------------------------------------------------------------------

  adc_digi_pattern_config_t pattern = {};

  pattern.atten =
      ADC_ATTEN_DB_12;

  pattern.channel =
      uint8_t(adcChannel);

  pattern.unit =
      uint8_t(adcUnit);

  pattern.bit_width =
      ADC_BITS;

  // --------------------------------------------------------------------------
  // ADC CONTINUOUS CONFIGURATION
  // --------------------------------------------------------------------------

  adc_continuous_config_t adcConfig = {};

  adcConfig.sample_freq_hz =
      ADC_SAMPLE_HZ;

  adcConfig.conv_mode =
      ADC_CONV_SINGLE_UNIT_1;

  // Format ESP32 klasik.

  adcConfig.format =
      ADC_DIGI_OUTPUT_FORMAT_TYPE1;

  adcConfig.pattern_num = 1;

  adcConfig.adc_pattern = &pattern;

  err = adc_continuous_config(

      adcHandle,

      &adcConfig
  );

  if (err != ESP_OK) {

    return adcSetupFailed(
        "CONFIG",
        err
    );
  }

  // --------------------------------------------------------------------------
  // DMA EVENT CALLBACKS
  // --------------------------------------------------------------------------

  adc_continuous_evt_cbs_t callbacks = {};

  callbacks.on_conv_done =
      onAdcConversionDone;

  callbacks.on_pool_ovf =
      onAdcPoolOverflow;

  err = adc_continuous_register_event_callbacks(

      adcHandle,

      &callbacks,

      nullptr
  );

  if (err != ESP_OK) {

    return adcSetupFailed(
        "CALLBACK",
        err
    );
  }

  // --------------------------------------------------------------------------
  // ADC INITIALIZED
  // --------------------------------------------------------------------------

  adcInitialized = true;

  adcStarted = false;

  clearAdcFrameState();

  Serial.printf(

      "I,ADC INIT OK GPIO=%d UNIT=%d CH=%d "
      "BITS=%d FS=%lu FRAME=%lu POOL=%lu\n",

      ANGLE_PIN,

      int(adcUnit) + 1,

      int(adcChannel),

      ADC_BITS,

      (unsigned long)ADC_SAMPLE_HZ,

      (unsigned long)ADC_FRAME_BYTES,

      (unsigned long)ADC_DMA_POOL_BYTES
  );

  return true;
}


// ============================================================================
// 15. START ADC CONTINUOUS DMA
// ============================================================================

bool startADC() {

  if (!adcInitialized ||
      adcHandle == nullptr)
    return false;

  if (adcStarted)
    return true;

  // Start / restart ADC hanya saat motor OFF.

  if (getMotorOutput().enabled)
    return false;

  // Buang semua data DMA lama.

  esp_err_t err =
      adc_continuous_flush_pool(adcHandle);

  if (err != ESP_OK) {

    ++adcReadErrorCounter;

    return false;
  }

  clearAdcFrameState();

  err = adc_continuous_start(adcHandle);

  if (err != ESP_OK) {

    ++adcReadErrorCounter;

    adcStarted = false;

    return false;
  }

  adcStarted = true;

  return true;
}


// ============================================================================
// 16. STOP ADC CONTINUOUS DMA
// ============================================================================

bool stopADC() {

  if (!adcInitialized ||
      adcHandle == nullptr)
    return false;

  if (!adcStarted)
    return true;

  // Jangan mematikan ADC saat motor aktif.

  if (getMotorOutput().enabled)
    return false;

  esp_err_t err =
      adc_continuous_stop(adcHandle);

  if (err != ESP_OK) {

    ++adcReadErrorCounter;

    return false;
  }

  adcStarted = false;

  clearAdcFrameState();

  return true;
}


// ============================================================================
// 17. ADC RUNNING STATUS
// ============================================================================

bool adcRunning() {

  return adcInitialized &&

         adcStarted &&

         adcHandle != nullptr;
}


// ============================================================================
// 18. RESET ADC DMA BUFFER
// ============================================================================

// Digunakan setelah:
//
// - NVS write
// - DMA overflow
// - ADC stale
// - ADC invalid berulang
//
// Reset tidak dilakukan ketika
// motor sedang aktif.

bool resetADCBuffer() {

  if (!adcInitialized ||
      adcHandle == nullptr)
    return false;

  if (getMotorOutput().enabled)
    return false;

  bool wasRunning = adcStarted;

  if (wasRunning) {

    if (!stopADC())
      return false;
  }

  esp_err_t err =
      adc_continuous_flush_pool(adcHandle);

  if (err != ESP_OK) {

    ++adcReadErrorCounter;

    return false;
  }

  clearAdcFrameState();

  if (wasRunning) {

    if (!startADC())
      return false;
  }

  return true;
}


// ============================================================================
// 19. DRAIN ADC DMA DRIVER POOL
// ============================================================================

// ADC callback sudah menyimpan frame terbaru
// beserta timestamp akuisisinya.
//
// Pool milik driver tetap harus dikosongkan
// secara berkala agar tidak overflow.
//
// Semua pembacaan non-blocking.

static bool drainAdcPool() {

  alignas(4)
  uint8_t buffer[ADC_FRAME_BYTES];

  for (int frame = 0;

       frame < ADC_DMA_MAX_FRAMES;

       ++frame) {

    uint32_t bytesRead = 0;

    esp_err_t err = adc_continuous_read(

        adcHandle,

        buffer,

        sizeof(buffer),

        &bytesRead,

        0
    );

    // Timeout dengan waktu tunggu 0 berarti
    // belum ada data lagi di pool.

    if (err == ESP_ERR_TIMEOUT)
      return true;

    if (err != ESP_OK) {

      ++adcReadErrorCounter;

      return false;
    }

    if (bytesRead == 0)
      return true;

    if (bytesRead % ADC_RESULT_BYTES != 0) {

      ++adcReadErrorCounter;

      return false;
    }
  }

  // Batas drain tercapai.
  // Jangan menganggap pool sudah kosong.

  ++adcReadErrorCounter;

  return false;
}


// ============================================================================
// 20. TRIMMED MEAN FILTER - ORIGINAL V8
// ============================================================================

// 16 sampel ADC:
// - Urutkan data.
// - Buang 4 sampel terkecil.
// - Buang 4 sampel terbesar.
// - Rata-rata 8 sampel tengah.
//
// Tidak mengubah algoritma filtering V8.

static int trimmedMean(

    int *samples,

    int sampleCount
) {

  if (sampleCount != ADC_SAMPLES)
    return -1;

  // Insertion sort efisien
  // untuk array kecil.

  for (int i = 1;

       i < sampleCount;

       ++i) {

    int value = samples[i];

    int j = i;

    while (j > 0 &&
           samples[j - 1] > value) {

      samples[j] = samples[j - 1];

      --j;
    }

    samples[j] = value;
  }

  // Rata-rata setelah trimming.

  int sum = 0;

  constexpr int usedSamples =

      ADC_SAMPLES - 2 * ADC_TRIM;

  for (int i = ADC_TRIM;

       i < ADC_SAMPLES - ADC_TRIM;

       ++i) {

    sum += samples[i];
  }

  // Pembulatan seperti kode V8.

  return

      (sum + usedSamples / 2)

      / usedSamples;
}


// ============================================================================
// 21. DECODE ADC DMA FRAME
// ============================================================================

static bool decodeAdcFrame(

    const AdcFrameSnapshot &snapshot,

    int &filteredValue,

    uint32_t &validSamples
) {

  int samples[ADC_SAMPLES] = {};

  validSamples = 0;

  // Ambil sampel terakhir dari frame.

  constexpr uint32_t firstOffset =

      ADC_FRAME_BYTES -

      ADC_SAMPLES * ADC_RESULT_BYTES;

  for (uint32_t offset = firstOffset;

       offset < ADC_FRAME_BYTES;

       offset += ADC_RESULT_BYTES) {

    adc_digi_output_data_t result = {};

    memcpy(

        &result,

        snapshot.bytes + offset,

        ADC_RESULT_BYTES
    );

    // Pastikan data berasal dari
    // channel GPIO34 yang dikonfigurasi.

    if (int(result.type1.channel) !=
        int(adcChannel))
      return false;

    int value =
        int(result.type1.data);

    constexpr int rawMax =
        (1 << ADC_BITS) - 1;

    if (value < 0 ||
        value > rawMax)
      return false;

    if (validSamples >= ADC_SAMPLES)
      return false;

    samples[validSamples] = value;

    ++validSamples;
  }

  if (validSamples != ADC_SAMPLES)
    return false;

  filteredValue = trimmedMean(

      samples,

      int(validSamples)
  );

  return filteredValue >= 0;
}


// ============================================================================
// 22. ADC CONTINUOUS REAL-TIME READING
// ============================================================================

AdcReading readADCContinuous() {

  AdcReading reading = {};

  reading.value = -1;

  reading.ageUs = UINT32_MAX;

  reading.readErrors =
      adcReadErrorCounter;

  if (!adcRunning())
    return reading;

  // --------------------------------------------------------------------------
  // DRAIN DRIVER POOL
  // --------------------------------------------------------------------------

  if (!drainAdcPool()) {

    // Data tidak boleh digunakan sampai
    // buffer direcovery dalam kondisi motor OFF.

    adcReadFault = true;
  }

  // --------------------------------------------------------------------------
  // GET ATOMIC LATEST FRAME
  // --------------------------------------------------------------------------

  AdcFrameSnapshot snapshot =
      getAdcSnapshot();

  reading.totalSamples =
      snapshot.totalSamples;

  reading.overflowCount =
      snapshot.overflowCount;

  reading.readErrors =
      adcReadErrorCounter;

  reading.overflow =

      snapshot.overflowCount !=

      adcOverflowBaseline;

  // --------------------------------------------------------------------------
  // REJECT DMA OVERFLOW
  // --------------------------------------------------------------------------

  if (reading.overflow ||
      adcReadFault)
    return reading;

  // --------------------------------------------------------------------------
  // WAIT FIRST COMPLETE FRAME
  // --------------------------------------------------------------------------

  if (!snapshot.available)
    return reading;

  reading.timestampUs =
      snapshot.timestampUs;

  reading.ageUs =

      uint32_t(

          esp_timer_get_time()

      ) - snapshot.timestampUs;

  // Fresh berarti frame belum pernah
  // digunakan oleh siklus kontrol sebelumnya.

  reading.fresh =

      snapshot.sequence !=

      adcLastConsumedSequence;

  // --------------------------------------------------------------------------
  // REJECT STALE DATA
  // --------------------------------------------------------------------------

  if (!reading.fresh)
    return reading;

  adcLastConsumedSequence =
      snapshot.sequence;

  if (reading.ageUs > ADC_MAX_AGE_US)
    return reading;

  // --------------------------------------------------------------------------
  // DECODE AND FILTER
  // --------------------------------------------------------------------------

  int filteredValue = -1;

  uint32_t sampleCount = 0;

  bool decoded = decodeAdcFrame(

      snapshot,

      filteredValue,

      sampleCount
  );

  reading.sampleCount = sampleCount;

  if (!decoded) {

    ++adcReadErrorCounter;

    reading.readErrors =
        adcReadErrorCounter;

    return reading;
  }

  // --------------------------------------------------------------------------
  // FINAL ADC RESULT
  // --------------------------------------------------------------------------

  reading.value = filteredValue;

  reading.valid = true;

  // PENTING:
  //
  // ADC raw 0 atau 4095 tetap merupakan
  // data hardware yang valid.
  //
  // Nilai tersebut mungkin tidak valid
  // untuk pemetaan sudut pendulum,
  // tetapi bukan kegagalan ADC DMA.
  //
  // Validitas sudut diperiksa terpisah
  // oleh controller dan calibration.cpp.

  return reading;
}


// ============================================================================
// 23. ADC LEGACY COMPATIBILITY
// ============================================================================

// Mempertahankan antarmuka readADC()
// dari versi sebelumnya.
//
// Tidak menggunakan analogRead()
// karena ADC1 sedang dimiliki DMA.

int readADC() {

  AdcReading reading =
      readADCContinuous();

  if (!reading.valid)
    return -1;

  return reading.value;
}


// ============================================================================
// 24. HARDWARE PCNT ENCODER INITIALIZATION
// ============================================================================

// Logika quadrature mengikuti V8.
//
// Channel A menggunakan:
// - Edge dari ENC_A
// - Level dari ENC_B
//
// Channel B menggunakan:
// - Edge dari ENC_B
// - Level dari ENC_A
//
// Kedua channel menghitung
// rising dan falling edge.

void setupEncoder() {

  // Motor harus OFF selama setup.

  motorCoast();

  if (encoder != nullptr)
    return;

  pinMode(ENC_A, INPUT);

  pinMode(ENC_B, INPUT);

  // --------------------------------------------------------------------------
  // PCNT UNIT
  // --------------------------------------------------------------------------

  pcnt_unit_config_t unitConfig = {};

  unitConfig.high_limit = 30000;

  unitConfig.low_limit = -30000;

  // Akumulasi hardware overflow agar
  // encoder count tidak terbatas 16-bit.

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

  pcnt_glitch_filter_config_t filterConfig = {};

  // 1000 ns = 1 us.

  filterConfig.max_glitch_ns = 1000;

  ESP_ERROR_CHECK(

      pcnt_unit_set_glitch_filter(

          encoder,

          &filterConfig
      )
  );

  // --------------------------------------------------------------------------
  // QUADRATURE CHANNEL CONFIGURATION
  // --------------------------------------------------------------------------

  pcnt_chan_config_t channelA = {};

  pcnt_chan_config_t channelB = {};

  channelA.edge_gpio_num =
      ENC_A;

  channelA.level_gpio_num =
      ENC_B;

  channelB.edge_gpio_num =
      ENC_B;

  channelB.level_gpio_num =
      ENC_A;

  pcnt_channel_handle_t handleA = nullptr;

  pcnt_channel_handle_t handleB = nullptr;

  ESP_ERROR_CHECK(

      pcnt_new_channel(

          encoder,

          &channelA,

          &handleA
      )
  );

  ESP_ERROR_CHECK(

      pcnt_new_channel(

          encoder,

          &channelB,

          &handleB
      )
  );

  // --------------------------------------------------------------------------
  // CHANNEL A EDGE ACTION
  // --------------------------------------------------------------------------

  ESP_ERROR_CHECK(

      pcnt_channel_set_edge_action(

          handleA,

          PCNT_CHANNEL_EDGE_ACTION_DECREASE,

          PCNT_CHANNEL_EDGE_ACTION_INCREASE
      )
  );

  ESP_ERROR_CHECK(

      pcnt_channel_set_level_action(

          handleA,

          PCNT_CHANNEL_LEVEL_ACTION_KEEP,

          PCNT_CHANNEL_LEVEL_ACTION_INVERSE
      )
  );

  // --------------------------------------------------------------------------
  // CHANNEL B EDGE ACTION
  // --------------------------------------------------------------------------

  ESP_ERROR_CHECK(

      pcnt_channel_set_edge_action(

          handleB,

          PCNT_CHANNEL_EDGE_ACTION_INCREASE,

          PCNT_CHANNEL_EDGE_ACTION_DECREASE
      )
  );

  ESP_ERROR_CHECK(

      pcnt_channel_set_level_action(

          handleB,

          PCNT_CHANNEL_LEVEL_ACTION_KEEP,

          PCNT_CHANNEL_LEVEL_ACTION_INVERSE
      )
  );

  // --------------------------------------------------------------------------
  // PCNT WATCH POINTS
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
  // ENABLE AND START ENCODER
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

  Serial.printf(

      "I,PCNT INIT OK A=%d B=%d "
      "QUADRATURE=X4 FILTER=1000ns\n",

      ENC_A,

      ENC_B
  );
}
