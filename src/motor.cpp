
#include "motor.h"
#include "config.h"
#include "utils.h"

#include <math.h>

// ============================================================================
// HARDWARE ENCODER
// ============================================================================

pcnt_unit_handle_t encoder = nullptr;

// ============================================================================
// MOTOR COAST
// ============================================================================

// Motor bebas (EN LOW)
// Cart dapat digeser secara manual

void motorCoast() {

  digitalWrite(EN, LOW);

  ledcWrite(RPWM, 0);
  ledcWrite(LPWM, 0);
}

// ============================================================================
// MOTOR DRIVE - OPTIMIZED 11-BIT PWM
// ============================================================================

bool motorDrive(float command) {

  // Proteksi apabila output kontrol NaN atau Infinity
  if (!isfinite(command)) {

    motorCoast();
    return false;
  }

  // Skala kontrol tetap -1023 hingga +1023
  // Konversi langsung dari float ke PWM hardware 11-bit

  int pwm = int(lroundf(
      fclamp(
          command,
          -float(PWM_LIMIT),
          float(PWM_LIMIT)
      ) * PWM_HW_SCALE
  )) * MOTOR_SIGN;

  bool ok;

  // Motor arah positif
  if (pwm > 0) {

    ok =
        ledcWrite(LPWM, 0) &&
        ledcWrite(RPWM, pwm);

  // Motor arah negatif
  } else if (pwm < 0) {

    ok =
        ledcWrite(RPWM, 0) &&
        ledcWrite(LPWM, -pwm);

  // Active brake
  } else {

    ok =
        ledcWrite(RPWM, 0) &&
        ledcWrite(LPWM, 0);
  }

  // Proteksi kegagalan penulisan PWM
  if (!ok) {

    motorCoast();
    return false;
  }

  // Aktifkan motor jika PWM berhasil diterapkan
  digitalWrite(EN, HIGH);

  return true;
}

// ============================================================================
// ADC - TRIMMED MEAN
// ============================================================================

// Mengambil 16 sampel ADC
// Membuang 4 nilai terkecil dan 4 nilai terbesar
// Menghitung rata-rata 8 sampel yang tersisa

int readADC() {

  int v[ADC_SAMPLES];

  for (int i = 0; i < ADC_SAMPLES; ++i) {

    int x = analogRead(ANGLE_PIN);
    int j = i;

    // Insertion sort
    while (j > 0 && v[j - 1] > x) {

      v[j] = v[j - 1];
      --j;
    }

    v[j] = x;
  }

  int sum = 0;

  for (
      int i = ADC_TRIM;
      i < ADC_SAMPLES - ADC_TRIM;
      ++i
  ) {

    sum += v[i];
  }

  return
      (sum + (ADC_SAMPLES - 2 * ADC_TRIM) / 2) /
      (ADC_SAMPLES - 2 * ADC_TRIM);
}

// ============================================================================
// HARDWARE PCNT ENCODER
// ============================================================================

void setupEncoder() {

  pinMode(ENC_A, INPUT);
  pinMode(ENC_B, INPUT);

  // ==========================================================================
  // PCNT UNIT CONFIGURATION
  // ==========================================================================

  pcnt_unit_config_t u = {};

  u.high_limit = 30000;
  u.low_limit = -30000;

  // Akumulasi counter ketika mencapai batas hardware
  u.flags.accum_count = true;

  ESP_ERROR_CHECK(
      pcnt_new_unit(&u, &encoder)
  );

  // ==========================================================================
  // GLITCH FILTER
  // ==========================================================================

  pcnt_glitch_filter_config_t f = {};

  f.max_glitch_ns = 1000;

  ESP_ERROR_CHECK(
      pcnt_unit_set_glitch_filter(
          encoder,
          &f
      )
  );

  // ==========================================================================
  // QUADRATURE ENCODER CHANNELS
  // ==========================================================================

  pcnt_chan_config_t a = {};
  pcnt_chan_config_t b = {};

  a.edge_gpio_num = ENC_A;
  a.level_gpio_num = ENC_B;

  b.edge_gpio_num = ENC_B;
  b.level_gpio_num = ENC_A;

  pcnt_channel_handle_t ca = nullptr;
  pcnt_channel_handle_t cb = nullptr;

  ESP_ERROR_CHECK(
      pcnt_new_channel(
          encoder,
          &a,
          &ca
      )
  );

  ESP_ERROR_CHECK(
      pcnt_new_channel(
          encoder,
          &b,
          &cb
      )
  );

  // ==========================================================================
  // CHANNEL A
  // ==========================================================================

  ESP_ERROR_CHECK(
      pcnt_channel_set_edge_action(
          ca,
          PCNT_CHANNEL_EDGE_ACTION_DECREASE,
          PCNT_CHANNEL_EDGE_ACTION_INCREASE
      )
  );

  ESP_ERROR_CHECK(
      pcnt_channel_set_level_action(
          ca,
          PCNT_CHANNEL_LEVEL_ACTION_KEEP,
          PCNT_CHANNEL_LEVEL_ACTION_INVERSE
      )
  );

  // ==========================================================================
  // CHANNEL B
  // ==========================================================================

  ESP_ERROR_CHECK(
      pcnt_channel_set_edge_action(
          cb,
          PCNT_CHANNEL_EDGE_ACTION_INCREASE,
          PCNT_CHANNEL_EDGE_ACTION_DECREASE
      )
  );

  ESP_ERROR_CHECK(
      pcnt_channel_set_level_action(
          cb,
          PCNT_CHANNEL_LEVEL_ACTION_KEEP,
          PCNT_CHANNEL_LEVEL_ACTION_INVERSE
      )
  );

  // ==========================================================================
  // COUNTER WATCH POINTS
  // ==========================================================================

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

  // ==========================================================================
  // START HARDWARE ENCODER
  // ==========================================================================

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
