
#include "display.h"
#include "utils.h"
#include <math.h>
#include <stdio.h>

// ============================================================================
// OLED SH1106 128x64 - CORE 0
// ============================================================================

U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(
    U8G2_R0,
    U8X8_PIN_NONE
);

// ============================================================================
// MAIN MENU
// ============================================================================

void drawMenu(
    const Data &d,
    uint32_t now,
    uint32_t age
) {

  // NEW - MODE PID TUNING
  const char *names[] = {
      "CAL SUDUT",
      "BALANCE",
      "SWING UP",
      "UKUR TRACK",
      "TRACK MANUAL",
      "PID TUNING"
  };

  int m = d.menu < MODE_COUNT ? d.menu : 0;

  char b[32];

  oled.setFont(u8g2_font_5x7_tf);

  snprintf(
      b,
      sizeof(b),
      "MODE %d/%d %s %s",
      m + 1,
      int(MODE_COUNT),
      d.calibrated ? "CAL" : "---",
      d.trackOK ? "TRK" : "---"
  );

  oled.drawStr(0, 8, b);
  oled.drawHLine(0, 11, 128);

  int slide = age < 240
      ? int((240 - age) * 4 / 240)
      : 0;

  oled.setFont(u8g2_font_9x15B_tf);

  oled.drawStr(
      (128 - oled.getStrWidth(names[m])) / 2,
      29 + slide,
      names[m]
  );

  oled.setFont(u8g2_font_5x7_tf);

  // ==========================================================================
  // CALIBRATION ANIMATION
  // ==========================================================================

  if (m == MODE_CAL) {

    int r = 2 + int((now / 100) % 4);

    oled.drawCircle(114, 40, r);
    oled.drawHLine(106, 40, 17);
    oled.drawVLine(114, 32, 17);

  // ==========================================================================
  // TRACK ANIMATION
  // ==========================================================================

  } else if (
      m == MODE_TRACK ||
      m == MODE_TRACKM
  ) {

    int x = 100 + int((now / 60) % 24);

    oled.drawHLine(98, 46, 28);
    oled.drawVLine(98, 40, 7);
    oled.drawVLine(125, 40, 7);

    oled.drawFrame(x - 2, 42, 5, 4);

  // ==========================================================================
  // NEW - PID TUNING ANIMATION
  // ==========================================================================

  } else if (m == MODE_PID) {

    int p = 2 + int((now / 200) % 7);

    // PID adjustment sliders
    oled.drawVLine(104, 34, 13);
    oled.drawVLine(114, 34, 13);
    oled.drawVLine(124, 34, 13);

    oled.drawBox(101, 34 + p, 7, 3);
    oled.drawBox(111, 39, 7, 3);
    oled.drawBox(121, 44 - p, 7, 3);

  // ==========================================================================
  // BALANCE AND SWING ANIMATION
  // ==========================================================================

  } else {

    float a =
        sinf(float(now % 2400) * 0.002618f) *

        (m == MODE_BAL
            ? 0.28f
            : 2.6f);

    int x = 114;
    int y = 46;

    oled.drawFrame(x - 7, y - 2, 15, 4);

    int tx =
        x + int(roundf(12 * sinf(a)));

    int ty =
        y - int(roundf(12 * cosf(a)));

    oled.drawLine(x, y, tx, ty);
    oled.drawDisc(tx, ty, 2);
  }

  // ==========================================================================
  // MENU DESCRIPTION
  // ==========================================================================

  const char *message =
      d.status ? d.status : "SELECT MODE";

  if (m == MODE_PID)
    message = "Adjust KP KI KD";

  snprintf(
      b,
      sizeof(b),
      "%.19s",
      message
  );

  oled.drawStr(0, 41, b);

  // Centered indicator for six menu items
  int indicatorX =
      (128 - (MODE_COUNT * 12 - 3)) / 2;

  for (int i = 0; i < MODE_COUNT; ++i) {

    int x = indicatorX + i * 12;

    if (i == m)
      oled.drawBox(x, 49, 9, 3);

    else
      oled.drawFrame(x, 49, 9, 3);
  }

  oled.drawHLine(0, 54, 128);

  oled.drawStr(
      0,
      63,
      "STOP:NEXT START:SELECT"
  );
}

// ============================================================================
// NEW - PID TUNING DISPLAY
// ============================================================================

static void drawPidTune(
    const Data &d,
    uint32_t now
) {

  char b[32];

  oled.setDrawColor(1);
  oled.setFont(u8g2_font_5x7_tf);

  oled.drawStr(
      0,
      8,
      "PID TUNING MOTOR OFF"
  );

  oled.drawHLine(0, 11, 128);

  const char *names[] = {
      "KP",
      "KI",
      "KD"
  };

  const float values[] = {
      d.pidKp,
      d.pidKi,
      d.pidKd
  };

  int selected =
      d.pidField < PID_FIELD_COUNT
          ? d.pidField
          : PID_KP;

  // ==========================================================================
  // DISPLAY KP, KI, KD
  // ==========================================================================

  oled.setFont(u8g2_font_6x10_tf);

  for (int i = 0; i < PID_FIELD_COUNT; ++i) {

    int y = 21 + i * 10;

    bool active = i == selected;

    // Highlight selected parameter
    if (active) {

      oled.setDrawColor(1);

      oled.drawBox(
          0,
          13 + i * 10,
          128,
          10
      );

      oled.setDrawColor(0);

    } else {

      oled.setDrawColor(1);
    }

    if (active)
      oled.drawStr(2, y, ">");

    oled.drawStr(
        13,
        y,
        names[i]
    );

    snprintf(
        b,
        sizeof(b),
        "%.1f",
        double(values[i])
    );

    // Align numerical value to the right
    oled.drawStr(
        124 - oled.getStrWidth(b),
        y,
        b
    );

    oled.setDrawColor(1);
  }

  // ==========================================================================
  // BUTTON INSTRUCTIONS
  // ==========================================================================

  oled.setFont(u8g2_font_5x7_tf);

  oled.drawHLine(0, 45, 128);

  oled.drawStr(
      0,
      53,
      "START:+ STOP:-"
  );

  // Alternate instructions every two seconds
  uint32_t phase =
      (now / 2000u) % 3u;

  if (phase == 0) {

    oled.drawStr(
        0,
        63,
        "HOLD START:NEXT PID"
    );

  } else if (phase == 1) {

    oled.drawStr(
        0,
        63,
        "HOLD STOP:SAVE"
    );

  } else {

    oled.drawStr(
        0,
        63,
        "BOTH:CANCEL"
    );
  }
}

// ============================================================================
// NEW - PID SAVING DISPLAY
// ============================================================================

static void drawPidSaving(
    const Data &d,
    uint32_t now
) {

  char b[32];

  oled.setDrawColor(1);
  oled.setFont(u8g2_font_5x7_tf);

  oled.drawStr(
      0,
      8,
      "PID MEMORY - MOTOR OFF"
  );

  oled.drawHLine(0, 11, 128);

  snprintf(
      b,
      sizeof(b),
      "KP:%.1f KI:%.1f",
      double(d.pidKp),
      double(d.pidKi)
  );

  oled.drawStr(0, 21, b);

  snprintf(
      b,
      sizeof(b),
      "KD:%.1f",
      double(d.pidKd)
  );

  oled.drawStr(0, 31, b);

  oled.drawStr(
      0,
      41,
      "Saving PID to NVS..."
  );

  oled.drawFrame(
      0,
      47,
      128,
      6
  );

  oled.drawBox(
      1 + int((now / 30) % 100),
      48,
      26,
      4
  );

  oled.drawStr(
      0,
      63,
      "Do not power off"
  );
}

// ============================================================================
// MAIN OLED STATE MACHINE
// ============================================================================

void drawDisplay(
    const Data &d,
    const Params &p,
    uint32_t now,
    uint32_t age
) {

  char b[64];
  char a[24];
  char x[24];

  oled.clearBuffer();

  oled.setDrawColor(1);
  oled.setFont(u8g2_font_5x7_tf);

  // ==========================================================================
  // MAIN MENU
  // ==========================================================================

  if (d.page == MENU) {

    drawMenu(d, now, age);

  // ==========================================================================
  // NEW - PID TUNING
  // ==========================================================================

  } else if (d.page == PID_TUNE) {

    drawPidTune(d, now);

  // ==========================================================================
  // NEW - PID SAVING
  // ==========================================================================

  } else if (d.page == PID_SAVING) {

    drawPidSaving(d, now);

  // ==========================================================================
  // ANGLE CALIBRATION
  // ==========================================================================

  } else if (d.page == CAL_ANGLE) {

    const char *targets[] = {
        "",
        "0 deg / TEGAK",
        "+30 deg / KANAN",
        "-30 deg / KIRI",
        "+60 deg / KANAN",
        "-60 deg / KIRI",
        "-90 deg / KIRI",
        "+90 deg / KANAN",
        "180 deg / BAWAH"
    };

    snprintf(
        b,
        sizeof(b),
        "CAL SUDUT %u/%d  MOTOR OFF",
        unsigned(d.step),
        CAL_STEPS
    );

    oled.drawStr(0, 8, b);
    oled.drawHLine(0, 11, 128);

    if (d.step >= 1 &&
        d.step <= CAL_STEPS) {

      oled.drawStr(
          0,
          22,
          targets[d.step]
      );
    }

    snprintf(
        b,
        sizeof(b),
        "ADC: %d %s",
        d.adc,
        d.adcOK ? "" : "CLIP/BUTA"
    );

    oled.drawStr(0, 33, b);

    if (d.step > 1) {

      snprintf(
          b,
          sizeof(b),
          "ADC0:%ld d:%+ld",
          long(d.draft.adc[0]),
          long(d.adc - d.draft.adc[0])
      );

    } else {

      snprintf(
          b,
          sizeof(b),
          "Tahan pendulum diam"
      );
    }

    oled.drawStr(0, 43, b);

    oled.drawFrame(0, 48, 128, 5);

    oled.drawBox(
        1,
        49,

        (126 *
         (d.step > 0
             ? d.step - 1
             : 0)) / CAL_STEPS,

        3
    );

    if (d.calWhy &&
        d.status == d.calWhy) {

      snprintf(
          b,
          sizeof(b),
          "! %.22s",
          d.calWhy
      );

      oled.drawStr(0, 63, b);

    } else {

      oled.drawStr(
          0,
          63,

          d.step == CAL_STEPS

              ? "START:SAVE STOP:CANCEL"
              : "START:OK STOP:CANCEL"
      );
    }

  // ==========================================================================
  // SAVE ANGLE CALIBRATION
  // ==========================================================================

  } else if (d.page == SAVING) {

    oled.drawStr(
        0,
        9,
        "CALIBRATION MEMORY"
    );

    oled.drawHLine(0, 12, 128);

    oled.drawStr(
        0,
        27,
        "Saving to NVS..."
    );

    oled.drawStr(
        0,
        39,
        "Motor OFF"
    );

    oled.drawFrame(0, 47, 128, 6);

    oled.drawBox(
        1 + int((now / 30) % 100),
        48,
        26,
        4
    );

    oled.drawStr(
        0,
        63,
        "Do not power off"
    );

  // ==========================================================================
  // CONFIRM MOVEMENT
  // ==========================================================================

  } else if (d.page == CONFIRM) {

    const char *mode =
        d.menu == MODE_SWING

            ? "SWING UP"

            : d.menu == MODE_TRACK

                ? "UKUR TRACK"
                : "BALANCE";

    snprintf(
        b,
        sizeof(b),
        "%s | SIAP GERAK",
        mode
    );

    oled.drawStr(0, 8, b);
    oled.drawHLine(0, 11, 128);

    bool measure =
        d.menu == MODE_TRACK ||
        !d.trackOK;

    oled.drawStr(
        0,
        21,

        measure

            ? "Cart cari ujung KIRI"
            : "Cart bergerak ke"
    );

    oled.drawStr(
        0,
        30,

        !measure

            ? "TENGAH lintasan"

            : d.savedSpan > 0

                ? "lalu TENGAH (span simpan)"
                : "lalu KANAN, lalu TENGAH"
    );

    oled.drawStr(
        0,
        39,
        "Pendulum tergantung bebas"
    );

    oled.drawStr(
        0,
        48,
        "Jauhkan tangan dari rel"
    );

    oled.drawHLine(0, 54, 128);

    oled.drawStr(
        0,
        63,
        "START:YA  STOP:BATAL"
    );

  // ==========================================================================
  // MANUAL TRACK MEASUREMENT
  // ==========================================================================

  } else if (d.page == TRACKM) {

    snprintf(
        b,
        sizeof(b),
        "TRACK MANUAL %u/2",
        unsigned(d.step)
    );

    oled.drawStr(0, 8, b);
    oled.drawHLine(0, 11, 128);

    oled.drawStr(
        0,
        22,
        "MOTOR OFF. Geser ke:"
    );

    oled.drawStr(
        0,
        31,

        d.step == 1

            ? "UJUNG KIRI (tangan)"
            : "UJUNG KANAN (tangan)"
    );

    snprintf(
        b,
        sizeof(b),
        "Count:%d%s",
        d.count,
        d.encOK ? "" : " ENC!"
    );

    oled.drawStr(0, 42, b);

    snprintf(
        b,
        sizeof(b),
        "%.21s",
        d.status ? d.status : "-"
    );

    oled.drawStr(0, 52, b);

    oled.drawStr(
        0,
        63,

        d.step == 1

            ? "START:SIMPAN KIRI"
            : "START:SIMPAN KANAN"
    );

  // ==========================================================================
  // AUTOMATIC TRACK MEASUREMENT
  // ==========================================================================

  } else if (d.page == TRACK) {

    oled.drawStr(
        0,
        8,
        "UKUR TRACK OTOMATIS"
    );

    oled.drawHLine(0, 11, 128);

    oled.drawStr(
        0,
        21,

        d.trackStep == T_LEFT

            ? "1/2 Cari ujung KIRI"

            : d.trackStep == T_PAUSE

                ? "Ujung KIRI ketemu"
                : "2/2 Cari ujung KANAN"
    );

    snprintf(
        b,
        sizeof(b),
        "Cnt:%d PWM:%+d",
        d.count,
        d.pwm
    );

    oled.drawStr(0, 31, b);

    oled.drawHLine(4, 42, 120);
    oled.drawVLine(4, 37, 6);
    oled.drawVLine(123, 37, 6);

    int cx = d.trackStep == T_LEFT

        ? 64 - int((now / 15) % 56)
        : 8 + int((now / 15) % 112);

    oled.drawBox(
        cx - 3,
        38,
        7,
        4
    );

    oled.drawStr(
        0,
        53,
        "Deteksi macet di ujung"
    );

    oled.drawStr(
        0,
        63,
        "STOP:BATAL"
    );

  // ==========================================================================
  // HOMING AND SETTLING
  // ==========================================================================

  } else if (
      d.page == HOMING ||
      d.page == SETTLING
  ) {

    oled.drawStr(
        0,
        8,

        d.page == HOMING

            ? "KE TENGAH (HOMING)"
            : "HOMING | SETTLING"
    );

    oled.drawHLine(0, 11, 128);

    snprintf(
        b,
        sizeof(b),
        "Span:%.0f Cnt:%d",
        d.span,
        d.count
    );

    oled.drawStr(0, 21, b);

    snprintf(
        b,
        sizeof(b),
        "Pos:%+.1f%% PWM:%+d",
        d.pos,
        d.pwm
    );

    oled.drawStr(0, 31, b);

    float progress =
        d.page == SETTLING

            ? 100.0f
            : d.homeProgress;

    oled.drawFrame(
        0,
        36,
        100,
        8
    );

    oled.drawBox(
        1,
        37,

        int(
            98 *
            fclamp(progress, 0.0f, 100.0f) /
            100
        ),

        6
    );

    snprintf(
        b,
        sizeof(b),
        "%d%%",
        int(progress)
    );

    oled.drawStr(103, 43, b);

    oled.drawStr(
        0,
        53,

        d.page == HOMING

            ? "Moving toward center"
            : "Rem / tunggu diam"
    );

    oled.drawStr(
        0,
        63,
        "STOP:CANCEL"
    );

  // ==========================================================================
  // SWING UP DISPLAY
  // ==========================================================================

  } else if (
      d.page == SWINGING ||

      (d.page == LIVE &&
       d.menu == MODE_SWING)
  ) {

    bool moving =
        d.page == SWINGING;

    oled.drawStr(
        0,
        8,

        moving

            ? "SWING UP | RUNNING"
            : "SWING UP | MONITOR"
    );

    oled.drawHLine(0, 11, 128);

    if (d.thetaOK) {

      snprintf(
          b,
          sizeof(b),
          "A:%+.1f W:%+.0f",
          d.theta,
          d.omega
      );

    } else {

      snprintf(
          b,
          sizeof(b),
          "A:BUTA ADC:%d",
          d.adc
      );
    }

    oled.drawStr(0, 21, b);

    snprintf(
        b,
        sizeof(b),
        "X:%+.1f E:%.2f #%u",
        d.pos,

        d.thetaOK
            ? d.energy
            : 0.0f,

        unsigned(d.swAttempts)
    );

    oled.drawStr(0, 31, b);

    if (d.swingMapOK) {

      snprintf(
          b,
          sizeof(b),
          "PWM:%+d Buta:%.0f..%.0f",
          d.pwm,
          wrapAngle(d.edgeHi),
          wrapAngle(d.edgeLo)
      );

    } else {

      snprintf(
          b,
          sizeof(b),
          "MAP:%s",
          d.mapWhy ? d.mapWhy : "-"
      );
    }

    oled.drawStr(0, 41, b);

    const char *msg = moving

        ? d.status

        : d.ready

            ? "READY - START"
            : d.reason;

    if (!moving &&
        !d.ready &&
        (now / 1200u) % 2u == 0) {

      msg = d.status;
    }

    snprintf(
        b,
        sizeof(b),
        "%.24s",
        msg ? msg : "-"
    );

    oled.drawStr(0, 51, b);

    oled.drawHLine(0, 54, 128);

    oled.drawStr(
        0,
        63,

        moving

            ? "STOP:CANCEL"
            : "STOP:BACK START:RUN"
    );

  // ==========================================================================
  // BALANCE DISPLAY
  // ==========================================================================

  } else {

    bool running =
        d.page == BALANCING;

    bool swing =
        d.menu == MODE_SWING;

    oled.drawBox(0, 0, 128, 9);

    oled.setDrawColor(0);

    oled.drawStr(
        2,
        7,

        running

            ? (swing

                ? "SWING->BALANCE"
                : "BALANCE | RUNNING")

            : "BALANCE | MONITOR"
    );

    oled.setDrawColor(1);

    // Alternate PID and sensor monitoring
    if (running &&
        (now / 2000u) % 2u) {

      snprintf(
          b,
          sizeof(b),
          "B-KP:%.0f KD:%.2f",
          double(p.kp),
          double(p.kd)
      );

      oled.drawStr(0, 17, b);

      snprintf(
          b,
          sizeof(b),
          "P-KP:%.3f KD:%.3f",
          double(p.posKp),
          double(p.posKd)
      );

      oled.drawStr(0, 26, b);

      snprintf(
          b,
          sizeof(b),
          "FRIC:%.0f TRIM:%+.1f",
          double(p.fricPwm),
          double(d.trim)
      );

      oled.drawStr(0, 35, b);

    } else {

      snprintf(
          b,
          sizeof(b),
          "ADC:%d Cnt:%d%s",
          d.adc,
          d.count,
          d.encOK ? "" : "!"
      );

      oled.drawStr(0, 17, b);

      if (d.thetaOK) {

        snprintf(
            a,
            sizeof(a),
            "A:%+.1fdeg",

            running
                ? d.theta
                : d.rawTheta
        );

      } else {

        snprintf(
            a,
            sizeof(a),
            "A:%s",

            !d.calibrated

                ? "--"

                : !d.adcOK

                    ? "CLIP"
                    : "OUT"
        );
      }

      if (d.referenced) {

        snprintf(
            x,
            sizeof(x),
            "X:%+.1f%%",
            d.pos
        );

      } else {

        snprintf(
            x,
            sizeof(x),
            "X:--"
        );
      }

      snprintf(
          b,
          sizeof(b),
          "%s %s",
          a,
          x
      );

      oled.drawStr(0, 26, b);

      if (d.thetaOK) {

        snprintf(
            a,
            sizeof(a),
            "W:%+.0f",
            d.omega
        );

      } else {

        snprintf(
            a,
            sizeof(a),
            "W:--"
        );
      }

      if (d.referenced) {

        snprintf(
            x,
            sizeof(x),
            "V:%+.1f%%/s",
            d.vel
        );

      } else {

        snprintf(
            x,
            sizeof(x),
            "V:--"
        );
      }

      snprintf(
          b,
          sizeof(b),
          "%s %s",
          a,
          x
      );

      oled.drawStr(0, 35, b);
    }

    if (running) {

      snprintf(
          b,
          sizeof(b),
          "PWM:%+d A*:%.1f",
          d.pwm,
          d.angleTarget
      );

    } else {

      snprintf(
          b,
          sizeof(b),
          "PWM:0 MOTOR OFF"
      );
    }

    oled.drawStr(0, 44, b);

    if (running &&
        swing &&
        d.swAttempts) {

      snprintf(
          b,
          sizeof(b),
          "BALANCE (COBA #%u)",
          unsigned(d.swAttempts)
      );

    } else if (running) {

      snprintf(
          b,
          sizeof(b),
          "CASCADE PID ACTIVE"
      );

    } else if (d.ready) {

      snprintf(
          b,
          sizeof(b),
          "READY: START"
      );

    } else if (
        (now / 1200) % 2 == 0
    ) {

      snprintf(
          b,
          sizeof(b),
          "%.24s",
          d.status ? d.status : "-"
      );

    } else {

      snprintf(
          b,
          sizeof(b),
          "WAIT: %.18s",
          d.reason ? d.reason : "-"
      );
    }

    oled.drawStr(0, 53, b);

    oled.drawHLine(0, 55, 128);

    oled.drawStr(
        0,
        63,

        running

            ? "STOP:MONITOR"
            : "STOP:BACK START:RUN"
    );
  }

  // ==========================================================================
  // UPDATE OLED
  // ==========================================================================

  oled.sendBuffer();
}
