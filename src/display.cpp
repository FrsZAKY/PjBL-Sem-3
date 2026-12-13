
#include "display.h"
#include "utils.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

// ============================================================================
// IP570 V9 HARDWARE OPTIMIZED
// OLED SH1106 128x64
//
// Core 0 - Display and Monitoring
// ============================================================================

U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(
    U8G2_R0,
    U8X8_PIN_NONE
);

// ============================================================================
// 01. DISPLAY HELPERS
// ============================================================================

static void drawHeader(
    const char *title
) {

  oled.setFont(u8g2_font_5x7_tf);

  oled.drawStr(0, 8, title);

  oled.drawHLine(0, 11, 128);
}

static void drawFooter(
    const char *message
) {

  oled.drawHLine(0, 55, 128);

  oled.drawStr(0, 63, message);
}

static void drawProgress(
    int x,
    int y,
    int width,
    int height,
    float progress
) {

  if (!isfinite(progress))
    progress = 0;

  progress = fclamp(
      progress,
      0.0f,
      100.0f
  );

  oled.drawFrame(
      x,
      y,
      width,
      height
  );

  int fill = int(

      (width - 2) *

      progress / 100.0f
  );

  if (fill > 0) {

    oled.drawBox(

        x + 1,

        y + 1,

        fill,

        height - 2
    );
  }
}

// ============================================================================
// 02. HARDWARE STATUS
// ============================================================================

static const char *hardwareStatus(
    const Data &d
) {

  if (d.adcOverflow)
    return "ADC DMA OVERFLOW";

  if (!d.adcDataOK)
    return "WAIT ADC DMA";

  if (!d.encOK)
    return "ENCODER ERROR";

  if (!d.timerOK)
    return "WAIT TIMER";

  if (!d.timingStable)
    return "WAIT TIMING";

  return "HW READY";
}

static const char *motorStatus(
    const Data &d
) {

  if (!d.motorOn)
    return "MOTOR OFF";

  if (d.pwmHardware == 0)
    return "MOTOR BRAKE";

  return "MOTOR ACTIVE";
}

// ============================================================================
// 03. MAIN MENU
// ============================================================================

void drawMenu(
    const Data &d,
    uint32_t now,
    uint32_t age
) {

  static const char *names[] = {

    "CAL SUDUT",

    "BALANCE",

    "SWING UP",

    "UKUR TRACK",

    "TRACK MANUAL",

    "PID TUNING"
  };

  int m =

      d.menu < MODE_COUNT

      ? d.menu

      : MODE_BAL;

  char b[64];

  oled.setFont(
      u8g2_font_5x7_tf
  );

  // --------------------------------------------------------------------------
  // MENU HEADER
  // --------------------------------------------------------------------------

  const char *trackLabel =

      d.trackOK

      ? "TRK"

      : (
          d.savedSpan >= MIN_TRACK_COUNTS
          ? "SPN"
          : "---"
        );

  snprintf(

      b,

      sizeof(b),

      "MODE %d/%d %s %s %s",

      m + 1,

      int(MODE_COUNT),

      d.calibrated
      ? "CAL"
      : "---",

      trackLabel,

      d.timingStable &&
      d.adcDataOK &&
      d.encOK
      ? "OK"
      : "!"
  );

  drawHeader(b);

  // --------------------------------------------------------------------------
  // MENU TITLE ANIMATION
  // --------------------------------------------------------------------------

  int slide =

      age < 240

      ? int(
          (240 - age) * 4 / 240
        )

      : 0;

  oled.setFont(
      u8g2_font_9x15B_tf
  );

  int titleX =

      (
          128 -
          oled.getStrWidth(names[m])
      ) / 2;

  oled.drawStr(

      titleX,

      29 + slide,

      names[m]
  );

  oled.setFont(
      u8g2_font_5x7_tf
  );

  // --------------------------------------------------------------------------
  // CALIBRATION ICON
  // --------------------------------------------------------------------------

  if (m == MODE_CAL) {

    int r =

        2 +

        int((now / 100) % 4);

    oled.drawCircle(
        114, 40, r
    );

    oled.drawHLine(
        106, 40, 17
    );

    oled.drawVLine(
        114, 32, 17
    );
  }

  // --------------------------------------------------------------------------
  // TRACK ICON
  // --------------------------------------------------------------------------

  else if (

      m == MODE_TRACK ||

      m == MODE_TRACKM

  ) {

    int x =

        100 +

        int(
            (now / 60) % 24
        );

    oled.drawHLine(
        98, 46, 28
    );

    oled.drawVLine(
        98, 40, 7
    );

    oled.drawVLine(
        125, 40, 7
    );

    oled.drawFrame(

        x - 2,

        42,

        5,

        4
    );
  }

  // --------------------------------------------------------------------------
  // PID TUNING ICON
  // --------------------------------------------------------------------------

  else if (m == MODE_PID) {

    oled.drawHLine(
        101, 35, 24
    );

    oled.drawHLine(
        101, 41, 24
    );

    oled.drawHLine(
        101, 47, 24
    );

    int kpX =

        104 +

        int(
            (now / 150) % 15
        );

    oled.drawBox(
        kpX, 33, 4, 5
    );

    oled.drawBox(
        110, 39, 4, 5
    );

    oled.drawBox(
        119, 45, 4, 5
    );
  }

  // --------------------------------------------------------------------------
  // BALANCE / SWING ICON
  // --------------------------------------------------------------------------

  else {

    float a =

        sinf(
            float(now % 2400)
            * 0.002618f
        ) *

        (
            m == MODE_BAL

            ? 0.28f

            : 2.6f
        );

    int x = 114;

    int y = 46;

    oled.drawFrame(
        x - 7,
        y - 2,
        15,
        4
    );

    int tx =

        x +

        int(
            roundf(
                12 * sinf(a)
            )
        );

    int ty =

        y -

        int(
            roundf(
                12 * cosf(a)
            )
        );

    oled.drawLine(
        x, y, tx, ty
    );

    oled.drawDisc(
        tx, ty, 2
    );
  }

  // --------------------------------------------------------------------------
  // MENU STATUS
  // --------------------------------------------------------------------------

  const char *message =

      d.status

      ? d.status

      : "SELECT MODE";

  snprintf(

      b,

      sizeof(b),

      "%.19s",

      message
  );

  oled.drawStr(
      0, 41, b
  );

  // --------------------------------------------------------------------------
  // SIX MENU INDICATORS
  // --------------------------------------------------------------------------

  int dotWidth = 9;

  int dotSpacing = 12;

  int startX =

      (
          128 -

          (
              MODE_COUNT *
              dotSpacing - 3
          )
      ) / 2;

  for (
      int i = 0;
      i < MODE_COUNT;
      ++i
  ) {

    int dotX =

        startX +

        i * dotSpacing;

    if (i == m) {

      oled.drawBox(

          dotX,

          49,

          dotWidth,

          3
      );

    } else {

      oled.drawFrame(

          dotX,

          49,

          dotWidth,

          3
      );
    }
  }

  drawFooter(
      "STOP:NEXT START:SELECT"
  );
}

// ============================================================================
// 04. ANGLE CALIBRATION DISPLAY
// ============================================================================

static void drawCalibration(
    const Data &d
) {

  static const char *targets[] = {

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

  char b[64];

  snprintf(

      b,

      sizeof(b),

      "CAL SUDUT %u/%d MOTOR OFF",

      unsigned(d.step),

      CAL_STEPS
  );

  drawHeader(b);

  if (

      d.step >= 1 &&

      d.step <= CAL_STEPS

  ) {

    oled.drawStr(

        0,

        22,

        targets[d.step]
    );
  }

  // ADC DMA belum valid.

  if (!d.adcDataOK) {

    snprintf(

        b,

        sizeof(b),

        "%s",

        d.adcOverflow

        ? "ADC DMA OVERFLOW"

        : "WAIT ADC DMA"
    );

  } else {

    snprintf(

        b,

        sizeof(b),

        "ADC:%d %s",

        d.adc,

        d.adcOK

        ? "OK"

        : "CLIP/BUTA"
    );
  }

  oled.drawStr(
      0, 33, b
  );

  if (
      d.step > 1 &&
      d.adcDataOK
  ) {

    snprintf(

        b,

        sizeof(b),

        "ADC0:%ld d:%+ld",

        long(d.draft.adc[0]),

        long(
            d.adc -
            d.draft.adc[0]
        )
    );

  } else {

    snprintf(

        b,

        sizeof(b),

        "Tahan pendulum diam"
    );
  }

  oled.drawStr(
      0, 43, b
  );

  float progress =

      100.0f *

      (
          d.step > 0
          ? d.step - 1
          : 0
      ) /

      CAL_STEPS;

  drawProgress(

      0,

      48,

      128,

      5,

      progress
  );

  if (

      d.calWhy &&

      d.status == d.calWhy

  ) {

    snprintf(

        b,

        sizeof(b),

        "! %.22s",

        d.calWhy
    );

    oled.drawStr(
        0, 63, b
    );

  } else {

    oled.drawStr(

        0,

        63,

        d.step == CAL_STEPS

        ? "START:SAVE STOP:CANCEL"

        : "START:OK STOP:CANCEL"
    );
  }
}

// ============================================================================
// 05. NVS SAVING DISPLAY
// ============================================================================

static void drawSaving(
    bool pid,
    uint32_t now
) {

  drawHeader(

      pid

      ? "PID PARAMETER MEMORY"

      : "CALIBRATION MEMORY"
  );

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

  oled.drawFrame(

      0,

      47,

      128,

      6
  );

  oled.drawBox(

      1 +

      int(
          (now / 30) % 100
      ),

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
// 06. PID TUNING DISPLAY
// ============================================================================

static void drawPidTuning(
    const Data &d
) {

  char b[48];

  drawHeader(
      "PID TUNING | MOTOR OFF"
  );

  float values[] = {

    d.pidKp,

    d.pidKi,

    d.pidKd
  };

  const char *names[] = {

    "KP",

    "KI",

    "KD"
  };

  for (
      int i = 0;
      i < PID_FIELD_COUNT;
      ++i
  ) {

    int y =

        22 +

        i * 11;

    if (d.pidField == i) {

      oled.drawBox(

          0,

          y - 8,

          128,

          10
      );

      oled.setDrawColor(0);
    }

    snprintf(

        b,

        sizeof(b),

        "%s %s : %.1f",

        d.pidField == i

        ? ">"

        : " ",

        names[i],

        double(values[i])
    );

    oled.drawStr(

        2,

        y,

        b
    );

    oled.setDrawColor(1);
  }

  oled.drawHLine(
      0, 47, 128
  );

  if (
      d.status &&
      (
          !strcmp(
              d.status,
              "PID SAVE FAIL"
          ) ||

          !strcmp(
              d.status,
              "PID INVALID"
          )
      )
  ) {

    oled.drawStr(

        0,

        54,

        d.status
    );

  } else {

    oled.drawStr(

        0,

        54,

        "START:+ STOP:- BOTH:X"
    );
  }

  oled.drawStr(

      0,

      63,

      "HOLD START:> STOP:SAVE"
  );
}

// ============================================================================
// 07. RIGHT END REFERENCE CONFIRMATION
// ============================================================================

static void drawConfirm(
    const Data &d
) {

  char b[64];

  bool rightReference =

      d.menu == MODE_BAL ||

      d.menu == MODE_SWING;

  // --------------------------------------------------------------------------
  // BALANCE / SWING RIGHT REFERENCE
  // --------------------------------------------------------------------------

  if (rightReference) {

    drawHeader(

        d.menu == MODE_SWING

        ? "SWING UP | RIGHT REF"

        : "BALANCE | RIGHT REF"
    );

    oled.drawStr(

        0,

        20,

        "Geser cart ke KANAN"
    );

    oled.drawStr(

        0,

        29,

        "Tepat di ujung kalibrasi"
    );

    snprintf(

        b,

        sizeof(b),

        "Span:%ld Cnt:%d",

        long(d.savedSpan),

        d.count
    );

    oled.drawStr(
        0, 38, b
    );

    bool hardwareReady =

        d.adcDataOK &&

        d.encOK &&

        d.timerOK &&

        d.timingStable &&

        !d.motorOn;

    if (!hardwareReady) {

      snprintf(

          b,

          sizeof(b),

          "%s",

          d.motorOn

          ? motorStatus(d)

          : hardwareStatus(d)
      );

    } else if (

        d.status &&

        strcmp(
            d.status,
            "SET RIGHT END"
        ) != 0 &&

        strcmp(
            d.status,
            "WAIT TIMING"
        ) != 0 &&

        strcmp(
            d.status,
            "WAIT ADC DMA"
        ) != 0

    ) {

      snprintf(

          b,

          sizeof(b),

          "%.24s",

          d.status
      );

    } else {

      snprintf(

          b,

          sizeof(b),

          "Lepas tangan dari rel!"
      );
    }

    oled.drawStr(
        0, 50, b
    );

    drawFooter(
        "START:HOME STOP:BATAL"
    );

    return;
  }

  // --------------------------------------------------------------------------
  // LEGACY AUTOMATIC TRACK
  // --------------------------------------------------------------------------

  drawHeader(
      "UKUR TRACK | SIAP GERAK"
  );

  oled.drawStr(

      0,

      21,

      "Cart cari ujung KIRI"
  );

  oled.drawStr(

      0,

      30,

      d.savedSpan > 0

      ? "lalu TENGAH"

      : "lalu KANAN dan TENGAH"
  );

  oled.drawStr(

      0,

      39,

      "Pendulum tergantung"
  );

  oled.drawStr(

      0,

      48,

      "Jauhkan tangan dari rel"
  );

  drawFooter(
      "START:YA STOP:BATAL"
  );
}

// ============================================================================
// 08. MANUAL TRACK DISPLAY
// ============================================================================

static void drawTrackManual(
    const Data &d
) {

  char b[64];

  snprintf(

      b,

      sizeof(b),

      "TRACK MANUAL %u/2",

      unsigned(d.step)
  );

  drawHeader(b);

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

      d.encOK

      ? ""

      : " ENC!"
  );

  oled.drawStr(
      0, 42, b
  );

  snprintf(

      b,

      sizeof(b),

      "%.24s",

      d.status

      ? d.status

      : "-"
  );

  oled.drawStr(
      0, 51, b
  );

  drawFooter(

      d.step == 1

      ? "START:SIMPAN KIRI"

      : "START:SIMPAN KANAN"
  );
}

// ============================================================================
// 09. AUTOMATIC TRACK DISPLAY
// ============================================================================

static void drawTrackAutomatic(
    const Data &d,
    uint32_t now
) {

  char b[64];

  drawHeader(
      "UKUR TRACK OTOMATIS"
  );

  const char *message =

      d.trackStep == T_LEFT

      ? "1/2 Cari ujung KIRI"

      : (

          d.trackStep == T_PAUSE

          ? "Ujung KIRI ketemu"

          : "2/2 Cari ujung KANAN"
        );

  oled.drawStr(
      0, 21, message
  );

  snprintf(

      b,

      sizeof(b),

      "Cnt:%d PWM:%+d",

      d.count,

      d.pwm
  );

  oled.drawStr(
      0, 31, b
  );

  oled.drawHLine(

      4,

      42,

      120
  );

  oled.drawVLine(

      4,

      37,

      6
  );

  oled.drawVLine(

      123,

      37,

      6
  );

  int cx =

      d.trackStep == T_LEFT

      ? 64 - int(
          (now / 15) % 56
        )

      : 8 + int(
          (now / 15) % 112
        );

  oled.drawBox(

      cx - 3,

      38,

      7,

      4
  );

  oled.drawStr(

      0,

      52,

      "Deteksi macet di ujung"
  );

  drawFooter(
      "STOP:BATAL"
  );
}

// ============================================================================
// 10. HOMING DISPLAY
// ============================================================================

static void drawHoming(
    const Data &d
) {

  char b[64];

  drawHeader(

      d.page == HOMING

      ? "KE TENGAH (HOMING)"

      : "HOMING | SETTLING"
  );

  snprintf(

      b,

      sizeof(b),

      "Span:%.0f Cnt:%d",

      double(d.span),

      d.count
  );

  oled.drawStr(
      0, 21, b
  );

  snprintf(

      b,

      sizeof(b),

      "Pos:%+.1f%% PWM:%+d",

      double(d.pos),

      d.pwm
  );

  oled.drawStr(
      0, 31, b
  );

  float progress =

      d.page == SETTLING

      ? 100.0f

      : d.homeProgress;

  progress =

      isfinite(progress)

      ? fclamp(
          progress,
          0.0f,
          100.0f
        )

      : 0.0f;

  drawProgress(

      0,

      36,

      100,

      8,

      progress
  );

  snprintf(

      b,

      sizeof(b),

      "%d%%",

      int(progress)
  );

  oled.drawStr(
      103, 43, b
  );

  if (

      !d.adcDataOK ||

      !d.encOK ||

      !d.timerOK ||

      !d.timingStable

  ) {

    snprintf(

        b,

        sizeof(b),

        "%.24s",

        hardwareStatus(d)
    );

  } else {

    snprintf(

        b,

        sizeof(b),

        "%.0fHz %s",

        double(d.controlHzActual),

        d.page == HOMING

        ? "MOVING CENTER"

        : "TUNGGU DIAM"
    );
  }

  oled.drawStr(
      0, 53, b
  );

  drawFooter(
      "STOP:CANCEL"
  );
}

// ============================================================================
// 11. HARDWARE DIAGNOSTIC DISPLAY
// ============================================================================

static void drawHardwareRows(
    const Data &d
) {

  char b[64];

  snprintf(

      b,

      sizeof(b),

      "CTRL:%.0fHz DT:%.2fms",

      double(d.controlHzActual),

      double(d.dtMs)
  );

  oled.drawStr(
      0, 17, b
  );

  if (d.adcDataOK) {

    snprintf(

        b,

        sizeof(b),

        "ADC:%d AGE:%luus",

        d.adc,

        (unsigned long)d.adcAgeUs
    );

  } else {

    snprintf(

        b,

        sizeof(b),

        "%s",

        hardwareStatus(d)
    );
  }

  oled.drawStr(
      0, 26, b
  );

  snprintf(

      b,

      sizeof(b),

      "EX:%luus JIT:%luus",

      (unsigned long)d.controlExecUs,

      (unsigned long)d.controlJitterUs
  );

  oled.drawStr(
      0, 35, b
  );
}

// ============================================================================
// 12. SWING UP DISPLAY
// ============================================================================

static void drawSwing(
    const Data &d,
    uint32_t now
) {

  char b[64];

  bool moving =

      d.page == SWINGING;

  drawHeader(

      moving

      ? "SWING UP | RUNNING"

      : "SWING UP | MONITOR"
  );

  // Tampilan bergantian:
  // - data pendulum
  // - diagnostik hardware

  bool showHardware =

      (now / 2000u) % 3u == 2u;

  if (showHardware) {

    snprintf(

        b,

        sizeof(b),

        "CTRL:%.0fHz DT:%.2fms",

        double(d.controlHzActual),

        double(d.dtMs)
    );

    oled.drawStr(
        0, 21, b
    );

    snprintf(

        b,

        sizeof(b),

        "ADC:%s ENC:%s T:%s",

        d.adcDataOK
        ? "OK"
        : "!",

        d.encOK
        ? "OK"
        : "!",

        d.timingStable
        ? "OK"
        : "!"
    );

    oled.drawStr(
        0, 31, b
    );

    snprintf(

        b,

        sizeof(b),

        "HW:%+d DUTY:%.1f%%",

        d.pwmHardware,

        double(d.pwmDutyPct)
    );

    oled.drawStr(
        0, 41, b
    );

  } else {

    // ------------------------------------------------------------------------
    // ANGLE AND ANGULAR VELOCITY
    // ------------------------------------------------------------------------

    if (d.thetaOK) {

      snprintf(

          b,

          sizeof(b),

          "A:%+.1f W:%+.0f",

          double(d.theta),

          double(d.omega)
      );

    } else if (!d.adcDataOK) {

      snprintf(

          b,

          sizeof(b),

          "ADC DMA INVALID"
      );

    } else {

      snprintf(

          b,

          sizeof(b),

          "A:BUTA ADC:%d",

          d.adc
      );
    }

    oled.drawStr(
        0, 21, b
    );

    // ------------------------------------------------------------------------
    // CART POSITION AND ENERGY
    // ------------------------------------------------------------------------

    if (d.referenced) {

      snprintf(

          b,

          sizeof(b),

          "X:%+.1f E:%.2f #%u",

          double(d.pos),

          double(
              d.thetaOK
              ? d.energy
              : 0.0f
          ),

          unsigned(d.swAttempts)
      );

    } else {

      snprintf(

          b,

          sizeof(b),

          "X:-- REF INVALID"
      );
    }

    oled.drawStr(
        0, 31, b
    );

    // ------------------------------------------------------------------------
    // PWM STATUS
    // ------------------------------------------------------------------------

    if (d.swingMapOK) {

      snprintf(

          b,

          sizeof(b),

          "PWM:%+d DUTY:%.1f%%",

          d.pwm,

          double(d.pwmDutyPct)
      );

    } else {

      snprintf(

          b,

          sizeof(b),

          "MAP:%.20s",

          d.mapWhy

          ? d.mapWhy

          : "-"
      );
    }

    oled.drawStr(
        0, 41, b
    );
  }

  // --------------------------------------------------------------------------
  // SWING SYSTEM STATUS
  // --------------------------------------------------------------------------

  const char *message;

  if (moving) {

    message = d.status;

  } else if (d.motorOn) {

    message = motorStatus(d);

  } else if (d.ready) {

    message = "READY - START";

  } else if (

      !d.adcDataOK ||

      !d.encOK ||

      !d.timerOK ||

      !d.timingStable

  ) {

    message =

        (now / 1200u) % 2u

        ? hardwareStatus(d)

        : d.status;

  } else {

    message =

        (now / 1200u) % 2u

        ? d.reason

        : d.status;
  }

  snprintf(

      b,

      sizeof(b),

      "%.24s",

      message

      ? message

      : "-"
  );

  oled.drawStr(
      0, 51, b
  );

  drawFooter(

      moving

      ? "STOP:CANCEL"

      : "STOP:BACK START:RUN"
  );
}

// ============================================================================
// 13. BALANCE SENSOR ROWS
// ============================================================================

static void drawBalanceSensors(
    const Data &d,
    bool running
) {

  char b[64];

  char a[24];

  char x[24];

  if (d.adcDataOK) {

    snprintf(

        b,

        sizeof(b),

        "ADC:%d Cnt:%d%s",

        d.adc,

        d.count,

        d.encOK

        ? ""

        : "!"
    );

  } else {

    snprintf(

        b,

        sizeof(b),

        "ADC INVALID Cnt:%d",

        d.count
    );
  }

  oled.drawStr(
      0, 17, b
  );

  // --------------------------------------------------------------------------
  // PENDULUM ANGLE
  // --------------------------------------------------------------------------

  if (d.thetaOK) {

    snprintf(

        a,

        sizeof(a),

        "A:%+.1fdeg",

        double(

            running || !d.rawOK

            ? d.theta

            : d.rawTheta
        )
    );

  } else {

    snprintf(

        a,

        sizeof(a),

        "A:%s",

        !d.calibrated

        ? "--"

        : (

            !d.adcDataOK

            ? "DMA!"

            : (

                !d.adcOK

                ? "CLIP"

                : "OUT"
              )
          )
    );
  }

  // --------------------------------------------------------------------------
  // CART POSITION
  // --------------------------------------------------------------------------

  if (d.referenced) {

    snprintf(

        x,

        sizeof(x),

        "X:%+.1f%%",

        double(d.pos)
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

  oled.drawStr(
      0, 26, b
  );

  // --------------------------------------------------------------------------
  // PENDULUM ANGULAR VELOCITY
  // --------------------------------------------------------------------------

  if (d.thetaOK) {

    snprintf(

        a,

        sizeof(a),

        "W:%+.0f",

        double(d.omega)
    );

  } else {

    snprintf(

        a,

        sizeof(a),

        "W:--"
    );
  }

  // --------------------------------------------------------------------------
  // CART VELOCITY
  // --------------------------------------------------------------------------

  if (d.referenced) {

    snprintf(

        x,

        sizeof(x),

        "V:%+.1f%%/s",

        double(d.vel)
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

  oled.drawStr(
      0, 35, b
  );
}

// ============================================================================
// 14. BALANCE PID PARAMETER ROWS
// ============================================================================

static void drawBalanceParams(
    const Data &d,
    const Params &p
) {

  char b[64];

  snprintf(

      b,

      sizeof(b),

      "KP:%.0f KI:%.1f KD:%.1f",

      double(p.kp),

      double(p.ki),

      double(p.kd)
  );

  oled.drawStr(
      0, 17, b
  );

  snprintf(

      b,

      sizeof(b),

      "PKP:%.3f PKD:%.3f",

      double(p.posKp),

      double(p.posKd)
  );

  oled.drawStr(
      0, 26, b
  );

  snprintf(

      b,

      sizeof(b),

      "FRIC:%.0f TRIM:%+.1f",

      double(p.fricPwm),

      double(d.trim)
  );

  oled.drawStr(
      0, 35, b
  );
}

// ============================================================================
// 15. BALANCE DISPLAY
// ============================================================================

static void drawBalance(
    const Data &d,
    const Params &p,
    uint32_t now
) {

  char b[64];

  bool running =

      d.page == BALANCING;

  bool swing =

      d.menu == MODE_SWING;

  // --------------------------------------------------------------------------
  // INVERTED HEADER
  // --------------------------------------------------------------------------

  oled.drawBox(
      0, 0, 128, 9
  );

  oled.setDrawColor(0);

  oled.drawStr(

      2,

      7,

      running

      ? (

          swing

          ? "SWING->BALANCE"

          : "BALANCE | RUNNING"
        )

      : "BALANCE | MONITOR"
  );

  oled.setDrawColor(1);

  // --------------------------------------------------------------------------
  // ALTERNATING DATA PAGES
  // --------------------------------------------------------------------------
  //
  // Page 0 : Sensor data
  // Page 1 : PID parameters
  // Page 2 : Hardware diagnostics
  //
  // Tidak memerlukan tombol tambahan.
  // --------------------------------------------------------------------------

  uint32_t infoPage =

      (now / 2000u) % 3u;

  if (infoPage == 0) {

    drawBalanceSensors(

        d,

        running
    );

  } else if (infoPage == 1) {

    drawBalanceParams(

        d,

        p
    );

  } else {

    drawHardwareRows(d);
  }

  // --------------------------------------------------------------------------
  // PWM OUTPUT
  // --------------------------------------------------------------------------

  if (running) {

    if (infoPage == 2) {

      snprintf(

          b,

          sizeof(b),

          "HW:%+d DUTY:%.1f%%",

          d.pwmHardware,

          double(d.pwmDutyPct)
      );

    } else {

      snprintf(

          b,

          sizeof(b),

          "PWM:%+d A*:%.1f",

          d.pwm,

          double(d.angleTarget)
      );
    }

  } else {

    snprintf(

        b,

        sizeof(b),

        "PWM:%d %s",

        d.pwm,

        motorStatus(d)
    );
  }

  oled.drawStr(
      0, 44, b
  );

  // --------------------------------------------------------------------------
  // BALANCE STATE MESSAGE
  // --------------------------------------------------------------------------

  if (running) {

    if (
        swing &&
        d.swAttempts
    ) {

      snprintf(

          b,

          sizeof(b),

          "BALANCE (COBA #%u)",

          unsigned(d.swAttempts)
      );

    } else {

      snprintf(

          b,

          sizeof(b),

          "PID ACTIVE %.0fHz",

          double(d.controlHzActual)
      );
    }

  } else if (d.motorOn) {

    snprintf(

        b,

        sizeof(b),

        "%s",

        motorStatus(d)
    );

  } else if (d.ready) {

    snprintf(

        b,

        sizeof(b),

        "READY: START"
    );

  } else if (

      !d.adcDataOK ||

      !d.encOK ||

      !d.timerOK ||

      !d.timingStable

  ) {

    const char *message =

        (now / 1200u) % 2u

        ? hardwareStatus(d)

        : d.status;

    snprintf(

        b,

        sizeof(b),

        "%.24s",

        message

        ? message

        : "-"
    );

  } else if (
      (now / 1200u) % 2u == 0
  ) {

    snprintf(

        b,

        sizeof(b),

        "%.24s",

        d.status

        ? d.status

        : "-"
    );

  } else {

    snprintf(

        b,

        sizeof(b),

        "WAIT: %.18s",

        d.reason

        ? d.reason

        : "-"
    );
  }

  oled.drawStr(
      0, 53, b
  );

  drawFooter(

      running

      ? "STOP:MONITOR"

      : "STOP:BACK START:RUN"
  );
}

// ============================================================================
// 16. MAIN DISPLAY ROUTER
// ============================================================================

void drawDisplay(
    const Data &d,
    const Params &p,
    uint32_t now,
    uint32_t age
) {

  oled.clearBuffer();

  oled.setDrawColor(1);

  oled.setFont(
      u8g2_font_5x7_tf
  );

  switch (d.page) {

    // ------------------------------------------------------------------------
    // MENU
    // ------------------------------------------------------------------------

    case MENU:

      drawMenu(
          d,
          now,
          age
      );

      break;

    // ------------------------------------------------------------------------
    // ANGLE CALIBRATION
    // ------------------------------------------------------------------------

    case CAL_ANGLE:

      drawCalibration(d);

      break;

    // ------------------------------------------------------------------------
    // CALIBRATION SAVING
    // ------------------------------------------------------------------------

    case SAVING:

      drawSaving(
          false,
          now
      );

      break;

    // ------------------------------------------------------------------------
    // PID TUNING
    // ------------------------------------------------------------------------

    case PID_TUNE:

      drawPidTuning(d);

      break;

    // ------------------------------------------------------------------------
    // PID SAVING
    // ------------------------------------------------------------------------

    case PID_SAVING:

      drawSaving(
          true,
          now
      );

      break;

    // ------------------------------------------------------------------------
    // RIGHT END CONFIRMATION
    // ------------------------------------------------------------------------

    case CONFIRM:

      drawConfirm(d);

      break;

    // ------------------------------------------------------------------------
    // MANUAL TRACK
    // ------------------------------------------------------------------------

    case TRACKM:

      drawTrackManual(d);

      break;

    // ------------------------------------------------------------------------
    // AUTOMATIC TRACK
    // ------------------------------------------------------------------------

    case TRACK:

      drawTrackAutomatic(
          d,
          now
      );

      break;

    // ------------------------------------------------------------------------
    // HOMING AND SETTLING
    // ------------------------------------------------------------------------

    case HOMING:

    case SETTLING:

      drawHoming(d);

      break;

    // ------------------------------------------------------------------------
    // SWING UP
    // ------------------------------------------------------------------------

    case SWINGING:

      drawSwing(
          d,
          now
      );

      break;

    // ------------------------------------------------------------------------
    // BALANCE RUNNING
    // ------------------------------------------------------------------------

    case BALANCING:

      drawBalance(
          d,
          p,
          now
      );

      break;

    // ------------------------------------------------------------------------
    // LIVE MONITOR
    // ------------------------------------------------------------------------

    case LIVE:

      if (d.menu == MODE_SWING) {

        drawSwing(
            d,
            now
        );

      } else {

        drawBalance(
            d,
            p,
            now
        );
      }

      break;

    default:

      drawHeader(
          "DISPLAY STATE ERROR"
      );

      oled.drawStr(

          0,

          30,

          "STOP SYSTEM"
      );

      break;
  }

  oled.setDrawColor(1);

  oled.sendBuffer();
}
