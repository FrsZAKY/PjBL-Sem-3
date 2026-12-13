
#include "tasks.h"
#include "controller.h"
#include "motor.h"
#include "display.h"
#include "params.h"
#include "calibration.h"
#include "utils.h"

#include <Wire.h>
#include <math.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <stdio.h>

// ============================================================================
// GLOBAL FREERTOS RESOURCES
// ============================================================================

QueueHandle_t telemetry = nullptr;
QueueHandle_t commands = nullptr;
QueueHandle_t bootQueue = nullptr;

QueueHandle_t saveQueue = nullptr;
QueueHandle_t saveResultQueue = nullptr;
QueueHandle_t telemQueue = nullptr;
QueueHandle_t paramQueue = nullptr;

TaskHandle_t controlHandle = nullptr;

SemaphoreHandle_t flashLock = nullptr;

// ============================================================================
// CORE 1 - ADC, PCNT, BUTTON, CONTROLLER, PWM
// TARGET: 500 Hz / 2 ms
// ============================================================================

void controlInit(ControlCtx &x) {

  static Controller controller;

  x.c = &controller;

  BootInfo boot = {};

  // Motor OFF selama proses boot NVS
  xQueueReceive(
      bootQueue,
      &boot,
      portMAX_DELAY
  );

  x.c->init(boot);

  x.wake = xTaskGetTickCount();

  x.prevUs = micros();

  x.nextTelemUs = x.prevUs;

  xTaskDelayUntil(
      &x.wake,
      pdMS_TO_TICKS(SAMPLE_MS)
  );
}

// ============================================================================
// REAL-TIME CONTROL STEP
// ============================================================================

void controlStep(ControlCtx &x) {

  Controller &c = *x.c;

  uint32_t now = micros();
  uint32_t ms = millis();

  // ==========================================================================
  // ACTUAL SAMPLING INTERVAL
  // ==========================================================================

  uint32_t interval = now - x.prevUs;

  float dt = interval * 1e-6f;

  x.prevUs = now;

  uint32_t jitter = interval > SAMPLE_US

      ? interval - SAMPLE_US
      : SAMPLE_US - interval;

  if (jitter > x.jitterMaxUs)
    x.jitterMaxUs = jitter;

  // ==========================================================================
  // FLASH / NVS INTERLOCK
  // ==========================================================================

  // Flash hanya boleh ditulis saat motor idle.
  // Jangan menjalankan START ketika flashLock dipegang Core 0.

  if (xSemaphoreTake(flashLock, 0) != pdTRUE) {

    motorCoast();

    x.wake = xTaskGetTickCount();

    xTaskDelayUntil(
        &x.wake,
        pdMS_TO_TICKS(SAMPLE_MS)
    );

    return;
  }

  // ==========================================================================
  // BUTTON AND EMERGENCY STOP
  // ==========================================================================

  bool startRaw = digitalRead(BTN_START) == LOW;
  bool stopRaw = digitalRead(BTN_STOP) == LOW;

  bool serialStop =
      ulTaskNotifyTake(pdTRUE, 0) > 0;

  bool wasMotion = c.motionPage();

  // Rem segera sebelum membaca sensor
  if ((stopRaw || serialStop) && wasMotion)
    motorDrive(0);

  x.startBtn.update(startRaw, ms);
  x.stopBtn.update(stopRaw, ms);

  // Tombol harus dilepas dahulu setelah boot
  if (!x.armed &&
      !startRaw &&
      !stopRaw &&
      !x.startBtn.down &&
      !x.stopBtn.down &&
      ms >= DEBOUNCE_MS) {

    x.armed = true;
  }

  // ==========================================================================
  // COMMAND PROCESSING
  // ==========================================================================

  char cmd = 0;

  xQueueReceive(commands, &cmd, 0);

  // STOP mendapat prioritas tertinggi
  if (serialStop ||

      (stopRaw &&
       c.d.page != MENU &&
       !x.blocked) ||

      (stopRaw &&
       startRaw &&
       !x.blocked)) {

    cmd = 'S';

    x.blocked = true;

    x.startPending = false;
    x.stopPending = false;

    xQueueReset(commands);

  } else if (x.blocked) {

    if (cmd != 'S')
      cmd = 0;

    x.startPending = false;
    x.stopPending = false;

    if (!startRaw &&
        !stopRaw &&
        !x.startBtn.down &&
        !x.stopBtn.down) {

      x.blocked = false;
    }

  } else if (x.armed) {

    if (x.startBtn.pressed &&
        !stopRaw &&
        !x.stopBtn.down) {

      x.startPending = true;
    }

    if (x.stopBtn.pressed &&
        c.d.page == MENU &&
        !startRaw &&
        !x.startBtn.down) {

      x.stopPending = true;
    }

    if (x.stopBtn.released &&
        x.stopPending) {

      x.stopPending = false;

      cmd = 'N';
    }

    if (x.startBtn.released &&
        x.startPending) {

      x.startPending = false;

      if (!stopRaw && !x.stopBtn.down)
        cmd = 'A';
    }

    if (stopRaw || x.stopBtn.down) {

      x.startPending = false;

      if (cmd != 'S')
        cmd = 0;
    }

  } else if (cmd != 'S') {

    cmd = 0;
  }

  // ==========================================================================
  // SENSOR ACQUISITION
  // ==========================================================================

  Sample s = {};

  // ADC 16 sampel - trimmed mean
  s.adc = readADC();

  // Hardware PCNT encoder
  s.encOK =
      pcnt_unit_get_count(
          encoder,
          &s.count
      ) == ESP_OK;

  s.dt = dt;
  s.ms = ms;

  // Validasi interval sampling
  s.timingOK =
      dt >= DT_MIN &&
      dt <= DT_MAX;

  if (!s.timingOK)
    ++x.timingFaults;

  // Limit switch opsional
  s.limitL =
      LIMIT_L >= 0 &&
      digitalRead(LIMIT_L) == LOW;

  s.limitR =
      LIMIT_R >= 0 &&
      digitalRead(LIMIT_R) == LOW;

  // ==========================================================================
  // LIVE PARAMETER UPDATE
  // ==========================================================================

  Params np;

  if (xQueueReceive(
          paramQueue,
          &np,
          0
      ) == pdTRUE) {

    c.setParams(np);
  }

  // ==========================================================================
  // NVS CALIBRATION RESULT
  // ==========================================================================

  StorageResult result = {};

  if (xQueueReceive(
          saveResultQueue,
          &result,
          0
      ) == pdTRUE) {

    c.saved(result);

    cmd = 0;
  }

  // ==========================================================================
  // MAIN CONTROLLER EXECUTION
  // ==========================================================================

  c.tick(s, cmd);

  // ==========================================================================
  // CALIBRATION SAVE REQUEST
  // ==========================================================================

  if (c.saveRequested) {

    c.saveRequested = false;

    if (xQueueSend(
            saveQueue,
            &c.d.draft,
            0
        ) != pdTRUE) {

      c.d.page = MENU;

      c.d.status = "SAVE QUEUE ERROR";
    }
  }

  // ==========================================================================
  // FINAL STOP VALIDATION
  // ==========================================================================

  bool stopHeld =
      stopRaw ||
      serialStop ||
      digitalRead(BTN_STOP) == LOW;

  if (stopHeld && c.motionPage())
    c.stop();

  // ==========================================================================
  // CONTROL DEADLINE PROTECTION
  // ==========================================================================

  // Tolak output lama apabila perhitungan
  // sudah melampaui periode kontrol.

  if (uint32_t(micros() - now) >= SAMPLE_US &&
      c.motionPage()) {

    ++x.overruns;

    c.fail("CONTROL DEADLINE");
  }

  // ==========================================================================
  // MOTOR OUTPUT - 11-BIT PWM
  // ==========================================================================

  bool active = c.motorActive(ms);

  if (!active) {

    c.d.pwm = 0;

    motorCoast();

  } else if (stopHeld || !c.motionPage()) {

    c.d.pwm = 0;

    // Active brake
    if (!motorDrive(0)) {

      c.fail("PWM BRAKE FAIL");

      active = false;
    }

  } else if (!motorDrive(

      c.preciseValid

          ? c.precisePwm
          : float(c.d.pwm)

  )) {

    // PWM hardware gagal diterapkan
    c.fail("PWM OUTPUT FAIL");

    motorCoast();

    active = false;
  }

  c.d.motorOn = active;

  // ==========================================================================
  // INDEPENDENT TELEMETRY SCHEDULER
  // ==========================================================================

  // Control: 2 ms / 500 Hz
  // Telemetry: 5 ms / rata-rata 200 Hz
  //
  // Interval telemetry bergantian 4 dan 6 ms.
  // Timestamp aktual tetap dikirim.

  if (telemQueue &&
      int32_t(now - x.nextTelemUs) >= 0) {

    uint32_t behind =
        now - x.nextTelemUs;

    x.nextTelemUs +=

        (behind / TELEM_US + 1u) *
        TELEM_US;

    TelemRow r = {};

    r.seq = x.seq;
    r.us = now;

    r.page = c.d.page;
    r.menu = c.d.menu;
    r.phase = c.d.swPhase;

    r.flags =

        (c.d.thetaOK ? F_THETA : 0) |
        (c.d.rawOK ? F_RAW : 0) |
        (c.d.referenced ? F_REF : 0) |
        (s.encOK ? F_ENC : 0) |
        (s.timingOK ? F_TIME : 0) |
        (c.d.calibrated ? F_CAL : 0) |
        (c.d.trackOK ? F_TRACK : 0) |
        (active ? F_MOTOR : 0);

    r.adc = s.adc;
    r.count = s.count;

    r.pwm = c.d.pwm;
    r.exc = c.d.exc;

    r.theta = c.d.thetaOK

        ? c.d.theta
        : NAN;

    r.omega = c.d.omega;

    r.raw = c.d.rawOK

        ? c.d.rawTheta
        : NAN;

    r.pos = c.d.pos;
    r.vel = c.d.vel;

    r.u = c.d.rawPWM;
    r.target = c.d.angleTarget;

    r.energy = c.d.energy;

    r.dtMs = c.d.dtMs;

    if (xQueueSend(
            telemQueue,
            &r,
            0
        ) != pdTRUE) {

      ++x.dropped;
    }

    ++x.seq;
  }

  // ==========================================================================
  // REAL-TIME PERFORMANCE DIAGNOSTICS
  // ==========================================================================

  uint32_t elapsed = micros() - now;

  if (elapsed > x.execMaxUs)
    x.execMaxUs = elapsed;

  c.d.execMaxUs = x.execMaxUs;
  c.d.jitterMaxUs = x.jitterMaxUs;

  c.d.overruns = x.overruns;
  c.d.timingFaults = x.timingFaults;

  c.d.telemDropped = x.dropped;

  // Kirim data terbaru ke Core 0
  xQueueOverwrite(
      telemetry,
      &c.d
  );

  // Lepaskan interlock NVS
  xSemaphoreGive(flashLock);

  // ==========================================================================
  // PERIODIC FREERTOS SCHEDULING
  // ==========================================================================

  if (xTaskDelayUntil(
          &x.wake,
          pdMS_TO_TICKS(SAMPLE_MS)
      ) == pdFALSE) {

    ++x.overruns;

    // Hindari catch-up tanpa jeda.
    // Berhenti apabila deadline terlewat saat motor bergerak.

    if (c.motionPage()) {

      c.fail("SCHEDULE DEADLINE");

      motorDrive(0);
    }

    x.wake = xTaskGetTickCount();

    xTaskDelayUntil(
        &x.wake,
        pdMS_TO_TICKS(SAMPLE_MS)
    );
  }
}

// ============================================================================
// CORE 1 TASK
// ============================================================================

void controlTask(void *) {

  static ControlCtx x;

  controlInit(x);

  for (;;)
    controlStep(x);
}

// ============================================================================
// CORE 0 - NVS, OLED, SERIAL
// PROTOCOL FOR pendulum_monitor.py
//
// D,... : telemetry (200 Hz average)
// S,... : status (5 Hz)
// P,... : parameters
// C,... : calibration
// T,... : track
// E,... : fault
// I,... : information
// ============================================================================

// ============================================================================
// PRINT PARAMETERS
// ============================================================================

void printParams(const Params &p) {

  char b[640];

  int n = snprintf(
      b,
      sizeof(b),
      "P"
  );

  for (
      int i = 0;
      i < PTAB_N &&
      n < int(sizeof(b)) - 24;
      ++i
  ) {

    n += snprintf(

        b + n,
        sizeof(b) - n,

        ",%s=%.4g",

        PTAB[i].name,

        double(p.*(PTAB[i].field))
    );
  }

  Serial.println(b);
}

// ============================================================================
// SERIAL COMMAND HELP
// ============================================================================

void printHelp() {

  Serial.println(
      "I,Perintah: A=pilih/start N=next S=STOP | "
      "GO BAL|SWING|TRACK|TRACKM|CAL|MENU"
  );

  Serial.println(
      "I,SET <NAMA> <NILAI> (mis. SET KD 3) | "
      "GET | SAVE (ke NVS) | DEFAULT | "
      "ZERO (nol sudut: tahan tegak) | HELP"
  );

  Serial.println(
      "I,TRIM (koreksi miring otomatis -> ZOFF, lalu SAVE) | "
      "SPAN (lebar track tersimpan) | SPAN HAPUS"
  );

  Serial.println(
      "I,D,seq,t_us,page,menu,phase,flags,adc,count,"
      "theta_deg,omega_dps,raw_deg,pos_pct,vel_pcts,"
      "pwm,u,target_deg,energy,dt_ms,exc"
  );
}

// ============================================================================
// SEND COMMAND TO CORE 1
// ============================================================================

void sendCommand(char c) {

  if (commands)
    xQueueSend(commands, &c, 0);
}

// ============================================================================
// NVS IDLE WRITE INTERLOCK
// ============================================================================

static bool beginIdleWrite(
    bool calibration = false
) {

  if (xSemaphoreTake(
          flashLock,
          0
      ) != pdTRUE) {

    return false;
  }

  Data d = {};

  bool ok =

      xQueuePeek(
          telemetry,
          &d,
          0
      ) == pdTRUE &&

      !d.motorOn &&

      (calibration

          ? d.page == SAVING

          : (d.page == MENU ||
             d.page == LIVE ||
             d.page == CONFIRM ||
             d.page == TRACKM)
      );

  if (!ok)
    xSemaphoreGive(flashLock);

  return ok;
}

// ============================================================================
// SERIAL COMMAND PROCESSING
// ============================================================================

void handleLine(
    MonitorCtx &m,
    char *line
) {

  while (*line == ' ')
    ++line;

  // Convert command to uppercase
  for (char *p = line; *p; ++p) {

    if (*p >= 'a' && *p <= 'z')
      *p -= 32;
  }

  char *tok = strtok(line, " \t");

  if (!tok)
    return;

  // ==========================================================================
  // STOP
  // ==========================================================================

  if (!strcmp(tok, "S") ||
      !strcmp(tok, "STOP")) {

    if (controlHandle) {

      xQueueReset(commands);

      xTaskNotifyGive(controlHandle);
    }

    return;
  }

  // ==========================================================================
  // START AND NEXT
  // ==========================================================================

  if (!strcmp(tok, "A") ||
      !strcmp(tok, "START")) {

    sendCommand('A');

    return;
  }

  if (!strcmp(tok, "N") ||
      !strcmp(tok, "NEXT")) {

    sendCommand('N');

    return;
  }

  // ==========================================================================
  // MODE SELECTION
  // ==========================================================================

  if (!strcmp(tok, "GO")) {

    char *w = strtok(nullptr, " \t");

    if (!w)
      return;

    if (!strcmp(w, "BAL") ||
        !strcmp(w, "BALANCE"))

      sendCommand('B');

    else if (!strcmp(w, "SWING"))

      sendCommand('W');

    else if (!strcmp(w, "TRACK"))

      sendCommand('T');

    else if (!strcmp(w, "TRACKM") ||
             !strcmp(w, "MANUAL"))

      sendCommand('K');

    else if (!strcmp(w, "CAL"))

      sendCommand('C');

    else if (!strcmp(w, "MENU"))

      sendCommand('M');

    return;
  }

  // ==========================================================================
  // ZERO ANGLE OFFSET
  // ==========================================================================

  if (!strcmp(tok, "ZERO")) {

    bool idle =

        (m.d.page == MENU ||
         m.d.page == LIVE ||
         m.d.page == CONFIRM) &&

        !m.d.motorOn;

    if (!idle) {

      Serial.println(
          "I,ZERO DITOLAK: hentikan motor dulu (STOP)"
      );

      return;
    }

    if (!m.d.thetaOK ||
        fabsf(m.d.theta) > 15.0f) {

      Serial.println(
          "I,ZERO DITOLAK: sudut tidak terbaca / "
          "lebih dari 15 deg dari tegak"
      );

      return;
    }

    if (fabsf(m.d.omega) > 25.0f) {

      Serial.println(
          "I,ZERO DITOLAK: pendulum masih bergerak, tahan diam"
      );

      return;
    }

    Params np = m.params;

    np.zoff = fclamp(

        np.zoff + m.d.theta,

        -15.0f,
        15.0f
    );

    if (!paramsValid(np)) {

      Serial.println("I,ZERO GAGAL");

      return;
    }

    m.params = np;

    xQueueOverwrite(
        paramQueue,
        &m.params
    );

    Serial.printf(

        "I,ZERO OK: ZOFF=%.2f deg "
        "(ketik SAVE agar tersimpan)\n",

        double(np.zoff)
    );

    return;
  }

  // ==========================================================================
  // SAVE AUTOMATIC TRIM TO ZOFF
  // ==========================================================================

  if (!strcmp(tok, "TRIM")) {

    bool idle =

        (m.d.page == MENU ||
         m.d.page == LIVE ||
         m.d.page == CONFIRM) &&

        !m.d.motorOn;

    if (!idle) {

      Serial.println(
          "I,TRIM DITOLAK: hentikan motor dulu (STOP)"
      );

      return;
    }

    if (fabsf(m.d.trim) < 0.05f) {

      Serial.println(
          "I,TRIM = 0: balance dulu beberapa detik"
      );

      return;
    }

    Params np = m.params;

    np.zoff = fclamp(

        np.zoff + m.d.trim,

        -15.0f,
        15.0f
    );

    if (!paramsValid(np)) {

      Serial.println("I,TRIM GAGAL");

      return;
    }

    m.params = np;

    xQueueOverwrite(
        paramQueue,
        &m.params
    );

    Serial.printf(

        "I,TRIM OK: ZOFF=%.2f deg "
        "(ketik SAVE agar tersimpan)\n",

        double(np.zoff)
    );

    return;
  }

  // ==========================================================================
  // TRACK SPAN
  // ==========================================================================

  if (!strcmp(tok, "SPAN")) {

    char *w = strtok(nullptr, " \t");

    if (w && (

        !strcmp(w, "HAPUS") ||
        !strcmp(w, "RESET") ||
        !strcmp(w, "0")

    )) {

      sendCommand('X');

      Serial.println(
          "I,Permintaan hapus SPAN dikirim; "
          "konfirmasi dengan SPAN"
      );

      return;
    }

    if (m.d.savedSpan > 0) {

      Serial.printf(

          "I,SPAN TERSIMPAN=%ld count arah=%ld "
          "(dari TRACK MANUAL)\n",

          long(m.d.savedSpan),
          long(m.d.savedSign)
      );

    } else {

      Serial.println(
          "I,BELUM ADA SPAN TERSIMPAN: "
          "lakukan TRACK MANUAL sekali"
      );
    }

    return;
  }

  // ==========================================================================
  // GET PARAMETERS
  // ==========================================================================

  if (!strcmp(tok, "GET")) {

    printParams(m.params);

    return;
  }

  // ==========================================================================
  // HELP
  // ==========================================================================

  if (!strcmp(tok, "HELP") ||
      !strcmp(tok, "?")) {

    printHelp();

    return;
  }

  // ==========================================================================
  // RESTORE DEFAULT PARAMETERS
  // ==========================================================================

  if (!strcmp(tok, "DEFAULT")) {

    m.params = defaultParams();

    xQueueOverwrite(
        paramQueue,
        &m.params
    );

    Serial.println(
        "I,PARAM DEFAULT (belum disimpan; ketik SAVE)"
    );

    printParams(m.params);

    return;
  }

  // ==========================================================================
  // SAVE PARAMETERS TO NVS
  // ==========================================================================

  if (!strcmp(tok, "SAVE")) {

    bool idle =

        m.d.page == MENU ||
        m.d.page == LIVE ||
        m.d.page == CONFIRM;

    if (!idle || m.d.motorOn) {

      Serial.println(
          "I,SAVE DITOLAK: hentikan motor dulu"
      );

      return;
    }

    if (!beginIdleWrite()) {

      Serial.println(
          "I,SAVE BUSY - TRY AGAIN"
      );

      return;
    }

    bool ok = saveParams(m.params);

    xSemaphoreGive(flashLock);

    Serial.println(

        ok

            ? "I,PARAM SAVED"
            : "I,PARAM SAVE FAIL"
    );

    return;
  }

  // ==========================================================================
  // LIVE TUNING PARAMETERS
  // ==========================================================================

  if (!strcmp(tok, "SET")) {

    char *name = strtok(nullptr, " \t=");
    char *val = strtok(nullptr, " \t=");

    int i = name

        ? findParam(name)
        : -1;

    if (i < 0 || !val) {

      Serial.println(
          "I,SET GAGAL: nama tidak dikenal"
      );

      return;
    }

    char *end = nullptr;

    float v = strtof(val, &end);

    if (end == val ||
        !isfinite(v) ||
        v < PTAB[i].lo ||
        v > PTAB[i].hi) {

      Serial.printf(

          "I,SET GAGAL: %s harus %.4g..%.4g\n",

          PTAB[i].name,

          double(PTAB[i].lo),
          double(PTAB[i].hi)
      );

      return;
    }

    if (!strcasecmp(PTAB[i].name, "ZOFF") &&
        m.d.motorOn) {

      Serial.println(
          "I,ZOFF hanya boleh diubah saat motor diam"
      );

      return;
    }

    Params np = m.params;

    np.*(PTAB[i].field) = v;

    if (!paramsValid(np)) {

      Serial.println(
          "I,SET GAGAL: kombinasi tidak valid (SSOFT<SLIM)"
      );

      return;
    }

    m.params = np;

    xQueueOverwrite(
        paramQueue,
        &m.params
    );

    printParams(m.params);

    return;
  }

  Serial.println(
      "I,PERINTAH TIDAK DIKENAL (HELP)"
  );
}

// ============================================================================
// PRINT SYSTEM STATUS
// ============================================================================

void printStatus(const Data &d) {

  char out[192];

  int len = snprintf(

      out,
      sizeof(out),

      "S,%u,%u,%d,%d,%d,%d,%d,%d,"
      "%.0f,%.1f,%.1f,%.1f,%s,%s,%s\n",

      unsigned(d.page),
      unsigned(d.menu),

      int(d.calibrated),
      int(d.trackOK),
      int(d.ready),

      int(d.mapOK),
      int(d.swingMapOK),
      int(d.bottomVisible),

      double(d.span),
      double(TRACK_MM),

      double(d.edgeLo),
      double(d.edgeHi),

      d.status ? d.status : "-",
      d.reason ? d.reason : "-",
      d.mapWhy ? d.mapWhy : "-"
  );

  if (len > 0) {

    Serial.write(

        reinterpret_cast<const uint8_t *>(out),

        size_t(

            len < int(sizeof(out))

                ? len
                : int(sizeof(out)) - 1
        )
    );
  }
}

// ============================================================================
// CORE 0 INITIALIZATION
// ============================================================================

void monitorInit(MonitorCtx &m) {

  BootInfo boot = {};

  bool migrated = false;

  // ==========================================================================
  // LOAD ANGLE CALIBRATION
  // ==========================================================================

  boot.calOK = loadAngleCal(
      boot.cal,
      migrated
  );

  // ==========================================================================
  // LOAD PID AND SWING PARAMETERS
  // ==========================================================================

  boot.params = defaultParams();

  boot.paramsNVS = loadParams(boot.params);

  // ==========================================================================
  // LOAD TRACK SPAN
  // ==========================================================================

  bool spanOK = loadSpan(
      boot.span,
      boot.spanSign
  );

  m.nvsSpan = boot.span;
  m.nvsSign = boot.spanSign;

  m.params = boot.params;

  m.d = {};

  m.d.status = "INIT";
  m.d.reason = "INIT";

  // Send boot data to Core 1
  xQueueSend(
      bootQueue,
      &boot,
      portMAX_DELAY
  );

  // ==========================================================================
  // BOOT INFORMATION
  // ==========================================================================

  Serial.println(

      boot.calOK

          ? (migrated

              ? "I,Kalibrasi sudut lama (v1) dipakai"
              : "I,Kalibrasi sudut dimuat")

          : "I,Belum ada kalibrasi sudut: jalankan CAL SUDUT"
  );

  Serial.println(

      boot.paramsNVS

          ? "I,Parameter dimuat dari NVS"
          : "I,Parameter default"
  );

  if (spanOK) {

    Serial.printf(

        "I,Lebar track tersimpan: %ld count; "
        "referensi ulang TRACK MANUAL saat boot\n",

        long(boot.span)
    );

  } else {

    Serial.println(
        "I,Belum ada lebar track tersimpan: "
        "lakukan TRACK MANUAL"
    );
  }

  // ==========================================================================
  // OLED INITIALIZATION
  // ==========================================================================

  Wire.begin(SDA_PIN, SCL_PIN);

  oled.setI2CAddress(0x3C << 1);

  oled.setBusClock(400000);

  oled.begin();

  printHelp();

  printParams(m.params);
}

// ============================================================================
// CORE 0 MONITORING STEP
// ============================================================================

void monitorStep(MonitorCtx &m) {

  // ==========================================================================
  // SAVE ANGLE CALIBRATION
  // ==========================================================================

  AngleCal request = {};

  if (xQueuePeek(

          saveQueue,
          &request,
          0

      ) == pdTRUE &&

      beginIdleWrite(true)) {

    xQueueReceive(
        saveQueue,
        &request,
        0
    );

    StorageResult result =
        saveAngleCal(request);

    xSemaphoreGive(flashLock);

    xQueueSend(

        saveResultQueue,
        &result,
        portMAX_DELAY
    );

    Serial.println(

        result.ok

            ? "I,NVS CAL SAVE OK"
            : "I,NVS CAL SAVE FAIL"
    );
  }

  uint32_t ms = millis();

  // ==========================================================================
  // SERIAL INPUT
  // ==========================================================================

  for (
      int i = 0;
      i < 128 && Serial.available();
      ++i
  ) {

    char ch = char(Serial.read());

    m.lastCharMs = ms;

    if (ch == '\n' || ch == '\r') {

      if (m.lineLen > 0) {

        m.line[m.lineLen] = 0;

        handleLine(m, m.line);

        m.lineLen = 0;
      }

    } else if (
        m.lineLen < int(sizeof(m.line)) - 1
    ) {

      m.line[m.lineLen++] = ch;
    }
  }

  // Single-character command without newline
  if (m.lineLen == 1 &&
      uint32_t(ms - m.lastCharMs) > 40) {

    m.line[1] = 0;

    handleLine(m, m.line);

    m.lineLen = 0;
  }

  // ==========================================================================
  // STREAM TELEMETRY
  // ==========================================================================

  TelemRow r;

  // Fixed buffer, tanpa malloc per baris
  char out[192];

  for (

      int n = 0;

      n < TELEM_DRAIN &&

      xQueueReceive(
          telemQueue,
          &r,
          0
      ) == pdTRUE;

      ++n

  ) {

    int len = snprintf(

        out,
        sizeof(out),

        "D,%lu,%lu,%u,%u,%u,%u,%d,%d,"
        "%.2f,%.1f,%.2f,%.2f,%.1f,%d,"
        "%.1f,%.2f,%.3f,%.2f,%d\n",

        (unsigned long)r.seq,
        (unsigned long)r.us,

        unsigned(r.page),
        unsigned(r.menu),
        unsigned(r.phase),
        unsigned(r.flags),

        r.adc,
        r.count,

        double(r.theta),
        double(r.omega),
        double(r.raw),

        double(r.pos),
        double(r.vel),

        r.pwm,

        double(r.u),
        double(r.target),
        double(r.energy),
        double(r.dtMs),

        r.exc
    );

    if (len > 0) {

      Serial.write(

          reinterpret_cast<const uint8_t *>(out),

          size_t(

              len < int(sizeof(out))

                  ? len
                  : int(sizeof(out)) - 1
          )
      );
    }
  }

  // ==========================================================================
  // RECEIVE LATEST CONTROLLER DATA
  // ==========================================================================

  if (xQueuePeek(
          telemetry,
          &m.d,
          0
      ) == pdTRUE) {

    m.gotData = true;
  }

  const Data &d = m.d;

  // ==========================================================================
  // MENU TIMING
  // ==========================================================================

  if (d.page != MENU) {

    m.lastMenu = -1;

  } else if (m.lastMenu != d.menu) {

    m.lastMenu = d.menu;

    m.menuSince = ms;
  }

  // ==========================================================================
  // SYSTEM STATUS - 5 Hz
  // ==========================================================================

  if (uint32_t(ms - m.lastStatus) >= STATUS_MS) {

    m.lastStatus = ms;

    printStatus(d);
  }

  // ==========================================================================
  // OPTIMIZED PERFORMANCE MONITORING - 1 Hz
  // ==========================================================================

  if (m.gotData &&
      uint32_t(ms - m.lastPerf) >= PERF_MS) {

    m.lastPerf = ms;

    Serial.printf(

        "I,PERF target=%luus dt=%.3fms "
        "execMax=%luus jitterMax=%luus "
        "overruns=%lu timingFaults=%lu "
        "drop=%lu heap=%lu\n",

        (unsigned long)SAMPLE_US,

        double(d.dtMs),

        (unsigned long)d.execMaxUs,
        (unsigned long)d.jitterMaxUs,

        (unsigned long)d.overruns,
        (unsigned long)d.timingFaults,

        (unsigned long)d.telemDropped,

        (unsigned long)ESP.getFreeHeap()
    );
  }

  // ==========================================================================
  // FAULT MONITORING
  // ==========================================================================

  if (d.faultSeq != m.lastFaultSeq) {

    m.lastFaultSeq = d.faultSeq;

    Serial.printf(

        "E,%lu,%lu,%s,%u,%u,"
        "%.1f,%.1f,%.1f,%.0f,%.3f,%d,%.3f\n",

        (unsigned long)d.faultSeq,
        (unsigned long)d.faultAtMs,

        d.faultWhy ? d.faultWhy : "-",

        unsigned(d.fMenu),
        unsigned(d.fPhase),

        double(d.fPos),
        double(d.fVel),

        double(d.fTheta),
        double(d.fOmega),

        double(d.fEnergy),

        d.fPwm,

        double(d.swMaxE)
    );

    if (d.faultWhy &&
        !strncmp(d.faultWhy, "TRACK", 5)) {

      Serial.println(
          "I,Tip: pakai TRACK MANUAL; "
          "referensi encoder wajib tiap boot"
      );
    }
  }

  // ==========================================================================
  // SWING RETRY MONITORING
  // ==========================================================================

  if (d.swAttempts != m.lastAttempts) {

    m.lastAttempts = d.swAttempts;

    if (d.swAttempts) {

      Serial.printf(

          "I,SWING COBA LAGI #%u: %s "
          "(pos=%.1f%% sudut=%.1f)\n",

          unsigned(d.swAttempts),

          d.swRetryWhy ? d.swRetryWhy : "-",

          double(d.rPos),
          double(d.rTheta)
      );
    }
  }

  // ==========================================================================
  // TRACK END DIAGNOSTICS
  // ==========================================================================

  if (d.tEndSeq != m.lastTEndSeq) {

    m.lastTEndSeq = d.tEndSeq;

    Serial.printf(

        "I,UJUNG %s: %s "
        "count=%d gerak=%d laju=%.0f\n",

        d.tEndStep == T_LEFT

            ? "KIRI"
            : "KANAN",

        d.tEndWhy ? d.tEndWhy : "-",

        d.tEndCount,
        d.tEndMoved,

        double(d.tEndCruise)
    );
  }

  // ==========================================================================
  // AUTOMATIC TRIM INFORMATION
  // ==========================================================================

  if (m.lastPage == BALANCING &&
      d.page != BALANCING &&
      d.page != SWINGING &&
      fabsf(d.trim) >= 0.3f) {

    Serial.printf(

        "I,TRIM OTOMATIS=%+.2f deg "
        "(nol sudut meleset; ketik TRIM lalu SAVE "
        "untuk menyimpan)\n",

        double(d.trim)
    );
  }

  m.lastPage = d.page;

  // ==========================================================================
  // SAVE OR REMOVE TRACK SPAN
  // ==========================================================================

  // Penulisan flash hanya saat motor idle.
  // Percobaan ulang maksimum sekali setiap 1000 ms.

  if (m.gotData &&

      uint32_t(ms - m.lastSpanTryMs) >= 1000 &&

      (d.savedSpan != m.nvsSpan ||
       d.savedSign != m.nvsSign) &&

      !d.motorOn &&

      (d.page == MENU ||
       d.page == LIVE ||
       d.page == CONFIRM ||
       d.page == TRACKM)) {

    bool locked = beginIdleWrite();

    bool ok = false;

    if (locked) {

      m.lastSpanTryMs = ms;

      ok = saveSpan(
          d.savedSpan,
          d.savedSign
      );

      xSemaphoreGive(flashLock);
    }

    if (ok) {

      m.nvsSpan = d.savedSpan;
      m.nvsSign = d.savedSign;
    }

    if (locked) {

      if (d.savedSpan > 0) {

        Serial.printf(

            ok

                ? "I,LEBAR TRACK DISIMPAN: %ld count\n"
                : "I,GAGAL SIMPAN LEBAR TRACK (%ld)\n",

            long(d.savedSpan)
        );

      } else {

        Serial.println(

            ok

                ? "I,LEBAR TRACK DIHAPUS DARI NVS"
                : "I,GAGAL HAPUS LEBAR TRACK"
        );
      }
    }
  }

  // ==========================================================================
  // CALIBRATION FAILURE MONITORING
  // ==========================================================================

  if (d.calFailSeq != m.lastCalFailSeq) {

    m.lastCalFailSeq = d.calFailSeq;

    const AngleCal &a = d.draft;

    Serial.printf(

        "I,CAL DITOLAK (langkah %u): %s | "
        "ADC saat ini=%d | "
        "titik: 0=%ld +30=%ld -30=%ld +60=%ld -60=%ld\n",

        unsigned(d.step),

        d.calWhy ? d.calWhy : "-",

        d.adc,

        long(a.adc[0]),
        long(a.adc[1]),
        long(a.adc[2]),
        long(a.adc[3]),
        long(a.adc[4])
    );
  }

  // ==========================================================================
  // CALIBRATION DATA STREAM
  // ==========================================================================

  if (m.lastStep != d.step ||
      m.lastGeneration != d.active.generation) {

    m.lastStep = d.step;

    m.lastGeneration = d.active.generation;

    const AngleCal &a =

        d.page == CAL_ANGLE ||
        d.page == SAVING

            ? d.draft
            : d.active;

    Serial.printf(

        "C,%u,%ld,%ld,%ld,%ld,"
        "%ld,%ld,%ld,%ld,%lu\n",

        unsigned(d.step),

        long(a.adc[0]),
        long(a.adc[1]),
        long(a.adc[2]),
        long(a.adc[3]),
        long(a.adc[4]),
        long(a.adc[5]),
        long(a.adc[6]),
        long(a.adc[7]),

        (unsigned long)a.generation
    );
  }

  // ==========================================================================
  // TRACK DATA STREAM
  // ==========================================================================

  if (m.lastTrackOK != d.trackOK) {

    m.lastTrackOK = d.trackOK;

    if (d.trackOK) {

      Serial.printf(

          "T,%d,%d,%.0f,%d,%.4f\n",

          d.trackLeft,
          d.trackRight,

          double(d.span),

          d.trackSign,

          double(

              d.span > 0

                  ? TRACK_MM / d.span
                  : 0.0f
          )
      );
    }

    if (d.trackOK && d.spanUsed) {

      Serial.println(
          "I,Track: ujung KIRI diukur, "
          "ujung KANAN dari lebar tersimpan"
      );
    }
  }

  // ==========================================================================
  // OLED DISPLAY REFRESH
  // ==========================================================================

  if (uint32_t(ms - m.lastOLED) >=

      (d.page == MENU

          ? OLED_MENU_MS
          : OLED_LIVE_MS)) {

    m.lastOLED = ms;

    drawDisplay(

        d,
        m.params,
        ms,

        ms - m.menuSince
    );
  }

  // ==========================================================================
  // MONITOR TASK DELAY
  // ==========================================================================

  vTaskDelay(pdMS_TO_TICKS(10));
}

// ============================================================================
// CORE 0 TASK
// ============================================================================

void monitorTask(void *) {

  static MonitorCtx m;

  monitorInit(m);

  for (;;)
    monitorStep(m);
}
