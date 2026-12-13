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

QueueHandle_t telemetry = nullptr, commands = nullptr, bootQueue = nullptr;
QueueHandle_t saveQueue = nullptr, saveResultQueue = nullptr, telemQueue = nullptr, paramQueue = nullptr;
TaskHandle_t controlHandle = nullptr;
SemaphoreHandle_t flashLock = nullptr;
QueueHandle_t pidSaveQueue = nullptr, pidSaveResultQueue = nullptr;
// Separate short-lived mutex for serial parameter publication / PID mode entry.
// Never hold this while writing flash or printing Serial.
static SemaphoreHandle_t paramGuard = nullptr;

static bool pidPage(Page p) {
  return p == PID_TUNE || p == PID_SAVING;
}

// Gestures are committed on release, so a long press never also adds/subtracts.
static char pidButtons(ControlCtx &x, bool startRaw, bool stopRaw,
                       bool serialStop, uint32_t ms) {
  const bool released = !startRaw && !stopRaw &&
                        !x.startBtn.down && !x.stopBtn.down;
  if (serialStop) { x.pidGesture = PID_GESTURE_RELEASE; return 'S'; }
  if (x.pidGesture == PID_GESTURE_RELEASE) {
    if (released) x.pidGesture = PID_GESTURE_IDLE;
    return 0;
  }
  if ((startRaw && stopRaw) ||
      (x.pidGesture == PID_GESTURE_START && stopRaw) ||
      (x.pidGesture == PID_GESTURE_STOP && startRaw)) {
    x.pidGesture = PID_GESTURE_RELEASE;
    return 'S';
  }
  if (x.pidGesture == PID_GESTURE_IDLE) {
    if (x.startBtn.pressed && !stopRaw && !x.stopBtn.down) {
      x.pidGesture = PID_GESTURE_START; x.pidPressMs = ms;
    } else if (x.stopBtn.pressed && !startRaw && !x.startBtn.down) {
      x.pidGesture = PID_GESTURE_STOP; x.pidPressMs = ms;
    }
    return 0;
  }
  if (x.pidGesture == PID_GESTURE_START && x.startBtn.released) {
    x.pidGesture = PID_GESTURE_RELEASE;
    return uint32_t(ms - x.pidPressMs) >= PID_HOLD_MS ? '>' : '+';
  }
  if (x.pidGesture == PID_GESTURE_STOP && x.stopBtn.released) {
    x.pidGesture = PID_GESTURE_RELEASE;
    return uint32_t(ms - x.pidPressMs) >= PID_HOLD_MS ? 'V' : '-';
  }
  return 0;
}
// ============================================================================
// 07. CORE 1 - ADC, PCNT, TOMBOL, KONTROL, PWM (2 ms nominal)
// ============================================================================
void controlInit(ControlCtx &x) {
  static Controller controller;
  x.c = &controller;
  BootInfo boot = {};
  xQueueReceive(bootQueue, &boot, portMAX_DELAY);   // motor OFF selama boot NVS
  x.c->init(boot);
  x.wake = xTaskGetTickCount();
  x.prevUs = micros();
  x.nextTelemUs = x.prevUs;
  xTaskDelayUntil(&x.wake, pdMS_TO_TICKS(SAMPLE_MS));
}
void controlStep(ControlCtx &x) {
  Controller &c = *x.c;
  uint32_t now = micros(), ms = millis();
  uint32_t interval = now - x.prevUs;
  float dt = interval * 1e-6f; x.prevUs = now;
  uint32_t jitter = interval > SAMPLE_US ? interval - SAMPLE_US : SAMPLE_US - interval;
  if (jitter > x.jitterMaxUs) x.jitterMaxUs = jitter;
  // Flash operation hanya diizinkan saat state & motor idle; jangan start saat lock dipegang.
  if (xSemaphoreTake(flashLock, 0) != pdTRUE) {
    motorCoast();
    x.wake = xTaskGetTickCount();
    xTaskDelayUntil(&x.wake, pdMS_TO_TICKS(SAMPLE_MS));
    return;
  }
  bool startRaw = digitalRead(BTN_START) == LOW, stopRaw = digitalRead(BTN_STOP) == LOW;
  bool serialStop = ulTaskNotifyTake(pdTRUE, 0) > 0;
  bool wasMotion = c.motionPage();
  if ((stopRaw || serialStop) && wasMotion) motorDrive(0);   // rem segera, sebelum baca sensor
  x.startBtn.update(startRaw, ms); x.stopBtn.update(stopRaw, ms);
  if (!x.armed && !startRaw && !stopRaw && !x.startBtn.down && !x.stopBtn.down && ms >= DEBOUNCE_MS) x.armed = true;
  char cmd = 0; xQueueReceive(commands, &cmd, 0);
  const Page before = c.d.page;
  if (pidPage(before)) {
    // Outside the tuning page STOP remains the original emergency STOP.
    // In PID_TUNE only, short STOP means decrement. Motor is already OFF.
    cmd = before == PID_TUNE ? pidButtons(x, startRaw, stopRaw, serialStop, ms) : 0;
    x.startPending = x.stopPending = false;
    xQueueReset(commands);
  } else if (serialStop || (stopRaw && c.d.page != MENU && !x.blocked) || (stopRaw && startRaw && !x.blocked)) {
    cmd = 'S'; x.blocked = true; x.startPending = x.stopPending = false; xQueueReset(commands);
  } else if (x.blocked) {
    if (cmd != 'S') cmd = 0;
    x.startPending = x.stopPending = false;
    if (!startRaw && !stopRaw && !x.startBtn.down && !x.stopBtn.down) x.blocked = false;
  } else if (x.armed) {
    if (x.startBtn.pressed && !stopRaw && !x.stopBtn.down) x.startPending = true;
    if (x.stopBtn.pressed && c.d.page == MENU && !startRaw && !x.startBtn.down) x.stopPending = true;
    if (x.stopBtn.released && x.stopPending) { x.stopPending = false; cmd = 'N'; }
    if (x.startBtn.released && x.startPending) { x.startPending = false; if (!stopRaw && !x.stopBtn.down) cmd = 'A'; }
    if (stopRaw || x.stopBtn.down) { x.startPending = false; if (cmd != 'S') cmd = 0; }
  } else if (cmd != 'S') cmd = 0;
  Sample s = {};
  s.adc = readADC(); s.encOK = pcnt_unit_get_count(encoder, &s.count) == ESP_OK;
  s.dt = dt; s.ms = ms; s.timingOK = dt >= DT_MIN && dt <= DT_MAX;
  if (!s.timingOK) ++x.timingFaults;
  s.limitL = LIMIT_L >= 0 && digitalRead(LIMIT_L) == LOW;
  s.limitR = LIMIT_R >= 0 && digitalRead(LIMIT_R) == LOW;
  Params np;
  const bool guard = xSemaphoreTake(paramGuard, 0) == pdTRUE;
  if (guard) {
    if (xQueueReceive(paramQueue, &np, 0) == pdTRUE) c.setParams(np);
  } else if (cmd == 'P' || (cmd == 'A' && c.d.page == MENU && c.d.menu == MODE_PID)) {
    // Do not enter while a serial parameter publication is in progress.
    cmd = 0;
    c.d.status = "PARAM BUSY - RETRY";
  }
  PidTuneResult pidResult = {};
  if (xQueueReceive(pidSaveResultQueue, &pidResult, 0) == pdTRUE && c.d.page == PID_SAVING) {
    if (pidResult.ok && paramsValid(pidResult.params)) {
      c.setParams(pidResult.params);
      c.d.pidKp = c.P.kp; c.d.pidKi = c.P.ki; c.d.pidKd = c.P.kd;
      c.d.page = MENU; c.d.menu = MODE_PID;
      c.d.status = "PID SAVED";
    } else {
      // Keep the draft, and allow retry or cancel; active PID is unchanged.
      c.d.page = PID_TUNE;
      c.d.status = "PID SAVE FAIL";
    }
    cmd = 0;
    x.pidGesture = PID_GESTURE_RELEASE;
    x.blocked = true;
    xQueueReset(commands);
  }
  StorageResult result = {};
  if (xQueueReceive(saveResultQueue, &result, 0) == pdTRUE) { c.saved(result); cmd = 0; }
  c.tick(s, cmd);
  if (before != PID_SAVING && c.d.page == PID_SAVING) {
    Params candidate = c.P;
    candidate.kp = c.d.pidKp;
    candidate.ki = c.d.pidKi;
    candidate.kd = c.d.pidKd;
    if (!paramsValid(candidate) || xQueueSend(pidSaveQueue, &candidate, 0) != pdTRUE) {
      c.d.page = PID_TUNE;
      c.d.status = "PID SAVE FAIL";
    }
  }
  if (before != c.d.page && (pidPage(before) || pidPage(c.d.page))) {
    x.pidGesture = PID_GESTURE_RELEASE;
    x.startPending = x.stopPending = false;
    x.blocked = true;
    xQueueReset(commands);
  }
  if (c.saveRequested) {
    c.saveRequested = false;
    if (xQueueSend(saveQueue, &c.d.draft, 0) != pdTRUE) { c.d.page = MENU; c.d.status = "SAVE QUEUE ERROR"; }
  }
  bool stopHeld = stopRaw || serialStop || digitalRead(BTN_STOP) == LOW;
  if (stopHeld && c.motionPage()) { c.stop(); }
  // Tolak output lama jika perhitungan sudah melampaui periode.
  if (uint32_t(micros() - now) >= SAMPLE_US && c.motionPage()) { ++x.overruns; c.fail("CONTROL DEADLINE"); }
  bool active = c.motorActive(ms);
  if (!active) { c.d.pwm = 0; motorCoast(); }
  else if (stopHeld || !c.motionPage()) { c.d.pwm = 0; if (!motorDrive(0)) { c.fail("PWM BRAKE FAIL"); active = false; } }   // rem
  else if (!motorDrive(c.preciseValid ? c.precisePwm : float(c.d.pwm))) {
    c.fail("PWM OUTPUT FAIL"); motorCoast(); active = false;
  }
  c.d.motorOn = active;
  if (telemQueue && int32_t(now - x.nextTelemUs) >= 0) {
    // 2 ms control, 5 ms telemetry: interval bergantian 4/6 ms, timestamp asli.
    uint32_t behind = now - x.nextTelemUs;
    x.nextTelemUs += (behind / TELEM_US + 1u) * TELEM_US;
    TelemRow r = {};
    r.seq = x.seq; r.us = now; r.page = c.d.page; r.menu = c.d.menu; r.phase = c.d.swPhase;
    r.flags = (c.d.thetaOK ? F_THETA : 0) | (c.d.rawOK ? F_RAW : 0) | (c.d.referenced ? F_REF : 0) |
              (s.encOK ? F_ENC : 0) | (s.timingOK ? F_TIME : 0) | (c.d.calibrated ? F_CAL : 0) |
              (c.d.trackOK ? F_TRACK : 0) | (active ? F_MOTOR : 0);
    r.adc = s.adc; r.count = s.count; r.pwm = c.d.pwm; r.exc = c.d.exc;
    r.theta = c.d.thetaOK ? c.d.theta : NAN; r.omega = c.d.omega; r.raw = c.d.rawOK ? c.d.rawTheta : NAN;
    r.pos = c.d.pos; r.vel = c.d.vel; r.u = c.d.rawPWM; r.target = c.d.angleTarget;
    r.energy = c.d.energy; r.dtMs = c.d.dtMs;
    if (xQueueSend(telemQueue, &r, 0) != pdTRUE) ++x.dropped;
    ++x.seq;
  }
  uint32_t elapsed = micros() - now;
  if (elapsed > x.execMaxUs) x.execMaxUs = elapsed;
  c.d.execMaxUs = x.execMaxUs; c.d.jitterMaxUs = x.jitterMaxUs;
  c.d.overruns = x.overruns; c.d.timingFaults = x.timingFaults; c.d.telemDropped = x.dropped;
  xQueueOverwrite(telemetry, &c.d);
  if (guard) xSemaphoreGive(paramGuard);
  xSemaphoreGive(flashLock);
  if (xTaskDelayUntil(&x.wake, pdMS_TO_TICKS(SAMPLE_MS)) == pdFALSE) {
    ++x.overruns;
    // Tidak catch-up; brake di siklus yang terlambat dan fault bila sedang bergerak.
    if (c.motionPage()) { c.fail("SCHEDULE DEADLINE"); motorDrive(0); }
    x.wake = xTaskGetTickCount();
    xTaskDelayUntil(&x.wake, pdMS_TO_TICKS(SAMPLE_MS));
  }
}
void controlTask(void *) {
  static ControlCtx x;
  controlInit(x);
  for (;;) controlStep(x);
}

// ============================================================================
// 09. CORE 0 - NVS, OLED, SERIAL (protokol untuk pendulum_monitor.py)
//   Keluar: D,... (200 Hz)  S,... (5 Hz)  P,... (parameter)  C,... T,... I,...
//   Masuk : A | N | S | GO BAL|SWING|TRACK|TRACKM|CAL|MENU | SET <NAMA> <NILAI> |
//           GET | SAVE | DEFAULT | ZERO | TRIM | SPAN [HAPUS] | HELP   (diakhiri newline)
// ============================================================================
void printParams(const Params &p) {
  char b[640]; int n = snprintf(b, sizeof(b), "P");
  for (int i = 0; i < PTAB_N && n < int(sizeof(b)) - 24; ++i)
    n += snprintf(b + n, sizeof(b) - n, ",%s=%.4g", PTAB[i].name, double(p.*(PTAB[i].field)));
  Serial.println(b);
}
void printHelp() {
  Serial.println("I,Perintah: A=pilih/start N=next S=STOP | GO BAL|SWING|TRACK|TRACKM|CAL|PID|MENU");
  Serial.println("I,SET <NAMA> <NILAI> (mis. SET KD 3) | GET | SAVE (ke NVS) | DEFAULT | ZERO (nol sudut: tahan tegak) | HELP");
  Serial.println("I,TRIM (koreksi miring otomatis -> ZOFF, lalu SAVE) | SPAN (lebar track tersimpan) | SPAN HAPUS");
  Serial.println("I,D,seq,t_us,page,menu,phase,flags,adc,count,theta_deg,omega_dps,raw_deg,pos_pct,vel_pcts,pwm,u,target_deg,energy,dt_ms,exc");
}
void sendCommand(char c) { if (commands) xQueueSend(commands, &c, 0); }
// Lock melindungi keputusan idle dan operasi flash dari START pada Core 1.
static bool beginIdleWrite(bool calibration = false, bool pid = false) {
  if (xSemaphoreTake(flashLock, 0) != pdTRUE) return false;
  Data d = {};
  bool ok = xQueuePeek(telemetry, &d, 0) == pdTRUE && !d.motorOn &&
            (pid ? d.page == PID_SAVING : calibration ? d.page == SAVING : (d.page == MENU || d.page == LIVE || d.page == CONFIRM || d.page == TRACKM));
  if (!ok) xSemaphoreGive(flashLock);
  return ok;
}
// Serialize only the short parameter publication with entry into PID_TUNE.
// No Serial I/O or NVS operation while paramGuard is held.
static bool publishParams(MonitorCtx &m, const Params &np, bool requireIdle = false) {
  if (!paramsValid(np) || xSemaphoreTake(paramGuard, 0) != pdTRUE) return false;
  Data latest = {};
  bool ok = xQueuePeek(telemetry, &latest, 0) == pdTRUE && !pidPage(latest.page);
  if (requireIdle) ok = ok && !latest.motorOn &&
      (latest.page == MENU || latest.page == LIVE || latest.page == CONFIRM);
  if (ok) {
    ok = xQueueOverwrite(paramQueue, &np) == pdTRUE;
    if (ok) m.params = np;
  }
  xSemaphoreGive(paramGuard);
  return ok;
}
void handleLine(MonitorCtx &m, char *line) {
  while (*line == ' ') ++line;
  for (char *p = line; *p; ++p) if (*p >= 'a' && *p <= 'z') *p -= 32;
  char *tok = strtok(line, " \t");
  if (!tok) return;
  if (!strcmp(tok, "S") || !strcmp(tok, "STOP")) {
    if (controlHandle) { xQueueReset(commands); xTaskNotifyGive(controlHandle); }
    return;
  }
  if (!strcmp(tok, "A") || !strcmp(tok, "START")) { sendCommand('A'); return; }
  if (!strcmp(tok, "N") || !strcmp(tok, "NEXT")) { sendCommand('N'); return; }
  if (!strcmp(tok, "GO")) {
    char *w = strtok(nullptr, " \t");
    if (!w) return;
    if (!strcmp(w, "BAL") || !strcmp(w, "BALANCE")) sendCommand('B');
    else if (!strcmp(w, "SWING")) sendCommand('W');
    else if (!strcmp(w, "TRACK")) sendCommand('T');
    else if (!strcmp(w, "TRACKM") || !strcmp(w, "MANUAL")) sendCommand('K');
    else if (!strcmp(w, "CAL")) sendCommand('C');
    else if (!strcmp(w, "PID")) sendCommand('P');
    else if (!strcmp(w, "MENU")) sendCommand('M');
    return;
  }
  if (!strcmp(tok, "ZERO")) {
    // Tahan pendulum TEGAK sungguhan (motor diam), lalu ZERO: sudut yang terbaca jadi 0.
    bool idle = (m.d.page == MENU || m.d.page == LIVE || m.d.page == CONFIRM) && !m.d.motorOn;
    if (!idle) { Serial.println("I,ZERO DITOLAK: hentikan motor dulu (STOP)"); return; }
    if (!m.d.thetaOK || fabsf(m.d.theta) > 15.0f) { Serial.println("I,ZERO DITOLAK: sudut tidak terbaca / lebih dari 15 deg dari tegak"); return; }
    if (fabsf(m.d.omega) > 25.0f) { Serial.println("I,ZERO DITOLAK: pendulum masih bergerak, tahan diam"); return; }
    Params np = m.params; np.zoff = fclamp(np.zoff + m.d.theta, -15.0f, 15.0f);
    if (!paramsValid(np)) { Serial.println("I,ZERO GAGAL"); return; }
    if (!publishParams(m, np, true)) { Serial.println("I,PARAM BUSY / PID TUNING"); return; }
    Serial.printf("I,ZERO OK: ZOFF=%.2f deg (ketik SAVE agar tersimpan)\n", double(np.zoff));
    return;
  }
  if (!strcmp(tok, "TRIM")) {
    // Pindahkan koreksi miring otomatis hasil balance ke ZOFF (lalu SAVE agar permanen).
    bool idle = (m.d.page == MENU || m.d.page == LIVE || m.d.page == CONFIRM) && !m.d.motorOn;
    if (!idle) { Serial.println("I,TRIM DITOLAK: hentikan motor dulu (STOP)"); return; }
    if (fabsf(m.d.trim) < 0.05f) { Serial.println("I,TRIM = 0: balance dulu beberapa detik"); return; }
    Params np = m.params; np.zoff = fclamp(np.zoff + m.d.trim, -15.0f, 15.0f);
    if (!paramsValid(np)) { Serial.println("I,TRIM GAGAL"); return; }
    if (!publishParams(m, np, true)) { Serial.println("I,PARAM BUSY / PID TUNING"); return; }
    Serial.printf("I,TRIM OK: ZOFF=%.2f deg (ketik SAVE agar tersimpan)\n", double(np.zoff));
    return;
  }
  if (!strcmp(tok, "SPAN")) {
    char *w = strtok(nullptr, " \t");
    if (w && (!strcmp(w, "HAPUS") || !strcmp(w, "RESET") || !strcmp(w, "0"))) {
      sendCommand('X'); Serial.println("I,Permintaan hapus SPAN dikirim; konfirmasi dengan SPAN"); return;
    }
    if (m.d.savedSpan > 0) Serial.printf("I,SPAN TERSIMPAN=%ld count arah=%ld (dari TRACK MANUAL)\n", long(m.d.savedSpan), long(m.d.savedSign));
    else Serial.println("I,BELUM ADA SPAN TERSIMPAN: lakukan TRACK MANUAL sekali");
    return;
  }
  if (!strcmp(tok, "GET")) { printParams(m.params); return; }
  if (!strcmp(tok, "HELP") || !strcmp(tok, "?")) { printHelp(); return; }
  if (!strcmp(tok, "DEFAULT")) {
    if (!publishParams(m, defaultParams())) { Serial.println("I,PARAM BUSY / PID TUNING"); return; }
    Serial.println("I,PARAM DEFAULT (belum disimpan; ketik SAVE)"); printParams(m.params); return;
  }
  if (!strcmp(tok, "SAVE")) {
    // Tulis flash menghentikan cache kedua core sesaat: hanya saat motor diam.
    bool idle = m.d.page == MENU || m.d.page == LIVE || m.d.page == CONFIRM;
    if (!idle || m.d.motorOn) { Serial.println("I,SAVE DITOLAK: hentikan motor dulu"); return; }
    if (!beginIdleWrite()) { Serial.println("I,SAVE BUSY - TRY AGAIN"); return; }
    bool ok = saveParams(m.params); xSemaphoreGive(flashLock);
    Serial.println(ok ? "I,PARAM SAVED" : "I,PARAM SAVE FAIL");
    return;
  }
  if (!strcmp(tok, "SET")) {
    char *name = strtok(nullptr, " \t="), *val = strtok(nullptr, " \t=");
    int i = name ? findParam(name) : -1;
    if (i < 0 || !val) { Serial.println("I,SET GAGAL: nama tidak dikenal"); return; }
    char *end = nullptr; float v = strtof(val, &end);
    if (end == val || !isfinite(v) || v < PTAB[i].lo || v > PTAB[i].hi) {
      Serial.printf("I,SET GAGAL: %s harus %.4g..%.4g\n", PTAB[i].name, double(PTAB[i].lo), double(PTAB[i].hi)); return;
    }
    if (!strcasecmp(PTAB[i].name, "ZOFF") && m.d.motorOn) { Serial.println("I,ZOFF hanya boleh diubah saat motor diam"); return; }
    Params np = m.params; np.*(PTAB[i].field) = v;
    if (!paramsValid(np)) { Serial.println("I,SET GAGAL: kombinasi tidak valid (SSOFT<SLIM)"); return; }
    if (!publishParams(m, np, !strcasecmp(PTAB[i].name, "ZOFF"))) { Serial.println("I,PARAM BUSY / PID TUNING"); return; }
    printParams(m.params);
    return;
  }
  Serial.println("I,PERINTAH TIDAK DIKENAL (HELP)");
}
void printStatus(const Data &d) {
  char out[192];
  int len = snprintf(out, sizeof(out), "S,%u,%u,%d,%d,%d,%d,%d,%d,%.0f,%.1f,%.1f,%.1f,%s,%s,%s\n",
    unsigned(d.page), unsigned(d.menu), int(d.calibrated), int(d.trackOK), int(d.ready),
    int(d.mapOK), int(d.swingMapOK), int(d.bottomVisible), double(d.span), double(TRACK_MM),
    double(d.edgeLo), double(d.edgeHi), d.status ? d.status : "-", d.reason ? d.reason : "-", d.mapWhy ? d.mapWhy : "-");
  if (len > 0) Serial.write(reinterpret_cast<const uint8_t *>(out), size_t(len < int(sizeof(out)) ? len : int(sizeof(out)) - 1));
}
void monitorInit(MonitorCtx &m) {
  paramGuard = xSemaphoreCreateMutex();
  if (!paramGuard) {
    Serial.println("I,PARAM MUTEX FAIL - MOTOR OFF");
    // Core 1 remains waiting for bootQueue, motor stays disabled.
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
  }
  BootInfo boot = {};
  bool migrated = false;
  boot.calOK = loadAngleCal(boot.cal, migrated);
  boot.params = defaultParams();
  boot.paramsNVS = loadParams(boot.params);
  bool spanOK = loadSpan(boot.span, boot.spanSign);
  m.nvsSpan = boot.span; m.nvsSign = boot.spanSign;
  m.params = boot.params;
  m.d = {}; m.d.status = "INIT"; m.d.reason = "INIT";
  xQueueSend(bootQueue, &boot, portMAX_DELAY);
  Serial.println(boot.calOK ? (migrated ? "I,Kalibrasi sudut lama (v1) dipakai" : "I,Kalibrasi sudut dimuat") : "I,Belum ada kalibrasi sudut: jalankan CAL SUDUT");
  Serial.println(boot.paramsNVS ? "I,Parameter dimuat dari NVS" : "I,Parameter default");
  if (spanOK) Serial.printf("I,Lebar track tersimpan: %ld count; referensi ulang TRACK MANUAL saat boot\n", long(boot.span));
  else Serial.println("I,Belum ada lebar track tersimpan: lakukan TRACK MANUAL");
  Wire.begin(SDA_PIN, SCL_PIN);
  oled.setI2CAddress(0x3C << 1); oled.setBusClock(400000); oled.begin();
  printHelp();
  printParams(m.params);
}
void monitorStep(MonitorCtx &m) {
  Params pidRequest = {};
  if (xQueuePeek(pidSaveQueue, &pidRequest, 0) == pdTRUE && beginIdleWrite(false, true)) {
    xQueueReceive(pidSaveQueue, &pidRequest, 0);
    PidTuneResult result = {};
    result.params = pidRequest;
    result.ok = paramsValid(pidRequest) && saveParams(pidRequest);
    if (result.ok) m.params = pidRequest;
    // Publish result before releasing flashLock, so Core 1 never observes a
    // partially completed transaction. Result queue has length one.
    xQueueOverwrite(pidSaveResultQueue, &result);
    xSemaphoreGive(flashLock);
    Serial.println(result.ok ? "I,PID SAVED TO NVS" : "I,PID SAVE FAIL - OLD PID KEPT");
    if (result.ok) printParams(m.params);
  }
  AngleCal request = {};
  if (xQueuePeek(saveQueue, &request, 0) == pdTRUE && beginIdleWrite(true)) {
    xQueueReceive(saveQueue, &request, 0);
    StorageResult result = saveAngleCal(request);
    xSemaphoreGive(flashLock);
    xQueueSend(saveResultQueue, &result, portMAX_DELAY);
    Serial.println(result.ok ? "I,NVS CAL SAVE OK" : "I,NVS CAL SAVE FAIL");
  }
  uint32_t ms = millis();
  for (int i = 0; i < 128 && Serial.available(); ++i) {
    char ch = char(Serial.read());
    m.lastCharMs = ms;
    if (ch == '\n' || ch == '\r') {
      if (m.lineLen > 0) { m.line[m.lineLen] = 0; handleLine(m, m.line); m.lineLen = 0; }
    } else if (m.lineLen < int(sizeof(m.line)) - 1) m.line[m.lineLen++] = ch;
  }
  // Serial Monitor tanpa newline: satu huruf diproses setelah 40 ms.
  if (m.lineLen == 1 && uint32_t(ms - m.lastCharMs) > 40) { m.line[1] = 0; handleLine(m, m.line); m.lineLen = 0; }
  TelemRow r;
  char out[192];   // snprintf ke buffer lokal: tanpa malloc per baris (200 baris/s)
  for (int n = 0; n < TELEM_DRAIN && xQueueReceive(telemQueue, &r, 0) == pdTRUE; ++n) {
    int len = snprintf(out, sizeof(out), "D,%lu,%lu,%u,%u,%u,%u,%d,%d,%.2f,%.1f,%.2f,%.2f,%.1f,%d,%.1f,%.2f,%.3f,%.2f,%d\n",
      (unsigned long)r.seq, (unsigned long)r.us, unsigned(r.page), unsigned(r.menu), unsigned(r.phase), unsigned(r.flags),
      r.adc, r.count, double(r.theta), double(r.omega), double(r.raw), double(r.pos), double(r.vel),
      r.pwm, double(r.u), double(r.target), double(r.energy), double(r.dtMs), r.exc);
    if (len > 0) Serial.write(reinterpret_cast<const uint8_t *>(out), size_t(len < int(sizeof(out)) ? len : int(sizeof(out)) - 1));
  }
  if (xQueuePeek(telemetry, &m.d, 0) == pdTRUE) m.gotData = true;
  const Data &d = m.d;
  if (d.page != MENU) m.lastMenu = -1;
  else if (m.lastMenu != d.menu) { m.lastMenu = d.menu; m.menuSince = ms; }
  if (uint32_t(ms - m.lastStatus) >= STATUS_MS) { m.lastStatus = ms; printStatus(d); }
  if (m.gotData && uint32_t(ms - m.lastPerf) >= PERF_MS) {
    m.lastPerf = ms;
    Serial.printf("I,PERF target=%luus dt=%.3fms execMax=%luus jitterMax=%luus overruns=%lu timingFaults=%lu drop=%lu heap=%lu\n",
      (unsigned long)SAMPLE_US, double(d.dtMs), (unsigned long)d.execMaxUs, (unsigned long)d.jitterMaxUs,
      (unsigned long)d.overruns, (unsigned long)d.timingFaults, (unsigned long)d.telemDropped, (unsigned long)ESP.getFreeHeap());
  }
  if (d.faultSeq != m.lastFaultSeq) {
    m.lastFaultSeq = d.faultSeq;
    Serial.printf("E,%lu,%lu,%s,%u,%u,%.1f,%.1f,%.1f,%.0f,%.3f,%d,%.3f\n", (unsigned long)d.faultSeq, (unsigned long)d.faultAtMs,
                  d.faultWhy ? d.faultWhy : "-", unsigned(d.fMenu), unsigned(d.fPhase), double(d.fPos), double(d.fVel),
                  double(d.fTheta), double(d.fOmega), double(d.fEnergy), d.fPwm, double(d.swMaxE));
    if (d.faultWhy && !strncmp(d.faultWhy, "TRACK", 5))
      Serial.println("I,Tip: pakai TRACK MANUAL; referensi encoder wajib tiap boot");
  }
  if (d.swAttempts != m.lastAttempts) {
    m.lastAttempts = d.swAttempts;
    if (d.swAttempts) Serial.printf("I,SWING COBA LAGI #%u: %s (pos=%.1f%% sudut=%.1f)\n", unsigned(d.swAttempts),
                                    d.swRetryWhy ? d.swRetryWhy : "-", double(d.rPos), double(d.rTheta));
  }
  if (d.tEndSeq != m.lastTEndSeq) {
    m.lastTEndSeq = d.tEndSeq;
    Serial.printf("I,UJUNG %s: %s count=%d gerak=%d laju=%.0f\n", d.tEndStep == T_LEFT ? "KIRI" : "KANAN",
                  d.tEndWhy ? d.tEndWhy : "-", d.tEndCount, d.tEndMoved, double(d.tEndCruise));
  }
  if (m.lastPage == BALANCING && d.page != BALANCING && d.page != SWINGING && fabsf(d.trim) >= 0.3f)
    Serial.printf("I,TRIM OTOMATIS=%+.2f deg (nol sudut meleset; ketik TRIM lalu SAVE untuk menyimpan)\n", double(d.trim));
  m.lastPage = d.page;
  // Simpan / hapus lebar track di NVS hanya saat motor diam (tulis flash menghentikan cache sesaat).
  if (m.gotData && uint32_t(ms - m.lastSpanTryMs) >= 1000 && (d.savedSpan != m.nvsSpan || d.savedSign != m.nvsSign) && !d.motorOn &&
      (d.page == MENU || d.page == LIVE || d.page == CONFIRM || d.page == TRACKM)) {
    bool locked = beginIdleWrite();
    bool ok = false;
    if (locked) { m.lastSpanTryMs = ms; ok = saveSpan(d.savedSpan, d.savedSign); xSemaphoreGive(flashLock); }
    if (ok) { m.nvsSpan = d.savedSpan; m.nvsSign = d.savedSign; }
    if (locked) {
    if (d.savedSpan > 0) Serial.printf(ok ? "I,LEBAR TRACK DISIMPAN: %ld count\n" : "I,GAGAL SIMPAN LEBAR TRACK (%ld)\n", long(d.savedSpan));
    else Serial.println(ok ? "I,LEBAR TRACK DIHAPUS DARI NVS" : "I,GAGAL HAPUS LEBAR TRACK");
    }
  }
  if (d.calFailSeq != m.lastCalFailSeq) {
    m.lastCalFailSeq = d.calFailSeq;
    const AngleCal &a = d.draft;
    Serial.printf("I,CAL DITOLAK (langkah %u): %s | ADC saat ini=%d | titik: 0=%ld +30=%ld -30=%ld +60=%ld -60=%ld\n", unsigned(d.step),
                  d.calWhy ? d.calWhy : "-", d.adc, long(a.adc[0]), long(a.adc[1]), long(a.adc[2]), long(a.adc[3]), long(a.adc[4]));
  }
  if (m.lastStep != d.step || m.lastGeneration != d.active.generation) {
    m.lastStep = d.step; m.lastGeneration = d.active.generation;
    const AngleCal &a = d.page == CAL_ANGLE || d.page == SAVING ? d.draft : d.active;
    Serial.printf("C,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu\n", unsigned(d.step), long(a.adc[0]), long(a.adc[1]),
      long(a.adc[2]), long(a.adc[3]), long(a.adc[4]), long(a.adc[5]), long(a.adc[6]), long(a.adc[7]), (unsigned long)a.generation);
  }
  if (m.lastTrackOK != d.trackOK) {
    m.lastTrackOK = d.trackOK;
    if (d.trackOK) Serial.printf("T,%d,%d,%.0f,%d,%.4f\n", d.trackLeft, d.trackRight, double(d.span), d.trackSign,
                                 double(d.span > 0 ? TRACK_MM / d.span : 0.0f));
    if (d.trackOK && d.spanUsed) Serial.println("I,Track: ujung KIRI diukur, ujung KANAN dari lebar tersimpan");
  }
  if (uint32_t(ms - m.lastOLED) >= (d.page == MENU ? OLED_MENU_MS : OLED_LIVE_MS)) {
    m.lastOLED = ms; drawDisplay(d, m.params, ms, ms - m.menuSince);
  }
  vTaskDelay(pdMS_TO_TICKS(10));
}
void monitorTask(void *) {
  static MonitorCtx m;
  monitorInit(m);
  for (;;) monitorStep(m);
}