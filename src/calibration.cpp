
#include "calibration.h"
#include "params.h"
#include "utils.h"

#include <math.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>

// ============================================================================
// ADC VALIDATION
// ============================================================================

bool adcValid(int adc) {
  return adc >= ADC_MIN && adc <= ADC_MAX;
}

// Validasi setiap tahap kalibrasi
const char *calStepWhy(int step, const int32_t *a, int adc) {

  if (step >= 1 && step <= 5 && !adcValid(adc))
    return "ADC CLIP/BUTA";

  int dr = int(a[1]) - int(a[0]);
  int dl = int(a[2]) - int(a[0]);

  switch (step) {

    case 2: {
      int d = adc - int(a[0]);

      if (abs(d) < ADC_MIN_30_DELTA)
        return "+30 TERLALU DEKAT";

      if (abs(d) > ADC_MAX_30_DELTA)
        return "+30 TERLALU JAUH";

      break;
    }

    case 3: {
      int d = adc - int(a[0]);

      if (d * dr >= 0)
        return "-30 ARAH SAMA +30";

      if (abs(d) < ADC_MIN_30_DELTA)
        return "-30 TERLALU DEKAT";

      if (abs(d) > ADC_MAX_30_DELTA)
        return "-30 TERLALU JAUH";

      break;
    }

    case 4: {
      int d = adc - int(a[1]);

      if (d * dr <= 0)
        return "+60 TIDAK > +30";

      if (abs(d) < ADC_MIN_60_DELTA)
        return "+60 DEKAT +30";

      break;
    }

    case 5: {
      int d = adc - int(a[2]);

      if (d * dl <= 0)
        return "-60 TIDAK > -30";

      if (abs(d) < ADC_MIN_60_DELTA)
        return "-60 DEKAT -30";

      break;
    }

    default:
      break;
  }

  return nullptr;
}

// Validasi keseluruhan data kalibrasi
bool angleAdcChecks(const int32_t *a) {

  for (int i = 0; i < 5; ++i) {
    if (a[i] < 0 || a[i] > 4095 ||
        !adcValid(int(a[i])))
      return false;
  }

  for (int i = 5; i < 8; ++i) {
    if (a[i] < -1 || a[i] > 4095)
      return false;
  }

  int a0 = int(a[0]);
  int p30 = int(a[1]);
  int m30 = int(a[2]);
  int p60 = int(a[3]);
  int m60 = int(a[4]);

  int dr = p30 - a0;
  int dl = m30 - a0;
  int dr2 = p60 - p30;
  int dl2 = m60 - m30;

  return !(dr * dl >= 0 ||
           abs(dr) < ADC_MIN_30_DELTA ||
           abs(dl) < ADC_MIN_30_DELTA ||
           abs(dr) > ADC_MAX_30_DELTA ||
           abs(dl) > ADC_MAX_30_DELTA ||
           dr * dr2 <= 0 ||
           dl * dl2 <= 0 ||
           abs(dr2) < ADC_MIN_60_DELTA ||
           abs(dl2) < ADC_MIN_60_DELTA);
}

// ============================================================================
// ANGLE CALIBRATION VALIDATION
// ============================================================================

uint32_t angleCalCRC(const AngleCal &c) {
  return crc32Bytes(&c, offsetof(AngleCal, crc));
}

bool angleCalValid(const AngleCal &c) {

  return c.magic == CAL_MAGIC &&
         c.version == CAL_VERSION &&
         c.crc == angleCalCRC(c) &&
         angleAdcChecks(c.adc);
}

bool slopeOK(float dk, float dAng) {

  if (dAng <= 0)
    return false;

  float s = dk / dAng;

  return s >= MAP_SLOPE_MIN &&
         s <= MAP_SLOPE_MAX;
}

// ============================================================================
// ANGLE MAPPING
// ============================================================================

AngleMap buildMap(const AngleCal &c, bool calOK) {

  AngleMap m = {};

  m.why = "NO CAL";

  if (!calOK)
    return m;

  m.sigma = c.adc[1] > c.adc[0] ? 1 : -1;

  float K[8];

  for (int i = 0; i < 8; ++i)
    K[i] = float(m.sigma) * float(c.adc[i]);

  bool hasM90 =
      adcValid(int(c.adc[5])) &&
      K[5] < K[4] &&
      slopeOK(K[4] - K[5], 30);

  bool hasP90 =
      adcValid(int(c.adc[6])) &&
      K[6] > K[3] &&
      slopeOK(K[6] - K[3], 30);

  bool p180 = false;
  bool m180 = false;

  if (adcValid(int(c.adc[7]))) {

    float kp = hasP90 ? K[6] : K[3];
    float ap = hasP90 ? 90.0f : 60.0f;

    float kn = hasM90 ? K[5] : K[4];
    float an = hasM90 ? -90.0f : -60.0f;

    if (K[7] > kp &&
        slopeOK(K[7] - kp, 180.0f - ap)) {

      p180 = true;

    } else if (K[7] < kn &&
               slopeOK(kn - K[7], an + 180.0f)) {

      m180 = true;
    }
  }

  int n = 0;

  if (m180) {
    m.ang[n] = -180;
    m.key[n++] = K[7];
  }

  if (hasM90) {
    m.ang[n] = -90;
    m.key[n++] = K[5];
  }

  m.ang[n] = -60;
  m.key[n++] = K[4];

  m.ang[n] = -30;
  m.key[n++] = K[2];

  m.ang[n] = 0;
  m.key[n++] = K[0];

  m.ang[n] = 30;
  m.key[n++] = K[1];

  m.ang[n] = 60;
  m.key[n++] = K[3];

  if (hasP90) {
    m.ang[n] = 90;
    m.key[n++] = K[6];
  }

  if (p180) {
    m.ang[n] = 180;
    m.key[n++] = K[7];
  }

  m.n = n;

  // Pastikan peta ADC monoton
  for (int i = 0; i + 1 < n; ++i) {

    if (m.key[i + 1] <= m.key[i]) {
      m.why = "MAP NOT MONOTONIC";
      return m;
    }
  }

  m.ok = true;

  // Ekstrapolasi batas area pembacaan sensor
  float keyMin =
      m.sigma > 0 ? float(ADC_MIN) : -float(ADC_MAX);

  float keyMax =
      m.sigma > 0 ? float(ADC_MAX) : -float(ADC_MIN);

  float sLo =
      (m.key[1] - m.key[0]) /
      (m.ang[1] - m.ang[0]);

  float sHi =
      (m.key[n - 1] - m.key[n - 2]) /
      (m.ang[n - 1] - m.ang[n - 2]);

  m.edgeLo =
      m.ang[0] -
      fmaxf(0.0f, m.key[0] - keyMin) / sLo;

  m.edgeHi =
      m.ang[n - 1] +
      fmaxf(0.0f, keyMax - m.key[n - 1]) / sHi;

  // Batasi ekstrapolasi untuk potensiometer WDD35D4
  float eLo = m.ang[0] - m.edgeLo;
  float eHi = m.edgeHi - m.ang[n - 1];

  float excess =
      (m.edgeHi - m.edgeLo) - 355.0f;

  if (excess > 0) {

    if (eLo + eHi <= excess) {
      m.why = "MAP > 355 DEG";
      return m;
    }

    float f =
        (eLo + eHi - excess) / (eLo + eHi);

    m.edgeLo = m.ang[0] - eLo * f;
    m.edgeHi = m.ang[n - 1] + eHi * f;
  }

  m.bottomVisible =
      m.edgeHi > 185.0f ||
      m.edgeLo < -185.0f;

  if (m.edgeHi < 75.0f || m.edgeLo > -75.0f) {

    m.why = "BLIND ZONE DI ATAS";

    return m;
  }

  m.swingOK = true;
  m.why = "OK";

  return m;
}

// ============================================================================
// ADC TO ANGLE CONVERSION
// ============================================================================

bool mapAngle(const AngleMap &m, int adc, float &out) {

  if (!m.ok || !adcValid(adc))
    return false;

  float k = float(m.sigma) * float(adc);

  int i = 0;

  if (k >= m.key[m.n - 1]) {

    i = m.n - 2;

  } else if (k > m.key[0]) {

    while (i < m.n - 2 && k > m.key[i + 1])
      ++i;
  }

  float f =
      (k - m.key[i]) /
      (m.key[i + 1] - m.key[i]);

  out =
      m.ang[i] +
      f * (m.ang[i + 1] - m.ang[i]);

  return isfinite(out);
}

bool nearEdge(const AngleMap &m, float th, float tol) {

  return fabsf(wrapAngle(th - m.edgeHi)) <= tol ||
         fabsf(wrapAngle(th - m.edgeLo)) <= tol;
}

// ============================================================================
// ANGLE ESTIMATOR
// ============================================================================

void AngleEstimator::update(
    const AngleMap &m,
    int adc,
    float dt,
    bool timingOK,
    uint32_t ms,
    float aHz,
    float wHz,
    float zoff
) {

  float u = 0;

  rawOK = mapAngle(m, adc, u);

  raw = rawOK ? wrapAngle(u - zoff) : 0.0f;

  if (!timingOK)
    dt = SAMPLE_MS * 0.001f;

  // --------------------------------------------------------------------------
  // TRACKING
  // --------------------------------------------------------------------------

  if (tracking) {

    float pred = wrapAngle(theta + omega * dt);

    if (rawOK &&
        fabsf(wrapAngle(raw - pred)) <= EST_JUMP_DEG) {

      miss = 0;

      float nt =
          wrapAngle(theta +
                    lpfA(aHz, dt) *
                    wrapAngle(raw - theta));

      if (timingOK) {

        omega +=
            lpfA(wHz, dt) *
            (wrapAngle(nt - theta) / dt - omega);
      }

      theta = nt;

      return;
    }

    // Prediksi sudut saat terjadi glitch singkat
    theta = pred;

    if (++miss < EST_MISS_LIMIT)
      return;

    tracking = false;
    lostValid = true;

    lostMs = ms;
    lostTheta = theta;
    lostOmega = omega;

    acq = 0;

    return;
  }

  // --------------------------------------------------------------------------
  // REACQUISITION
  // --------------------------------------------------------------------------

  if (!rawOK) {

    acq = 0;

    return;
  }

  if (acq > 0 &&
      fabsf(wrapAngle(raw - acqPrev)) <= EST_ACQ_STEP_DEG) {

    ++acq;

  } else {

    acq = 1;
    acqFirst = raw;
    acqStartMs = ms;
  }

  acqPrev = raw;

  if (acq < EST_ACQ_N)
    return;

  // Pemulihan pembacaan setelah kehilangan sudut
  bool shortGap =
      lostValid &&
      uint32_t(ms - lostMs) < 300 &&
      fabsf(wrapAngle(raw - lostTheta)) < 25.0f;

  bool edge =
      nearEdge(m, raw, EST_REACQ_EDGE_DEG);

  bool steady =
      uint32_t(ms - acqStartMs) >= 500 &&
      fabsf(wrapAngle(raw - acqFirst)) < 3.0f;

  if (lostValid && !shortGap && !edge && !steady)
    return;

  float w = 0;

  if (ms != acqStartMs) {

    w = wrapAngle(raw - acqFirst) /
        (float(ms - acqStartMs) * 0.001f);
  }

  tracking = true;
  theta = raw;
  omega = w;

  miss = 0;
}

// ============================================================================
// NVS - READ ANGLE CALIBRATION SLOT
// ============================================================================

bool readAngleSlot(
    Preferences &prefs,
    uint8_t slot,
    AngleCal &c
) {

  const char *key = slot == 0 ? "acal0" : "acal1";

  return slot < 2 &&
         prefs.getBytesLength(key) == sizeof(c) &&
         prefs.getBytes(key, &c, sizeof(c)) == sizeof(c) &&
         angleCalValid(c);
}

// ============================================================================
// NVS - LOAD ANGLE CALIBRATION
// ============================================================================

bool loadAngleCal(AngleCal &out, bool &migrated) {

  migrated = false;

  Preferences prefs;

  if (!prefs.begin("pendulum", true))
    return false;

  bool ok = false;

  uint8_t slot = prefs.getUChar("aact", 255);

  if (slot < 2)
    ok = readAngleSlot(prefs, slot, out);

  // Migrasi kalibrasi V1 ke V2
  if (!ok) {

    uint8_t s1 = prefs.getUChar("active", 255);

    const char *key = s1 == 0 ? "cal0" : "cal1";

    CalibrationV1 v1 = {};

    if (s1 < 2 &&
        prefs.getBytesLength(key) == sizeof(v1) &&
        prefs.getBytes(key, &v1, sizeof(v1)) == sizeof(v1) &&
        v1.magic == CAL_MAGIC &&
        v1.version == CAL_VERSION_V1 &&
        v1.crc == crc32Bytes(
            &v1,
            offsetof(CalibrationV1, crc)
        ) &&
        angleAdcChecks(v1.adc)) {

      out = {};

      out.magic = CAL_MAGIC;
      out.version = CAL_VERSION;
      out.generation = v1.generation;

      for (int i = 0; i < 8; ++i)
        out.adc[i] = v1.adc[i];

      out.crc = angleCalCRC(out);

      ok = migrated = true;
    }
  }

  prefs.end();

  return ok;
}

// ============================================================================
// NVS - SAVE ANGLE CALIBRATION
// ============================================================================

StorageResult saveAngleCal(const AngleCal &draft) {

  StorageResult r = {};

  if (!angleAdcChecks(draft.adc))
    return r;

  Preferences prefs;

  if (!prefs.begin("pendulum", false))
    return r;

  uint8_t oldSlot = prefs.getUChar("aact", 255);

  AngleCal old = {};
  AngleCal check = {};
  AngleCal next = draft;

  bool oldOK =
      oldSlot < 2 &&
      readAngleSlot(prefs, oldSlot, old);

  uint8_t slot =
      oldSlot < 2 ? 1 - oldSlot : 0;

  next.magic = CAL_MAGIC;
  next.version = CAL_VERSION;

  next.generation =
      oldOK ? old.generation + 1u : draft.generation + 1u;

  next.crc = angleCalCRC(next);

  const char *key = slot == 0 ? "acal0" : "acal1";

  if (prefs.putBytes(key, &next, sizeof(next)) == sizeof(next) &&
      readAngleSlot(prefs, slot, check) &&
      memcmp(&next, &check, sizeof(next)) == 0 &&
      prefs.putUChar("aact", slot) == 1) {

    r.cal = next;
    r.ok = true;
  }

  prefs.end();

  return r;
}

// ============================================================================
// NVS - LOAD LIVE TUNING PARAMETERS
// ============================================================================

bool loadParams(Params &p) {

  Preferences prefs;

  if (!prefs.begin("pendulum", true))
    return false;

  ParamBlob b = {};

  bool ok =
      prefs.getBytesLength("par") == sizeof(b) &&
      prefs.getBytes("par", &b, sizeof(b)) == sizeof(b) &&
      b.magic == PAR_MAGIC &&
      b.version == PAR_VERSION &&
      b.crc == crc32Bytes(&b, offsetof(ParamBlob, crc)) &&
      paramsValid(b.p);

  if (ok) {

    p = b.p;

  } else {

    // Migrasi parameter V3 ke V4
    ParamBlobV3 o = {};

    if (prefs.getBytesLength("par") == sizeof(o) &&
        prefs.getBytes("par", &o, sizeof(o)) == sizeof(o) &&
        o.magic == PAR_MAGIC &&
        o.version == 3u &&
        o.crc == crc32Bytes(&o, offsetof(ParamBlobV3, crc))) {

      Params np = defaultParams();

      memcpy(&np, o.p, sizeof(o.p));

      np.posKi = DEF_POS_KI;

      if (paramsValid(np)) {

        p = np;
        ok = true;
      }
    }
  }

  prefs.end();

  return ok;
}

// ============================================================================
// NVS - LOAD TRACK SPAN
// ============================================================================

bool loadSpan(int32_t &span, int32_t &sign) {

  span = 0;
  sign = 0;

  Preferences prefs;

  if (!prefs.begin("pendulum", true))
    return false;

  SpanRec r = {};

  bool ok =
      prefs.getBytesLength("tspan") == sizeof(r) &&
      prefs.getBytes("tspan", &r, sizeof(r)) == sizeof(r) &&
      r.magic == SPAN_MAGIC &&
      r.version == SPAN_VERSION &&
      r.crc == crc32Bytes(&r, offsetof(SpanRec, crc)) &&
      r.span >= MIN_TRACK_COUNTS &&
      (r.sign == 1 || r.sign == -1);

  prefs.end();

  if (ok) {

    span = r.span;
    sign = r.sign;
  }

  return ok;
}

// ============================================================================
// NVS - SAVE TRACK SPAN
// ============================================================================

bool saveSpan(int32_t span, int32_t sign) {

  Preferences prefs;

  if (!prefs.begin("pendulum", false))
    return false;

  bool ok;

  if (span <= 0) {

    prefs.remove("tspan");

    ok = true;

  } else {

    SpanRec r = {};

    r.magic = SPAN_MAGIC;
    r.version = SPAN_VERSION;
    r.span = span;
    r.sign = sign;

    r.crc = crc32Bytes(&r, offsetof(SpanRec, crc));

    ok =
        prefs.putBytes("tspan", &r, sizeof(r)) == sizeof(r);
  }

  prefs.end();

  return ok;
}

// ============================================================================
// NVS - SAVE LIVE TUNING PARAMETERS
// ============================================================================

bool saveParams(const Params &p) {

  if (!paramsValid(p))
    return false;

  ParamBlob b = {};

  b.magic = PAR_MAGIC;
  b.version = PAR_VERSION;
  b.p = p;

  b.crc = crc32Bytes(&b, offsetof(ParamBlob, crc));

  Preferences prefs;

  if (!prefs.begin("pendulum", false))
    return false;

  bool ok =
      prefs.putBytes("par", &b, sizeof(b)) == sizeof(b);

  prefs.end();

  return ok;
}
