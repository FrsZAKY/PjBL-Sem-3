
#pragma once

#include "types.h"

// ============================================================================
// IP570 V9 HARDWARE OPTIMIZED
// STATE MACHINE + CONTROLLER
// Core 1 - Real-Time Control
// ============================================================================

class Controller {

public:

  // ==========================================================================
  // 01. CONTROLLER DATA AND PARAMETERS
  // ==========================================================================

  Data d = {};

  Params P = {};

  AngleMap map = {};

  AngleEstimator est;

  // ==========================================================================
  // 02. CART POSITION AND ENCODER
  // ==========================================================================

  double centerRaw = 0;

  float prevPos = 0;

  float edgeRawVel = 0;

  bool posPrevOK = false;

  // ==========================================================================
  // 03. PWM CONTROL
  // ==========================================================================

  int lastPwm = 0;

  // Float dipertahankan sampai dikonversi
  // menjadi duty hardware 11-bit.

  float precisePwm = 0;

  bool preciseValid = false;

  // ==========================================================================
  // 04. PID CONTROLLER
  // ==========================================================================

  float integral = 0;

  float fricLP = 0;

  float tiltState = 0;

  // ==========================================================================
  // 05. AUTOMATIC TRIM
  // ==========================================================================

  float trim = 0;

  float trimObs = 0;

  float trimInt = 0;

  float obsV = 0;

  float obsTh = 0;

  bool obsInit = false;

  float goodObs = 0;

  float goodInt = 0;

  uint32_t quietSince = 0;

  bool quietOn = false;

  uint32_t balStartMs = 0;

  // ==========================================================================
  // 06. SYSTEM STATE AND TIMING
  // ==========================================================================

  bool readyTracking = false;

  bool saveRequested = false;

  uint32_t readySince = 0;

  uint32_t nowMs = 0;

  uint32_t brakeUntil = 0;

  // ==========================================================================
  // 07. HOMING STATE
  // ==========================================================================

  int homeDir = 0;

  int homeProgressCount = 0;

  float homeStartPos = 0;

  float bestDistance = 0;

  uint32_t homeSince = 0;

  uint32_t progressSince = 0;

  uint32_t settleSince = 0;

  uint32_t settleQuietSince = 0;

  bool settleQuiet = false;

  // ==========================================================================
  // 08. AUTOMATIC TRACK MEASUREMENT
  // ==========================================================================

  uint32_t tStepMs = 0;

  int tBest = 0;

  int tWinCount = 0;

  int tStartCount = 0;

  int tLeft = 0;

  int tMovedLeft = 0;

  int tSeek = 0;

  int tBoost = 0;

  float tCruise = 0;

  // Arah count encoder terhadap gerakan cart.

  int tDir = 0;

  uint32_t tBestMs = 0;

  uint32_t tWinMs = 0;

  uint32_t tSlowSince = 0;

  uint32_t tFastMs = 0;

  int tFastCount = 0;

  int tLowWin = 0;

  float tCruise50 = 0;

  float tRates[3] = {
    0.0f,
    0.0f,
    0.0f
  };

  // ==========================================================================
  // 09. MANUAL TRACK AND NVS REFERENCE
  // ==========================================================================

  int mLeft = 0;

  // Lebar lintasan tersimpan di NVS.

  int32_t savedSpan = 0;

  int32_t savedSign = 0;

  bool forceTrack = false;

  // ==========================================================================
  // 10. MOTOR STALL PROTECTION
  // ==========================================================================

  bool stallTracking = false;

  uint32_t stallSince = 0;

  int stallCount = 0;

  // ==========================================================================
  // 11. SWING UP STATE
  // ==========================================================================

  uint32_t swStartMs = 0;

  uint32_t swPhaseMs = 0;

  uint32_t blindSince = 0;

  uint32_t capUntil = 0;

  float eHold = -1.0f;

  float lastSwingU = 0;

  bool swReachedTop = false;

  bool swCatching = false;

  uint32_t capturedMs = 0;

  // ==========================================================================
  // 12. SWING RECOVERY
  // ==========================================================================

  uint32_t recStartMs = 0;

  uint32_t recArriveMs = 0;

  uint32_t recQuietSince = 0;

  bool recArrived = false;

  bool recQuiet = false;

  int recDir = 0;

  float recBestDistance = 0;

  // ==========================================================================
  // 13. PRBS EXCITATION
  // ==========================================================================

  uint16_t lfsr = 0xACE1u;

  uint32_t excNext = 0;

  int excVal = 0;

  // ==========================================================================
  // 14. CONTROLLER INITIALIZATION
  // ==========================================================================

  void init(
      const BootInfo &boot
  );

  void setParams(
      const Params &p
  );

  void refreshMap();

  bool trackMenu() const;

  bool motionPage() const;

  // Energi pendulum.

  float energyOf(
      float thDeg,
      float wDps
  ) const;

  // ==========================================================================
  // 15. SENSOR PROCESSING
  // ==========================================================================

  void updatePosition(
      const Sample &s
  );

  void updateSensors(
      const Sample &s
  );

  // ==========================================================================
  // 16. V9 HARDWARE VALIDATION
  // ==========================================================================

  // Memeriksa validitas:
  // - ADC DMA
  // - Data ADC terbaru
  // - Overflow ADC
  // - Encoder PCNT
  // - GPTimer
  // - Interval sampling
  // - Stabilitas timing jika diperlukan
  // - Limit switch
  //
  // Return nullptr jika seluruh kondisi valid.

  const char *hardwareReason(
      const Sample &s,
      bool requireStable
  ) const;

  // ==========================================================================
  // 17. START CONDITION
  // ==========================================================================

  const char *startReason(
      const Sample &s
  ) const;

  void updateReady(
      const Sample &s
  );

  // ==========================================================================
  // 18. GENERAL CONTROLLER FUNCTIONS
  // ==========================================================================

  void resetControl();

  void brake();

  void fail(
      const char *reason,
      bool loseReference = false
  );

  void stop();

  // ==========================================================================
  // 19. EDGE AND MOTOR PROTECTION
  // ==========================================================================

  // Proteksi berdasarkan estimasi
  // posisi berhenti cart.

  const char *edgeRisk(
      float limit
  ) const;

  // Deteksi motor macet.

  bool stallCheck(
      const Sample &s,
      const char *msg
  );

  // ==========================================================================
  // 20. FRICTION COMPENSATION
  // ==========================================================================

  float frictionComp(
      float u,
      float dt
  );

  // ==========================================================================
  // 21. V9 MINIMUM PWM MANAGEMENT
  // ==========================================================================

  // Penerapan minimum PWM secara selektif.
  //
  // - PWM nol tetap nol.
  // - Tidak memaksakan PWM saat proteksi aktif.
  // - Tidak melampaui PWM_MAX.
  // - Digunakan sebelum soft limit
  //   dan proteksi akhir controller.
  //
  // Motor driver tidak menaikkan kembali PWM
  // setelah controller melakukan pembatasan.

  float minimumDrive(
      float u
  ) const;

  // ==========================================================================
  // 22. MODE MANAGEMENT
  // ==========================================================================

  void openMode();

  // Merekam titik kalibrasi sudut.

  void capture(
      const Sample &s
  );

  // Hasil penyimpanan kalibrasi dari Core 0.

  void saved(
      const StorageResult &result
  );

  // ==========================================================================
  // 23. AUTOMATIC TRACK MEASUREMENT
  // ==========================================================================

  void startTrack(
      const Sample &s
  );

  void beginSeek(
      const Sample &s
  );

  void trackEnd(
      const char *why,
      const Sample &s
  );

  void trackTick(
      const Sample &s
  );

  void finishTrack(
      const Sample &s,
      int tRight,
      bool manual
  );

  // ==========================================================================
  // 24. MANUAL TRACK MEASUREMENT
  // ==========================================================================

  // START di ujung kiri.
  // START kembali di ujung kanan.
  //
  // Span dan arah encoder disimpan
  // melalui NVS pada Core 0.

  void captureTrackM(
      const Sample &s
  );

  // ==========================================================================
  // 25. RIGHT END REFERENCE
  // ==========================================================================

  // Cart diletakkan secara manual di
  // ujung kanan lintasan.
  //
  // Referensi encoder dibentuk kembali
  // berdasarkan count aktual, savedSpan,
  // dan savedSign.
  //
  // Tidak perlu mengulang Track Manual
  // jika span tersimpan masih valid.

  bool referenceRight(
      const Sample &s
  );

  // ==========================================================================
  // 26. HOMING TO CENTER
  // ==========================================================================

  // confirmedRight hanya true setelah
  // pengguna mengonfirmasi posisi kanan.
  //
  // Homing dari ujung kanan hanya boleh
  // menggerakkan cart ke arah tengah.

  void startHome(
      const Sample &s,
      bool confirmedRight = false
  );

  void homeTick(
      const Sample &s
  );

  void enterSettle(
      const Sample &s
  );

  void settleTick(
      const Sample &s
  );

  // ==========================================================================
  // 27. OUTER POSITION CONTROL
  // ==========================================================================

  float positionTilt(
      float dt,
      bool catching
  );

  // ==========================================================================
  // 28. AUTOMATIC TRIM CONTROL
  // ==========================================================================

  void updateTrim(
      float dt,
      bool catching
  );

  void keepGoodTrim();

  // ==========================================================================
  // 29. EXCITATION SIGNAL
  // ==========================================================================

  int excitation(
      uint32_t ms
  );

  // ==========================================================================
  // 30. PID BALANCE CONTROL
  // ==========================================================================

  void startBalance(
      const Sample &s
  );

  void balanceTick(
      const Sample &s
  );

  // ==========================================================================
  // 31. SWING UP CONTROL
  // ==========================================================================

  void startSwing(
      const Sample &s
  );

  void swingTick(
      const Sample &s
  );

  // ==========================================================================
  // 32. SWING UP RECOVERY
  // ==========================================================================

  bool swingRecover(
      const Sample &s,
      const char *why
  );

  void recoverTick(
      const Sample &s
  );

  // ==========================================================================
  // 33. COMMAND AND STATE MACHINE
  // ==========================================================================

  void go(
      char cmd,
      const Sample &s
  );

  void tick(
      const Sample &s,
      char cmd
  );

  // ==========================================================================
  // 34. MOTOR ACTIVE STATUS
  // ==========================================================================

  // true  = driver aktif.
  // false = coast, EN LOW.
  //
  // Jika aktif dan PWM nol,
  // motor berada dalam kondisi brake.

  bool motorActive(
      uint32_t ms
  ) const;

};
