
#pragma once

#include "types.h"

// ============================================================================
// IP570 V9.1 - OPTIMIZED ORIGINAL LOGIC
//
// Control Algorithm : Original V8
// Hardware          : V9 Optimized
//
// Cascade PID
// Continuous Friction Compensation
// Automatic Trim
// Energy-Based Swing Up
// Automatic Swing Recovery
// Hardware ADC DMA + GPTimer + PCNT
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
  // 02. CART POSITION AND ENCODER - ORIGINAL V8
  // ==========================================================================

  double centerRaw = 0;

  float prevPos = 0;

  float edgeRawVel = 0;

  bool posPrevOK = false;


  // ==========================================================================
  // 03. PWM OUTPUT - V9 HARDWARE
  // ==========================================================================

  int lastPwm = 0;

  // Mempertahankan hasil perhitungan
  // float sebelum konversi hardware.

  float precisePwm = 0;

  bool preciseValid = false;


  // ==========================================================================
  // 04. PID CONTROL - ORIGINAL V8
  // ==========================================================================

  float integral = 0;

  float fricLP = 0;

  float tiltState = 0;


  // ==========================================================================
  // 05. AUTOMATIC TRIM - ORIGINAL V8
  // ==========================================================================

  // Koreksi miring otomatis yang
  // dipertahankan antar-START.

  float trim = 0;

  // Trim observer + integral posisi.

  float trimObs = 0;

  float trimInt = 0;

  // Observer kecepatan dan sudut.

  float obsV = 0;

  float obsTh = 0;

  bool obsInit = false;

  // Nilai trim terakhir ketika
  // pendulum berada dalam kondisi tenang.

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
  // 08. AUTOMATIC TRACK MEASUREMENT - ORIGINAL V8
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

  // Arah perubahan encoder terhadap
  // arah pergerakan motor.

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

  // Encoder count ujung kiri
  // saat Track Manual.

  int mLeft = 0;

  // Lebar lintasan dan arah encoder
  // yang tersimpan di NVS.

  int32_t savedSpan = 0;

  int32_t savedSign = 0;

  bool forceTrack = false;


  // ==========================================================================
  // 10. MOTOR STALL PROTECTION - ORIGINAL V8
  // ==========================================================================

  bool stallTracking = false;

  uint32_t stallSince = 0;

  int stallCount = 0;


  // ==========================================================================
  // 11. SWING UP STATE - ORIGINAL V8
  // ==========================================================================

  uint32_t swStartMs = 0;

  // Recovery-only PWM slew state; Params/NVS unchanged.
  float recPWM = 0.0f;

  // Active Swing Recovery only; not part of Params/NVS or telemetry schema.
  bool swRotationValid = false;
  uint32_t swRotationLastMs = 0;
  float swRotationLast = 0.0f;
  float swRotationNet = 0.0f;
  void resetSwingRotations();
  bool swingThreeRotations(const Sample &s);
  void activeRecoverTick(const Sample &s);

  uint32_t swPhaseMs = 0;

  uint32_t blindSince = 0;

  uint32_t capUntil = 0;

  // Estimasi energi pendulum.

  float eHold = -1.0f;

  float lastSwingU = 0;

  bool swReachedTop = false;

  bool swCatching = false;

  uint32_t capturedMs = 0;


  // ==========================================================================
  // 12. SWING RECOVERY - ORIGINAL V8
  // ==========================================================================

  uint32_t recStartMs = 0;

  uint32_t recArriveMs = 0;

  uint32_t recQuietSince = 0;

  bool recArrived = false;

  bool recQuiet = false;

  int recDir = 0;

  // Dipertahankan untuk pemeriksaan
  // arah pergerakan saat recovery.

  float recBestDistance = 0;


  // ==========================================================================
  // 13. PRBS EXCITATION - ORIGINAL V8
  // ==========================================================================

  // Digunakan untuk Closed-Loop
  // Black Box System Identification.

  uint16_t lfsr = 0xACE1u;

  uint32_t excNext = 0;

  int excVal = 0;


  // ==========================================================================
  // 14. GENERAL CONTROLLER INFORMATION
  // ==========================================================================

  bool trackMenu() const;

  bool motionPage() const;

  // Menghitung energi pendulum:
  //
  // E = cos(theta) + L*omega^2/(2*g)

  float energyOf(
      float thDeg,
      float wDps
  ) const;


  // ==========================================================================
  // 15. CONTROLLER INITIALIZATION
  // ==========================================================================

  void init(
      const BootInfo &boot
  );

  void setParams(
      const Params &p
  );

  void refreshMap();


  // ==========================================================================
  // 16. SENSOR PROCESSING - ORIGINAL V8
  // ==========================================================================

  // Posisi dan kecepatan cart
  // berdasarkan encoder PCNT.

  void updatePosition(
      const Sample &s
  );

  // Sudut, kecepatan sudut,
  // dan energi pendulum.

  void updateSensors(
      const Sample &s
  );


  // ==========================================================================
  // 17. HARDWARE VALIDATION - V9
  // ==========================================================================

  // Validasi ADC DMA, GPTimer,
  // encoder, dan limit switch.
  //
  // Validitas hardware ADC harus
  // dibedakan dari validitas sudut.
  //
  // Sektor buta potensiometer bukan
  // berarti ADC DMA mengalami error.
  //
  // Return nullptr jika kondisi valid.

  const char *hardwareReason(
      const Sample &s,
      bool requireStable
  ) const;


  // ==========================================================================
  // 18. START CONDITION
  // ==========================================================================

  // Syarat START berdasarkan V8,
  // ditambah pemeriksaan hardware.

  const char *startReason(
      const Sample &s
  ) const;

  void updateReady(
      const Sample &s
  );


  // ==========================================================================
  // 19. GENERAL CONTROL FUNCTIONS
  // ==========================================================================

  void resetControl();

  void brake();

  void fail(
      const char *reason,
      bool loseReference = false
  );

  void stop();


  // ==========================================================================
  // 20. EDGE PROTECTION - ORIGINAL V8
  // ==========================================================================

  // Prediksi posisi berhenti cart:
  //
  // pStop = posisi + kecepatan * waktu rem
  //
  // Cart boleh bergerak cepat ketika
  // menangkap pendulum, selama posisi
  // berhenti masih dalam batas aman.

  const char *edgeRisk(
      float limit
  ) const;


  // ==========================================================================
  // 21. MOTOR STALL DETECTION - ORIGINAL V8
  // ==========================================================================

  bool stallCheck(
      const Sample &s,
      const char *msg
  );


  // ==========================================================================
  // 22. CONTINUOUS FRICTION COMPENSATION - ORIGINAL V8
  // ==========================================================================

  // Rumus:
  //
  // out = u + FRIC * tanh(LPF(u) / FRICW)
  //
  // Tidak menggunakan:
  // - Minimum PWM paksa 250
  // - Deadband PWM 5
  // - Fungsi minimumDrive()
  //
  // Tujuannya menjaga respons motor
  // tetap halus ketika sudut mendekati nol.

  float frictionComp(
      float u,
      float dt
  );


  // ==========================================================================
  // 23. MODE MANAGEMENT
  // ==========================================================================

  // Menangani:
  // - Calibration
  // - Balance
  // - Swing Up
  // - Track
  // - Track Manual
  // - PID Tuning

  void openMode();


  // ==========================================================================
  // 24. ANGLE CALIBRATION - ORIGINAL V8
  // ==========================================================================

  void capture(
      const Sample &s
  );

  void saved(
      const StorageResult &result
  );


  // ==========================================================================
  // 25. AUTOMATIC TRACK MEASUREMENT - ORIGINAL V8
  // ==========================================================================

  // Fungsi asli dipertahankan.
  //
  // Aktivasi mode mengikuti
  // ALLOW_STALL_TRACK di config.h.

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
  // 26. MANUAL TRACK MEASUREMENT
  // ==========================================================================

  // START pertama di ujung kiri.
  // START kedua di ujung kanan.
  //
  // Span dan arah encoder disimpan
  // melalui NVS pada Core 0.

  void captureTrackM(
      const Sample &s
  );


  // ==========================================================================
  // 27. RIGHT END REFERENCE
  // ==========================================================================

  // Fitur workflow terbaru.
  //
  // Pengguna mengonfirmasi posisi
  // cart di ujung kanan.
  //
  // Encoder kemudian direferensikan
  // menggunakan span tersimpan.
  //
  // Tidak mengubah algoritma PID
  // maupun Energy-Based Swing Up.

  bool referenceRight(
      const Sample &s
  );


  // ==========================================================================
  // 28. HOMING TO CENTER
  // ==========================================================================

  // confirmedRight hanya true setelah
  // posisi kanan dikonfirmasi.
  //
  // Parameter kecepatan dan logika
  // homing tetap berdasarkan V8.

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
  // 29. OUTER POSITION CONTROLLER - ORIGINAL V8
  // ==========================================================================

  // Posisi cart -> target sudut.
  //
  // Menggunakan parameter:
  // - posKp
  // - posKd
  // - posMaxTilt
  // - posTiltRate
  //
  // Termasuk tambahan damping
  // dan koreksi ketika catching.

  float positionTilt(
      float dt,
      bool catching
  );


  // ==========================================================================
  // 30. AUTOMATIC TRIM - ORIGINAL V8
  // ==========================================================================

  // Pengamat akselerasi cart dan
  // integral posisi untuk mengoreksi
  // kesalahan titik nol sudut.

  void updateTrim(
      float dt,
      bool catching
  );

  // Mempertahankan nilai trim
  // terakhir pada kondisi tenang.

  void keepGoodTrim();


  // ==========================================================================
  // 31. PRBS EXCITATION - ORIGINAL V8
  // ==========================================================================

  int excitation(
      uint32_t ms
  );


  // ==========================================================================
  // 32. CASCADE PID BALANCE - ORIGINAL V8
  // ==========================================================================

  // Inner loop:
  //
  // u = KP*error
  //   + KI*integral
  //   + KD*omega
  //
  // Output = clamp(frictionComp(u) + PRBS).
  // PRBS hanya aktif pada manual Balance.
  // Telemetry u = PID sebelum kompensasi.
  //
  // Integral anti-windup tetap
  // mengikuti algoritma V8.

  void startBalance(
      const Sample &s
  );

  void balanceTick(
      const Sample &s
  );


  // ==========================================================================
  // 33. ENERGY-BASED SWING UP - ORIGINAL V8
  // ==========================================================================

  // Swing dimulai dengan kick
  // mengikuti periode alami.
  //
  // Pompa energi:
  //
  // u = SKE*(E-Eref)*sin(theta)
  //
  // Dilanjutkan koreksi posisi
  // dan kecepatan cart.
  //
  // Jika memenuhi syarat capture,
  // controller beralih ke PID Balance.

  void startSwing(
      const Sample &s
  );

  void swingTick(
      const Sample &s
  );


  // ==========================================================================
  // 34. AUTOMATIC SWING RECOVERY - ORIGINAL V8
  // ==========================================================================

  // Jika gagal Balance dalam mode Swing:
  //
  // - Rem cart
  // - Kembali menuju tengah
  // - Tunggu cart stabil
  // - Lanjutkan Swing
  //
  // Recovery normal: tiga putaran terkonfirmasi, redam dan kick ulang.
  // Tidak ada batas jumlah retry; watchdog sesi tetap membatasi waktu aktif.
  //
  // Proteksi hardware, batas lintasan,
  // timeout recovery, dan STOP
  // tetap berlaku.

  bool swingRecover(
      const Sample &s,
      const char *why
  );

  void recoverTick(
      const Sample &s
  );


  // ==========================================================================
  // 35. COMMAND AND STATE MACHINE
  // ==========================================================================

  // Serial command dan pemilihan mode.

  void go(
      char cmd,
      const Sample &s
  );

  // Satu siklus controller.
  //
  // Dipanggil oleh GPTimer task
  // pada Core 1.

  void tick(
      const Sample &s,
      char cmd
  );


  // ==========================================================================
  // 36. MOTOR ENABLE STATUS
  // ==========================================================================

  // true:
  // Driver aktif, PWM 0 = brake.
  //
  // false:
  // Driver disabled, motor coast.

  bool motorActive(
      uint32_t ms
  ) const;

};