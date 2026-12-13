
#pragma once

#include "types.h"

// ============================================================================
// CONTROLLER - STATE MACHINE & CONTROL (CORE 1)
// V8 OPTIMIZED - 500 Hz / 11-bit PWM
// ============================================================================

class Controller {

public:

  Data d = {};
  Params P = {};
  AngleMap map = {};
  AngleEstimator est;

  // ==========================================================================
  // CART POSITION
  // ==========================================================================

  double centerRaw = 0;

  float prevPos = 0;
  float edgeRawVel = 0;

  int lastPwm = 0;

  // OPTIMIZED - High precision PWM
  float precisePwm = 0;
  bool preciseValid = false;

  bool posPrevOK = false;

  // ==========================================================================
  // CASCADE PID CONTROL
  // ==========================================================================

  float integral = 0;
  float fricLP = 0;

  float trim = 0;
  float tiltState = 0;

  // ==========================================================================
  // AUTOMATIC TRIM
  // ==========================================================================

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

  bool readyTracking = false;
  bool saveRequested = false;

  uint32_t readySince = 0;
  uint32_t nowMs = 0;
  uint32_t brakeUntil = 0;

  // ==========================================================================
  // AUTO HOMING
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
  // AUTOMATIC TRACK MEASUREMENT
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

  int tDir = 0;

  uint32_t tBestMs = 0;
  uint32_t tWinMs = 0;
  uint32_t tSlowSince = 0;

  uint32_t tFastMs = 0;

  int tFastCount = 0;
  int tLowWin = 0;

  float tCruise50 = 0;
  float tRates[3] = {0, 0, 0};

  // ==========================================================================
  // MANUAL TRACK MEASUREMENT
  // ==========================================================================

  int mLeft = 0;

  int32_t savedSpan = 0;
  int32_t savedSign = 0;

  bool forceTrack = false;

  // ==========================================================================
  // MOTOR STALL PROTECTION
  // ==========================================================================

  bool stallTracking = false;

  uint32_t stallSince = 0;

  int stallCount = 0;

  // ==========================================================================
  // SWING UP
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
  // SWING RECOVERY
  // ==========================================================================

  uint32_t recStartMs = 0;
  uint32_t recArriveMs = 0;
  uint32_t recQuietSince = 0;

  bool recArrived = false;
  bool recQuiet = false;

  int recDir = 0;

  // OPTIMIZED - Recovery direction protection
  float recBestDistance = 0;

  // ==========================================================================
  // PRBS - SYSTEM IDENTIFICATION
  // ==========================================================================

  uint16_t lfsr = 0xACE1u;

  uint32_t excNext = 0;

  int excVal = 0;

  // ==========================================================================
  // GENERAL CONTROLLER FUNCTIONS
  // ==========================================================================

  bool trackMenu() const;

  bool motionPage() const;

  float energyOf(
      float thDeg,
      float wDps
  ) const;

  void refreshMap();

  void init(const BootInfo &boot);

  void setParams(const Params &p);

  // ==========================================================================
  // SENSOR PROCESSING
  // ==========================================================================

  void updatePosition(const Sample &s);

  void updateSensors(const Sample &s);

  const char *startReason(const Sample &s) const;

  void updateReady(const Sample &s);

  // ==========================================================================
  // GENERAL CONTROL & SAFETY
  // ==========================================================================

  void resetControl();

  void brake();

  void fail(
      const char *reason,
      bool loseReference = false
  );

  void stop();

  const char *edgeRisk(float limit) const;

  float frictionComp(
      float u,
      float dt
  );

  bool stallCheck(
      const Sample &s,
      const char *msg
  );

  // ==========================================================================
  // MODE & CALIBRATION
  // ==========================================================================

  void openMode();

  void capture(const Sample &s);

  void saved(const StorageResult &result);

  // ==========================================================================
  // AUTOMATIC TRACK MEASUREMENT
  // ==========================================================================

  void startTrack(const Sample &s);

  void beginSeek(const Sample &s);

  void trackEnd(
      const char *why,
      const Sample &s
  );

  void trackTick(const Sample &s);

  void finishTrack(
      const Sample &s,
      int tRight,
      bool manual
  );

  // ==========================================================================
  // MANUAL TRACK MEASUREMENT
  // ==========================================================================

  void captureTrackM(const Sample &s);

  // ==========================================================================
  // AUTO HOMING
  // ==========================================================================

  void enterSettle(const Sample &s);

  void startHome(const Sample &s);

  void homeTick(const Sample &s);

  void settleTick(const Sample &s);

  // ==========================================================================
  // BALANCE - CASCADE PID
  // ==========================================================================

  float positionTilt(
      float dt,
      bool catching
  );

  void updateTrim(
      float dt,
      bool catching
  );

  void keepGoodTrim();

  int excitation(uint32_t ms);

  void startBalance(const Sample &s);

  // ==========================================================================
  // SWING RECOVERY
  // ==========================================================================

  bool swingRecover(
      const Sample &s,
      const char *why
  );

  void recoverTick(const Sample &s);

  // ==========================================================================
  // BALANCE CONTROL LOOP
  // ==========================================================================

  void balanceTick(const Sample &s);

  // ==========================================================================
  // ENERGY-BASED SWING UP
  // ==========================================================================

  void startSwing(const Sample &s);

  void swingTick(const Sample &s);

  // ==========================================================================
  // COMMAND & STATE MACHINE
  // ==========================================================================

  void go(
      char cmd,
      const Sample &s
  );

  void tick(
      const Sample &s,
      char cmd
  );

  bool motorActive(uint32_t ms) const;
};
