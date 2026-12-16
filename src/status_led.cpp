#include "status_led.h"
#include "config.h"
#include <Arduino.h>
#include <atomic>

// Fail compilation if the GPIO is later assigned to existing hardware.
static_assert(STATUS_LED_PIN != RPWM && STATUS_LED_PIN != LPWM &&
              STATUS_LED_PIN != EN && STATUS_LED_PIN != R_IS &&
              STATUS_LED_PIN != L_IS && STATUS_LED_PIN != ANGLE_PIN &&
              STATUS_LED_PIN != ENC_A && STATUS_LED_PIN != ENC_B &&
              STATUS_LED_PIN != SDA_PIN && STATUS_LED_PIN != SCL_PIN &&
              STATUS_LED_PIN != BTN_START && STATUS_LED_PIN != BTN_STOP &&
              STATUS_LED_PIN != LIMIT_L && STATUS_LED_PIN != LIMIT_R,
              "Status LED GPIO conflict");

static std::atomic<uint32_t> publishedState{
    static_cast<uint32_t>(StatusLedState::Idle)};
static StatusLedLogic logic;  // control task only

void statusLedBegin() {
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, STATUS_LED_ACTIVE_HIGH ? LOW : HIGH);
  statusLedUpdate(millis());
}

void statusLedObserve(bool homing, bool armed, bool running,
                      bool startEvent, bool stopEvent,
                      uint32_t faultSeq, bool forceFault) {
  const auto next = logic.observe(homing, armed, running, startEvent,
                                  stopEvent, faultSeq, forceFault);
  publishedState.store(static_cast<uint32_t>(next), std::memory_order_relaxed);
}

void statusLedStartupFault() {
  publishedState.store(static_cast<uint32_t>(StatusLedState::Fault),
                       std::memory_order_relaxed);
}

void statusLedUpdate(uint32_t nowMs) {
  // Arduino loop only, lower priority than the 2 ms control task.
  static uint32_t epoch = 0;
  static uint32_t previousState = UINT32_MAX;
  static int previousLevel = -1;
  const uint32_t state = publishedState.load(std::memory_order_relaxed);
  if (state != previousState) {
    epoch = nowMs;  // each new state begins with LED ON
    previousState = state;
  }
  const bool on = statusLedIsOn(static_cast<StatusLedState>(state), nowMs - epoch);
  const int level = (on == STATUS_LED_ACTIVE_HIGH) ? HIGH : LOW;
  if (level != previousLevel) {
    digitalWrite(STATUS_LED_PIN, level);
    previousLevel = level;
  }
}