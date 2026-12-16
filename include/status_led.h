#pragma once

#include <stdint.h>

// GPIO16, active HIGH (LED anode via resistor, cathode GND).
constexpr int STATUS_LED_PIN = 16;
constexpr bool STATUS_LED_ACTIVE_HIGH = true;

enum class StatusLedState : uint32_t {
  Idle, Homing, Armed, Run, Fault
};

// Pure indicator logic. Does not issue any motor or controller command.
struct StatusLedLogic {
  bool faultLatched = false;
  uint32_t lastFaultSeq = 0;

  StatusLedState observe(bool homing, bool armed, bool running,
                        bool startEvent, bool stopEvent,
                        uint32_t faultSeq, bool forceFault = false) {
    const bool newFault = faultSeq != lastFaultSeq;
    lastFaultSeq = faultSeq;
    if (newFault || stopEvent || forceFault) faultLatched = true;
    else if (startEvent) faultLatched = false;

    if (faultLatched) return StatusLedState::Fault;
    if (running) return StatusLedState::Run;
    if (homing) return StatusLedState::Homing;
    if (armed) return StatusLedState::Armed;
    return StatusLedState::Idle;
  }
};

inline bool statusLedIsOn(StatusLedState state, uint32_t elapsedMs) {
  switch (state) {
    case StatusLedState::Idle:   return elapsedMs % 2000u < 100u;
    case StatusLedState::Homing: return elapsedMs % 1000u < 500u;
    case StatusLedState::Armed:  return elapsedMs % 500u < 250u;
    case StatusLedState::Run:    return true;
    case StatusLedState::Fault:  return elapsedMs % 200u < 100u;
  }
  return false;
}

void statusLedBegin();
void statusLedUpdate(uint32_t nowMs);
// Called only by Core 1 control task, after actual state/protection processing.
void statusLedObserve(bool homing, bool armed, bool running,
                      bool startEvent, bool stopEvent,
                      uint32_t faultSeq, bool forceFault = false);
// Initialization failures: only used when the normal control task cannot run.
void statusLedStartupFault();