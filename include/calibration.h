
#pragma once

#include "types.h"
#include <Preferences.h>

// ============================================================================
// ADC VALIDATION
// ============================================================================

bool adcValid(int adc);

const char *calStepWhy(
    int step,
    const int32_t *a,
    int adc
);

bool angleAdcChecks(const int32_t *a);

// ============================================================================
// ANGLE CALIBRATION VALIDATION
// ============================================================================

uint32_t angleCalCRC(const AngleCal &c);

bool angleCalValid(const AngleCal &c);

bool slopeOK(float dk, float dAng);

// ============================================================================
// ANGLE MAPPING
// ============================================================================

AngleMap buildMap(
    const AngleCal &c,
    bool calOK
);

bool mapAngle(
    const AngleMap &m,
    int adc,
    float &out
);

bool nearEdge(
    const AngleMap &m,
    float th,
    float tol
);

// ============================================================================
// NVS - ANGLE CALIBRATION
// ============================================================================

bool readAngleSlot(
    Preferences &prefs,
    uint8_t slot,
    AngleCal &c
);

bool loadAngleCal(
    AngleCal &out,
    bool &migrated
);

StorageResult saveAngleCal(
    const AngleCal &draft
);

// ============================================================================
// NVS - LIVE TUNING PARAMETERS
// ============================================================================

bool loadParams(Params &p);

bool saveParams(const Params &p);

// ============================================================================
// NVS - TRACK SPAN
// ============================================================================

bool loadSpan(
    int32_t &span,
    int32_t &sign
);

bool saveSpan(
    int32_t span,
    int32_t sign
);
