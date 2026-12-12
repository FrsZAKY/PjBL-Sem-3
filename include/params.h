
#pragma once

#include "types.h"

// ============================================================================
// LIVE TUNING PARAMETER TABLE
// ============================================================================

extern const ParamInfo PTAB[30];

constexpr int PTAB_N =
    int(sizeof(PTAB) / sizeof(PTAB[0]));

// ============================================================================
// PARAMETER MANAGEMENT
// ============================================================================

// Mengambil seluruh parameter default
Params defaultParams();

// Memeriksa validitas parameter
bool paramsValid(const Params &p);

// Mencari parameter berdasarkan nama
int findParam(const char *name);
