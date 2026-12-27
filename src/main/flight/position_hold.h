/* SPDX-License-Identifier: GPL-3.0-or-later */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "common/time.h"
#include "pg/pg.h"

#define POSHOLD_TASK_RATE_HZ 100 // Hz

// Reports the AUX request only (used by msp_box.c).
bool positionHoldIsRequested(void);

#ifdef USE_POSITION_HOLD
typedef struct posHoldConfig_s {
    uint8_t posHoldWithoutMag;
    uint8_t deadband;
} posHoldConfig_t;

PG_DECLARE(posHoldConfig_t, posHoldConfig);

void posHoldInit(void);
void updatePosHold(timeUs_t currentTimeUs);
void positionHoldNotifyModeChange(void);
bool isAutopilotInControl(void);
bool posHoldFailure(void);
#endif
