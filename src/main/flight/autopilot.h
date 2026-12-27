/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Betaflight. If not, see <http://www.gnu.org/licenses/>.
 *
 * Ported from Betaflight 2025.12.5 autopilot_multirotor (position hold only).
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "common/axis.h"
#include "io/gps.h"
#include "pg/pg.h"

typedef struct autopilotConfig_s {
    uint8_t positionP;
    uint8_t positionI;
    uint8_t positionD;
    uint8_t positionA;
    uint8_t positionCutoff;
    uint8_t maxAngle;
} autopilotConfig_t;

PG_DECLARE(autopilotConfig_t, autopilotConfig);

extern float autopilotAngle[ANGLE_INDEX_COUNT]; // degrees

void autopilotInit(void);
void setSticksActiveStatus(bool areSticksActive);
bool autopilotAreSticksActive(void);
void resetPositionControl(const gpsLocation_t *initialTargetLocation, unsigned taskRateHz);
void autopilotZeroAngle(void);
bool positionControl(void);
