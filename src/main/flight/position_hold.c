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
 * Y3 VTOL Position Hold dispatcher:
 * - Tricopter mode (!isFixedWing()): Betaflight 2025.12.5 position hold
 * - Airplane mode (isFixedWing()): infinite C-D shuttle (C=activation point, D=toward GPS home)
 */

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#include "fc/rc_modes.h"
#include "flight/position_hold.h"

bool positionHoldIsRequested(void)
{
    return IS_RC_MODE_ACTIVE(BOXPOSHOLD);
}

#ifdef USE_POSITION_HOLD

#include "fc/rc.h"
#include "fc/runtime_config.h"
#include "flight/autopilot.h"
#include "flight/failsafe.h"
#include "flight/gps_rescue.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/vtol.h"
#include "io/gps.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "sensors/compass.h"

PG_REGISTER_WITH_RESET_TEMPLATE(posHoldConfig_t, posHoldConfig, PG_POSHOLD_CONFIG, 0);

PG_RESET_TEMPLATE(posHoldConfig_t, posHoldConfig,
    .posHoldWithoutMag = 0,
    .deadband = 5,          // percent of stick travel for roll/pitch; 0 = ignore sticks
);

typedef struct posHoldState_s {
    bool isEnabled;
    bool isControlOk;
    bool areSensorsOk;
    float deadband;
    bool useStickAdjustment;
} posHoldState_t;

static posHoldState_t posHold;

void posHoldInit(void)
{
    posHold.isEnabled = false;
    posHold.isControlOk = false;
    posHold.areSensorsOk = false;
    posHold.deadband = posHoldConfig()->deadband * 0.01f;
    posHold.useStickAdjustment = (posHoldConfig()->deadband != 0);
}

static void posHoldMcReset(void)
{
    posHold.isEnabled = false;
    posHold.isControlOk = false;
    posHold.areSensorsOk = false;
    setSticksActiveStatus(false);
    autopilotZeroAngle();
}

void positionHoldNotifyModeChange(void)
{
    DISABLE_FLIGHT_MODE(POS_HOLD_MODE);
    posHoldMcReset();
#ifdef USE_GPS_RESCUE
    gpsRescueFwPosHoldReset();
#endif
}

static void posHoldCheckSticks(void)
{
    if (failsafeIsActive()) {
        setSticksActiveStatus(false);
        return;
    }
    if (posHold.useStickAdjustment) {
        const bool sticksDeflected = (getRcDeflectionAbs(FD_ROLL) > posHold.deadband)
            || (getRcDeflectionAbs(FD_PITCH) > posHold.deadband);
        setSticksActiveStatus(sticksDeflected);
    }
}

static bool sensorsOk(void)
{
    if (!STATE(GPS_FIX)) {
        return false;
    }
    if (
#ifdef USE_MAG
        !compassIsHealthy() &&
#endif
        (!posHoldConfig()->posHoldWithoutMag || !canUseGPSHeading)) {
        return false;
    }
    return true;
}

void updatePosHold(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);

    // Disable and reset during tilt transition
    if (vtolIsTiltTransitionActive()) {
        if (posHold.isEnabled) {
            posHoldMcReset();
        }
#ifdef USE_GPS_RESCUE
        gpsRescueFwPosHoldReset();
#endif
        return;
    }

    // Airplane mode: infinite C-D shuttle (independent from Rescue A-B)
    if (isFixedWing()) {
        if (posHold.isEnabled) {
            posHoldMcReset();
        }
#ifdef USE_GPS_RESCUE
        gpsRescueFwPosHoldUpdate(FLIGHT_MODE(POS_HOLD_MODE));
#endif
        return;
    }

    // Tricopter mode: ensure FW C-D shuttle is reset
#ifdef USE_GPS_RESCUE
    gpsRescueFwPosHoldReset();
#endif

    if (FLIGHT_MODE(POS_HOLD_MODE)) {
        if (!posHold.isEnabled) {
            resetPositionControl(&gpsSol.llh, POSHOLD_TASK_RATE_HZ);
            posHold.isControlOk = true;
            posHold.areSensorsOk = false;
            posHold.isEnabled = true;
        }
    } else {
        if (posHold.isEnabled) {
            setSticksActiveStatus(false);
            autopilotZeroAngle();
            posHold.isEnabled = false;
        }
    }

    if (posHold.isEnabled && posHold.isControlOk) {
        const bool sensorsWereOk = posHold.areSensorsOk;
        posHold.areSensorsOk = sensorsOk();
        if (posHold.areSensorsOk) {
            if (!sensorsWereOk) {
                // Re-anchor on initial entry or after GPS/mag dropout
                resetPositionControl(&gpsSol.llh, POSHOLD_TASK_RATE_HZ);
            }
            posHoldCheckSticks();
            posHold.isControlOk = positionControl();
            if (!posHold.isControlOk) {
                autopilotZeroAngle();
            }
        } else {
            autopilotZeroAngle();
        }
    }
}

bool isAutopilotInControl(void)
{
    if (isFixedWing()) {
#ifdef USE_GPS_RESCUE
        return gpsRescueFwPosHoldIsControlOk();
#else
        return false;
#endif
    }
    return posHold.isEnabled && posHold.isControlOk && posHold.areSensorsOk && !autopilotAreSticksActive();
}

bool posHoldFailure(void)
{
    if (!FLIGHT_MODE(POS_HOLD_MODE)) {
        return false;
    }
    if (isFixedWing()) {
#ifdef USE_GPS_RESCUE
        return !gpsRescueFwPosHoldIsControlOk();
#else
        return true;
#endif
    }
    return (!posHold.isControlOk || !posHold.areSensorsOk);
}

#endif // USE_POSITION_HOLD
