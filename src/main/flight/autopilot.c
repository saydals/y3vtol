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

#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>

#include "platform.h"

#ifdef USE_POSITION_HOLD

#include "build/debug.h"
#include "common/axis.h"
#include "common/filter.h"
#include "common/maths.h"
#include "common/vector.h"
#include "flight/imu.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "sensors/gyro.h"

#include "flight/autopilot.h"

#define POSITION_P_SCALE      0.0012f
#define POSITION_I_SCALE      0.0001f
#define POSITION_D_SCALE      0.0015f
#define POSITION_A_SCALE      0.0008f
#define UPSAMPLING_CUTOFF_HZ  5.0f

#define EF_AXIS_COUNT         2

PG_REGISTER_WITH_RESET_TEMPLATE(autopilotConfig_t, autopilotConfig, PG_AUTOPILOT, 0);

PG_RESET_TEMPLATE(autopilotConfig_t, autopilotConfig,
    .positionP = 30,
    .positionI = 30,
    .positionD = 30,
    .positionA = 30,
    .positionCutoff = 80,
    .maxAngle = 50,
);

typedef struct positionPidCoeffs_s {
    float Kp;
    float Ki;
    float Kd;
    float Ka;
} positionPidCoeffs_t;

typedef struct efPidAxis_s {
    bool isStopping;
    float previousDistance;
    float previousVelocity;
    float integral;
    pt1Filter_t velocityLpf;
    pt1Filter_t accelerationLpf;
} efPidAxis_t;

typedef enum {
    // ENU earth frame axes
    LON = 0,   // X, east
    LAT        // Y, north
} axisEF_e;

typedef struct autopilotState_s {
    gpsLocation_t targetLocation;               // active / current target
    float sanityCheckDistance;
    float upsampleLpfGain;                      // Body Frame upsample filter gain for pitch and roll
    float vaLpfCutoff;                          // velocity + acceleration lowpass filter cutoff (Hz)
    bool sticksActive;
    float maxAngle;
    fpVector2_t pidSumBF;                       // pid output, updated on each GPS update, rotated to body frame
    fpVector2_t debugDistanceCm;                // ENU position error (target - current) in cm
    fpVector2_t debugVelFiltCmS;                // ENU craft velocity from GPS position derivative + PT1 in cm/s
    pt3Filter_t upsampleLpfBF[ANGLE_INDEX_COUNT];
    efPidAxis_t efAxis[EF_AXIS_COUNT];
} autopilotState_t;

static positionPidCoeffs_t positionPidCoeffs;

static autopilotState_t ap = {
    .sanityCheckDistance = 1000.0f,
    .upsampleLpfGain = 1.0f,
    .vaLpfCutoff = 0.8f,
    .sticksActive = false,
};

float autopilotAngle[ANGLE_INDEX_COUNT] = { 0.0f, 0.0f };

static void resetEFAxisFilters(efPidAxis_t *efAxis, const float vaGain)
{
    pt1FilterInit(&efAxis->velocityLpf, vaGain);
    pt1FilterInit(&efAxis->accelerationLpf, vaGain);
}

static void resetEFAxisParams(efPidAxis_t *efAxis, const float vaGain)
{
    resetEFAxisFilters(efAxis, vaGain);
    efAxis->isStopping = true; // Enter starting (deceleration) phase
    efAxis->previousDistance = 0.0f;
    efAxis->previousVelocity = 0.0f;
    efAxis->integral = 0.0f;
}

static void resetUpsampleFilters(void)
{
    for (unsigned i = 0; i < ARRAYLEN(ap.upsampleLpfBF); i++) {
        pt3FilterInit(&ap.upsampleLpfBF[i], ap.upsampleLpfGain);
    }
}

static inline float sanityCheckDistance(const float gpsGroundSpeedCmS)
{
    // Distance flown in 2s at current speed, with minimum of 10m
    return fmaxf(1000.0f, gpsGroundSpeedCmS * 2.0f);
}

void autopilotZeroAngle(void)
{
    ap.pidSumBF = (fpVector2_t){{ 0.0f, 0.0f }};
    ap.debugDistanceCm = (fpVector2_t){{ 0.0f, 0.0f }};
    ap.debugVelFiltCmS = (fpVector2_t){{ 0.0f, 0.0f }};
    for (unsigned i = 0; i < ANGLE_INDEX_COUNT; i++) {
        autopilotAngle[i] = 0.0f;
    }
    resetUpsampleFilters();
    DEBUG_SET(DEBUG_POS_HOLD, 0, 0);
    DEBUG_SET(DEBUG_POS_HOLD, 1, 0);
    DEBUG_SET(DEBUG_POS_HOLD, 2, 0);
    DEBUG_SET(DEBUG_POS_HOLD, 3, 0);
    DEBUG_SET(DEBUG_POS_HOLD, 6, 0);
    DEBUG_SET(DEBUG_POS_HOLD, 7, 0);
}

void resetPositionControl(const gpsLocation_t *initialTargetLocation, unsigned taskRateHz)
{
    ap.targetLocation = *initialTargetLocation;
    ap.sticksActive = false;
    ap.sanityCheckDistance = sanityCheckDistance(gpsSol.groundSpeed);
    for (unsigned i = 0; i < ARRAYLEN(ap.efAxis); i++) {
        resetEFAxisParams(&ap.efAxis[i], 1.0f);
    }
    const float taskInterval = 1.0f / (float)taskRateHz;
    ap.upsampleLpfGain = pt3FilterGain(UPSAMPLING_CUTOFF_HZ, taskInterval);
    autopilotZeroAngle();
}

void autopilotInit(void)
{
    const autopilotConfig_t *cfg = autopilotConfig();
    ap.sticksActive = false;
    ap.maxAngle = cfg->maxAngle;
    positionPidCoeffs.Kp = cfg->positionP * POSITION_P_SCALE;
    positionPidCoeffs.Ki = cfg->positionI * POSITION_I_SCALE;
    positionPidCoeffs.Kd = cfg->positionD * POSITION_D_SCALE;
    positionPidCoeffs.Ka = cfg->positionA * POSITION_A_SCALE;
    ap.upsampleLpfGain = pt3FilterGain(UPSAMPLING_CUTOFF_HZ, 0.01f); // assuming 100Hz task rate
    autopilotZeroAngle();
    ap.vaLpfCutoff = cfg->positionCutoff * 0.01f;
    const float vaGain = pt1FilterGain(ap.vaLpfCutoff, 0.1f); // initial guess for 10Hz GPS
    for (unsigned i = 0; i < ARRAYLEN(ap.efAxis); i++) {
        resetEFAxisParams(&ap.efAxis[i], vaGain);
    }
}

void setSticksActiveStatus(bool areSticksActive)
{
    ap.sticksActive = areSticksActive;
}

bool autopilotAreSticksActive(void)
{
    return ap.sticksActive;
}

static void setTargetLocationByAxis(const gpsLocation_t *newTargetLocation, axisEF_e efAxisIdx)
{
    if (efAxisIdx == LON) {
        ap.targetLocation.lon = newTargetLocation->lon;
    } else {
        ap.targetLocation.lat = newTargetLocation->lat;
    }
}

bool positionControl(void)
{
    const unsigned debugAxis = gyroConfig()->gyro_filter_debug_axis;
    static fpVector2_t debugGpsDistance = {{ 0.0f, 0.0f }};
    static fpVector2_t debugPidSumEF = {{ 0.0f, 0.0f }};
    static uint16_t gpsStamp = 0;

    if (gpsHasNewData(&gpsStamp)) {
        const float gpsDataInterval = constrainf(getGpsDataIntervalSeconds(), 0.05f, 2.5f);
        const float gpsDataFreq = 1.0f / gpsDataInterval;

        // Distances from current location (gpsSol.llh) to target location in ENU cm
        fpVector2_t gpsDistance;
        GPS_distance2d(&gpsSol.llh, &ap.targetLocation, &gpsDistance);
        debugGpsDistance = gpsDistance;
        ap.debugDistanceCm = gpsDistance;
        const float distanceNormCm = vector2Norm(&gpsDistance);

        // Sanity check to detect flyaway (e.g. bad or missing mag)
        if (distanceNormCm > ap.sanityCheckDistance) {
            return false;
        }

        const float vaGain = pt1FilterGain(ap.vaLpfCutoff, gpsDataInterval);
        const float iTermLeakGain = 1.0f - pt1FilterGainFromDelay(2.5f, gpsDataInterval);
        fpVector2_t pidSum = {{ 0.0f, 0.0f }};
        fpVector2_t pidDA = {{ 0.0f, 0.0f }};

        for (axisEF_e efAxisIdx = LON; efAxisIdx <= LAT; efAxisIdx++) {
            efPidAxis_t *efAxis = &ap.efAxis[efAxisIdx];
            const float axisDistance = gpsDistance.v[efAxisIdx];

            // P
            const float pidP = axisDistance * positionPidCoeffs.Kp;
            pidSum.v[efAxisIdx] += pidP;

            // I (only accumulate while in hold phase)
            efAxis->integral += efAxis->isStopping ? 0.0f : axisDistance * gpsDataInterval;
            const float pidI = efAxis->integral * positionPidCoeffs.Ki;
            pidSum.v[efAxisIdx] += pidI;

            // D (velocity derived from GPS position)
            const float velocity = (axisDistance - efAxis->previousDistance) * gpsDataFreq;
            efAxis->previousDistance = axisDistance;
            pt1FilterUpdateCutoff(&efAxis->velocityLpf, vaGain);
            const float velocityFiltered = pt1FilterApply(&efAxis->velocityLpf, velocity);
            // axisDistance = target - current, so craft ENU velocity (+East/+North) is -velocityFiltered
            ap.debugVelFiltCmS.v[efAxisIdx] = -velocityFiltered;
            float pidD = velocityFiltered * positionPidCoeffs.Kd;

            // A (filtered acceleration derived from filtered velocity)
            const float acceleration = (velocityFiltered - efAxis->previousVelocity) * gpsDataFreq;
            efAxis->previousVelocity = velocityFiltered;
            pt1FilterUpdateCutoff(&efAxis->accelerationLpf, vaGain);
            const float accelerationFiltered = pt1FilterApply(&efAxis->accelerationLpf, acceleration);
            const float pidA = accelerationFiltered * positionPidCoeffs.Ka;

            if (ap.sticksActive) {
                efAxis->isStopping = true;
                efAxis->integral *= iTermLeakGain;
                efAxis->previousDistance = 0.0f;
            } else if (efAxis->isStopping) {
                // Boost D during stopping phase after sticks return to center
                pidD *= 1.6f;
                if (velocity * velocityFiltered < 0.0f) {
                    setTargetLocationByAxis(&gpsSol.llh, efAxisIdx);
                    efAxis->previousDistance = 0.0f;
                    efAxis->isStopping = false;
                    if (ap.efAxis[LAT].isStopping == ap.efAxis[LON].isStopping) {
                        ap.sanityCheckDistance = sanityCheckDistance(1000.0f);
                    }
                }
            }
            pidDA.v[efAxisIdx] = pidD + pidA;

            if (debugAxis == (unsigned)efAxisIdx) {
                DEBUG_SET(DEBUG_AUTOPILOT_POSITION, 0, lrintf(distanceNormCm));
                DEBUG_SET(DEBUG_AUTOPILOT_POSITION, 4, lrintf(pidP * 10.0f));
                DEBUG_SET(DEBUG_AUTOPILOT_POSITION, 5, lrintf(pidI * 10.0f));
                DEBUG_SET(DEBUG_AUTOPILOT_POSITION, 6, lrintf(pidD * 10.0f));
                DEBUG_SET(DEBUG_AUTOPILOT_POSITION, 7, lrintf(pidA * 10.0f));
            }
        }

        // Limit D+A vector magnitude to avoid excessive initial braking angle
        const float maxDAAngle = 35.0f;
        const float daMag = vector2Norm(&pidDA);
        if (daMag > maxDAAngle) {
            vector2Scale(&pidDA, &pidDA, maxDAAngle / daMag);
        }

        vector2Add(&pidSum, &pidSum, &pidDA);
        debugPidSumEF = pidSum;
        fpVector2_t anglesBF;

        if (ap.sticksActive) {
            anglesBF = (fpVector2_t){{ 0.0f, 0.0f }};
            ap.targetLocation = gpsSol.llh;
            ap.sanityCheckDistance = sanityCheckDistance(gpsSol.groundSpeed);
        } else {
            // Rotate ENU earth-frame command to body frame (X forward, Y left)
            const float angle = DECIDEGREES_TO_RADIANS(attitude.values.yaw - 900);
            fpVector2_t pidBodyFrame;
            vector2Rotate(&pidBodyFrame, &pidSum, angle);
            anglesBF.v[AI_ROLL] = -pidBodyFrame.y;
            anglesBF.v[AI_PITCH] = pidBodyFrame.x;

            const float mag = vector2Norm(&anglesBF);
            if (mag > ap.maxAngle && mag > 0.0f) {
                vector2Scale(&anglesBF, &anglesBF, ap.maxAngle / mag);
            }
        }
        ap.pidSumBF = anglesBF;
    }

    // Upsample body-frame angles at task rate (100Hz) with PT3 filter
    for (unsigned i = 0; i < ANGLE_INDEX_COUNT; i++) {
        autopilotAngle[i] = pt3FilterApply(&ap.upsampleLpfBF[i], ap.pidSumBF.v[i]);
    }

    if (debugAxis < ANGLE_INDEX_COUNT) {
        DEBUG_SET(DEBUG_AUTOPILOT_POSITION, 1, lrintf(debugGpsDistance.v[debugAxis]));
        DEBUG_SET(DEBUG_AUTOPILOT_POSITION, 2, lrintf(debugPidSumEF.v[debugAxis] * 10.0f));
        DEBUG_SET(DEBUG_AUTOPILOT_POSITION, 3, lrintf(autopilotAngle[debugAxis] * 10.0f));
    }

    DEBUG_SET(DEBUG_POS_HOLD, 0, (int16_t)constrain(lrintf(ap.debugDistanceCm.v[LON]), -32000, 32000));
    DEBUG_SET(DEBUG_POS_HOLD, 1, (int16_t)constrain(lrintf(ap.debugDistanceCm.v[LAT]), -32000, 32000));
    DEBUG_SET(DEBUG_POS_HOLD, 2, (int16_t)constrain(lrintf(ap.debugVelFiltCmS.v[LON]), -32000, 32000));
    DEBUG_SET(DEBUG_POS_HOLD, 3, (int16_t)constrain(lrintf(ap.debugVelFiltCmS.v[LAT]), -32000, 32000));
    DEBUG_SET(DEBUG_POS_HOLD, 6, (int16_t)constrain(lrintf(autopilotAngle[AI_ROLL] * 10.0f), -1800, 1800));
    DEBUG_SET(DEBUG_POS_HOLD, 7, (int16_t)constrain(lrintf(autopilotAngle[AI_PITCH] * 10.0f), -1800, 1800));

    return true;
}

#endif // USE_POSITION_HOLD
