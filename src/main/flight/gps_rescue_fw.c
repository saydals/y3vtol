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
 *  [Y3 VTOL 고정익 모드 전용 GPS Rescue 시스템]
 *  - 모든 경유 비행(Waypoint, 이륙방향 A포인트 경유, 단독 무한셔틀) 제거
 *  - 귀환 시 홈포인트로 직접 비행(FLY_HOME) 후 홈 근처(descentDistanceM)에서
 *    A-B 셔틀 왕복 대기/하강(SHUTTLE -> SHUTTLE_DESCENT) 및 최종 착륙 수행
 *  - PID Profile 3을 고정익 레스큐 튜닝 파라미터 테이블로 사용
 */

#include <stdint.h>
#include <stdlib.h>
#include <math.h>

#include "platform.h"

#ifdef USE_GPS_RESCUE

#include "build/debug.h"

#include "common/axis.h"
#include "common/filter.h"
#include "common/maths.h"
#include "common/utils.h"

#include "drivers/time.h"

#include "io/gps.h"

#include "config/config.h"
#include "fc/core.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/pid.h"
#include "flight/position.h"

#include "rx/rx.h"

#include "sensors/acceleration.h"

#include "gps_rescue.h"
#ifdef USE_POSITION_HOLD
#include "flight/position_hold.h"
#endif

#define GPS_RESCUE_MAX_YAW_RATE              180
#define ATTAIN_ALT_TIMEOUT_US                3000000

#define VELOCITY_KP                          3.00f
#define VELOCITY_KI                          0.70f

#define ALT_DEADBAND_M                       0.3f
#define ALT_I_LIMIT                          20.0f
#define ALT_ERR_LIMIT_SHUTTLE_M              10.0f
#define ALT_ERR_LIMIT_FLYHOME_M              5.0f

#define BANK_FF_MAX_DEG                      -36.0f

#define HEADING_HYST_LOW_DEG                 30.0f
#define HEADING_HYST_HIGH_DEG                45.0f
#define YAW_I_LIMIT                          (GPS_RESCUE_MAX_YAW_RATE * 0.3f)

#define BANK_BOOST_FLYHOME                   4.0f

#define HEADING_LATCH_ON_DEG                 160.0f
#define HEADING_LATCH_OFF_DEG                60.0f

#define MAX_PITCH_SHUTTLE_DEG                15.0f
#define MAX_PITCH_FLYHOME_DEG                20.0f
#define DESCENT_HOME_TRACK_ALT_M             5.0f

typedef struct {
    float maxAltitudeCm;
    float returnAltitudeCm;
    float targetAltitudeCm;
    float targetLandingAltitudeCm;
    float targetVelocityCmS;
    float descentDistanceM;
    int8_t secondsFailing;
    float yawAttenuator;
    float disarmThreshold;
    uint32_t distanceToTargetCm;
    int32_t directionToTargetCd;
} fwRescueIntent_s;

typedef struct {
    float currentAltitudeCm;
    float distanceToHomeCm;
    float distanceToHomeM;
    uint16_t groundSpeedCmS;
    int16_t directionToHome;
    float accMagnitude;
    bool healthy;
    float errorAngle;
    float gpsDataIntervalSeconds;
    float altitudeDataIntervalSeconds;
    float gpsRescueTaskIntervalSeconds;
    float velocityToHomeCmS;
    float absErrorAngle;
    float imuYawCogGain;
} fwRescueSensorData_s;

typedef struct {
    rescuePhase_e phase;
    rescueFailureState_e failure;
    fwRescueSensorData_s sensor;
    fwRescueIntent_s intent;
    bool isAvailable;
} fwRescueState_s;

static float ascendPitch     = -30.0f;
static float midPitch        =   0.0f;
static float landingPitch    = -10.0f;
static float altHoldGain     =   2.5f;
static float bankGain        =   1.0f;
static float bankPitchGain   =   0.3f;

static float sbankGain       =   0.5f;
static float sbankPitchGain  =   0.2f;
static float bankYawGain     =   1.0f;
static float shuttleDistance =  50.0f;
static float shuttleCount    =   0.0f;
static float descentAlt      =  20.0f;
static float landingSpeed    = 100.0f;
static float landingAlt      =   1.0f;
static float headingYawGain  =   1.0f;

static gpsLocation_t rescuePointA;
static gpsLocation_t shuttlePointA;
static gpsLocation_t shuttlePointB;
static bool          aPointValid = false;
static bool          shuttleTargetB = false;
static bool          rescueDoNothingFromGpsFailure = false;
static float         currentShuttleTrips = 0.0f;
static int32_t       currentVCLat = 0;
static int32_t       currentVCLon = 0;
static bool          descentAltReached = false;
static int8_t        turnDirectionSign = 0;
static bool          isDescentFalling = false;
static bool          descentFallAligned = false;

static float         rescueThrottle;
static float         rescueYaw;
static timeUs_t      landingStartTime = 0;
static timeUs_t      attainAltStartTime = 0;
static bool          smoothedPitchNeedsReset = false;

#ifdef USE_MAG
static bool          magForceDisable = false;
#endif
static bool          newGPSData = false;

static pt2Filter_t   throttleDLpf;
static pt1Filter_t   velocityDLpf;
static pt3Filter_t   velocityUpsampleLpf;

static fwRescueState_s rescueState;
static rescuePhase_e   lastPhase = RESCUE_IDLE;

static float velocityIterm       = 0.0f;
static float altitudePitchIterm  = 0.0f;
static float yawHeadingIterm     = 0.0f;
static float lastRescueYaw       = 0.0f;
static float prevDistanceToHomeCm = 0.0f;
static float prevAltM            = 0.0f;
static bool  prevAltMInitialized = false;

static float cpaDistToTargetCm   = -1.0f;
static bool  cpaWasClosing       = false;

static float smoothedPitch = 0.0f;
static bool  smoothedPitchInitialized = false;

static float convertPidToPitchDeg(float pidValue);
static void  initShuttlePoints(void);
static bool  isShuttlePhase(rescuePhase_e phase);
static void  rescueAttainPosition(void);
static void  performSanityChecks(void);
static void  sensorUpdate(void);
static bool  checkGPSRescueIsAvailable(void);
static void  setReturnAltitude(void);
static void  disarmOnImpact(void);
static void  initialiseRescueValues(void);
static float calculateVelocityThrottle(void);
static float calculateAltitudePitch(float altErrM, bool isShuttle, bool descentAllowed);
static void  handleShuttlePhase(void);
static void  handleShuttleDescentPhase(void);
static void  handleDescentPhase(void);
static void  handleLandingPhase(void);
static void  handleDoNothingPhase(void);
static float getSmartHeadingError(float currentError);
static void  updateRescueParams(void);

static bool fwCPATouchCheck(float dCm, float activationThresholdCm, float proximityCeilCm,
                            float *pCpDist, bool *pCpClosing)
{
    bool touched = false;

    if (dCm < proximityCeilCm) {
        touched = true;
    } else if (dCm < activationThresholdCm) {
        if (*pCpDist <= GPS_RESCUE_CPA_UNINITIALIZED || *pCpDist >= GPS_RESCUE_CPA_RESET_CM) {
            *pCpDist = dCm;
            *pCpClosing = true;
        } else {
            if (dCm < *pCpDist - GPS_RESCUE_CPA_HYSTERESIS_CM) {
                *pCpDist = dCm;
                *pCpClosing = true;
            } else if (dCm > *pCpDist + GPS_RESCUE_CPA_HYSTERESIS_CM) {
                if (*pCpClosing) {
                    touched = true;
                }
                *pCpClosing = false;
            }
        }
    }

    if (touched) {
        *pCpDist = GPS_RESCUE_CPA_RESET_CM;
        *pCpClosing = true;
    }

    return touched;
}

void gpsRescueFwInit(void)
{
    updateRescueParams();

    rescueState.sensor.gpsRescueTaskIntervalSeconds = HZ_TO_INTERVAL(TASK_GPS_RESCUE_RATE_HZ);
    float cutoffHz, gain;

    cutoffHz = positionConfig()->altitude_d_lpf / 100.0f;
    gain = pt2FilterGain(cutoffHz, rescueState.sensor.gpsRescueTaskIntervalSeconds);
    pt2FilterInit(&throttleDLpf, gain);

    // Both controllers initialize at boot, regardless of the selected profile.
    cutoffHz = gpsRescueConfigs(VTOL_PROFILE_AIRPLANE)->pitchCutoffHz / 100.0f;
    gain = pt1FilterGain(cutoffHz, rescueState.sensor.gpsRescueTaskIntervalSeconds);
    pt1FilterInit(&velocityDLpf, gain);

    cutoffHz *= 4.0f;
    gain = pt3FilterGain(cutoffHz, rescueState.sensor.gpsRescueTaskIntervalSeconds);
    pt3FilterInit(&velocityUpsampleLpf, gain);

#ifdef USE_POSITION_HOLD
    gpsRescueFwPosHoldInit();
#endif
}

void gpsRescueFwNewGpsData(void)
{
    newGPSData = true;
}

void gpsRescueFwSyncMaxAltitude(float maxAltCm)
{
    if (maxAltCm > rescueState.intent.maxAltitudeCm) {
        rescueState.intent.maxAltitudeCm = maxAltCm;
    }
}

void gpsRescueFwResetOnModeChange(void)
{
    rescueState.phase = RESCUE_IDLE;
    rescueState.failure = RESCUE_HEALTHY;
    lastPhase = RESCUE_IDLE;
    aPointValid = false;
    shuttleTargetB = false;
    currentShuttleTrips = 0.0f;
    descentAltReached = false;
    turnDirectionSign = 0;
    isDescentFalling = false;
    descentFallAligned = false;
    velocityIterm = 0.0f;
    altitudePitchIterm = 0.0f;
    yawHeadingIterm = 0.0f;
    lastRescueYaw = 0.0f;
    rescueYaw = 0.0f;
    landingStartTime = 0;
    attainAltStartTime = 0;
    cpaDistToTargetCm = GPS_RESCUE_CPA_UNINITIALIZED;
    cpaWasClosing = false;
    smoothedPitchInitialized = false;
    smoothedPitchNeedsReset = true;
}

static void fwRescueStart(void)
{
    updateRescueParams();
    rescueState.phase = RESCUE_INITIALIZE;
}

static void fwRescueStop(void)
{
    rescueState.phase = RESCUE_IDLE;
}

static bool isShuttlePhase(rescuePhase_e phase)
{
    return (phase == RESCUE_SHUTTLE || phase == RESCUE_SHUTTLE_DESCENT);
}

static float convertPidToPitchDeg(float pidValue)
{
    pidValue = constrainf(pidValue, 0.0f, 250.0f);
    return constrainf(100.0f - pidValue, -75.0f, 60.0f);
}

static float calculateVelocityThrottle(void)
{
    const float targetVelocity  = rescueState.intent.targetVelocityCmS;
    const float currentVelocity = rescueState.sensor.groundSpeedCmS;
    const float velocityError   = targetVelocity - currentVelocity;
    const float dt              = rescueState.sensor.gpsRescueTaskIntervalSeconds;

    float filteredVelocityError = pt1FilterApply(&velocityDLpf, velocityError);
    float proportional = VELOCITY_KP * filteredVelocityError;

    velocityIterm += VELOCITY_KI * velocityError * dt;
    const float throttleHover = gpsRescueConfig()->throttleHover;
    const float throttleMax   = gpsRescueConfig()->throttleMax;
    const float iLimit        = fmaxf(fabsf((throttleMax - 150.0f) - throttleHover), 50.0f);
    velocityIterm = constrainf(velocityIterm, -iLimit, iLimit);

    float bankBoost = 0.0f;
    if (rescueState.phase == RESCUE_FLY_HOME || rescueState.phase == RESCUE_ATTAIN_ALT) {
        bankBoost = fabsf(gpsRescueAngle[AI_ROLL] / 100.0f) * BANK_BOOST_FLYHOME;
    }

    float throttleCmd = throttleHover + proportional + velocityIterm + bankBoost;
    float hoverMin;
    if (rescueState.phase == RESCUE_DESCENT) {
        hoverMin = (float)(gpsRescueConfig()->throttleMin);
    } else {
        hoverMin = fmaxf(throttleHover - 150.0f, (float)(gpsRescueConfig()->throttleMin + 10));
    }
    float hoverMax = fminf(throttleHover + 300.0f, throttleMax - 100.0f);
    float throttleCmdConstrained = constrainf(throttleCmd, hoverMin, hoverMax);

    return pt2FilterApply(&throttleDLpf, throttleCmdConstrained);
}

static float calculateAltitudePitch(float altErrM, bool isShuttle, bool descentAllowed)
{
    float errLimit = isShuttle ? ALT_ERR_LIMIT_SHUTTLE_M : ALT_ERR_LIMIT_FLYHOME_M;
    altErrM = constrainf(altErrM, -errLimit, errLimit);

    float pTerm = altHoldGain * altErrM * 200.0f;

    const float dt = rescueState.sensor.gpsRescueTaskIntervalSeconds;
    float currentAltM = rescueState.sensor.currentAltitudeCm * 0.01f;
    if (!prevAltMInitialized) {
        prevAltM = currentAltM;
        prevAltMInitialized = true;
    }
    float climbRateM = (currentAltM - prevAltM) / fmaxf(dt, 0.01f);
    climbRateM = constrainf(climbRateM, -10.0f, 10.0f);
    prevAltM = currentAltM;

    float damping = climbRateM * 100.0f;
    float bankDeg = fabsf(attitude.values.roll / 10.0f);
    float currentBankPitchGain = isShuttle ? sbankPitchGain : bankPitchGain;
    float bankFF = fmaxf(-(bankDeg * currentBankPitchGain / 2.0f), BANK_FF_MAX_DEG) * 100.0f;

    if (fabsf(altErrM) > ALT_DEADBAND_M) {
        altitudePitchIterm += altErrM * dt;
    }
    altitudePitchIterm = constrainf(altitudePitchIterm, -ALT_I_LIMIT, ALT_I_LIMIT);

    float pitchLimit = isShuttle ? MAX_PITCH_SHUTTLE_DEG : MAX_PITCH_FLYHOME_DEG;
    float outputMin = -pitchLimit * 100.0f;
    float outputMax = descentAllowed ? (pitchLimit * 100.0f) : 0.0f;

    float piOutput = pTerm + (altitudePitchIterm * 100.0f);
    if (piOutput < outputMin) {
        if (pTerm > outputMin) {
            altitudePitchIterm = (outputMin - pTerm) / 100.0f;
        }
        piOutput = outputMin;
    } else if (piOutput > outputMax) {
        if (pTerm < outputMax) {
            altitudePitchIterm = (outputMax - pTerm) / 100.0f;
        }
        piOutput = outputMax;
    }
    altitudePitchIterm = constrainf(altitudePitchIterm, -ALT_I_LIMIT, ALT_I_LIMIT);

    float rawPitch = piOutput + bankFF + damping;
    float rawPitchLimited = constrainf(rawPitch, outputMin, outputMax);
    float targetFinalPitch = (midPitch * 100.0f) + rawPitchLimited;

    if (!smoothedPitchInitialized || smoothedPitchNeedsReset) {
        const float midPitchCd = midPitch * 100.0f;
        smoothedPitch = constrainf(attitude.values.pitch * 10.0f, midPitchCd + outputMin, midPitchCd + outputMax);
        smoothedPitchInitialized = true;
        smoothedPitchNeedsReset = false;
    }

    const float cutoff = 2.0f;
    const float alpha = (2.0f * M_PIf * dt * cutoff) / (2.0f * M_PIf * dt * cutoff + 1.0f);
    smoothedPitch += alpha * (targetFinalPitch - smoothedPitch);

    return smoothedPitch;
}

static void initShuttlePoints(void)
{
    shuttlePointA = rescuePointA;

    int32_t dLat = GPS_home[0] - shuttlePointA.lat;
    int32_t dLon = GPS_home[1] - shuttlePointA.lon;

    float latDegF = (float)shuttlePointA.lat * 1e-7f;
    float cosLat = fmaxf(fabsf(cosf(DEGREES_TO_RADIANS(latDegF))), 0.01f);

    float dLonMeter = (float)dLon * 111111.0f * cosLat / 1e7f;
    float dLatMeter = (float)dLat * 111111.0f / 1e7f;

    float angleToHomeRad = atan2f(dLonMeter, dLatMeter);
    const float distM = (shuttleDistance > 0.0f) ? shuttleDistance : 50.0f;

    int32_t latOffset = (int32_t)(cosf(angleToHomeRad) * distM / 111111.0f * 1e7f);
    int32_t lonOffset = (int32_t)(sinf(angleToHomeRad) * distM / (111111.0f * cosLat) * 1e7f);

    shuttlePointB.lat = shuttlePointA.lat + latOffset;
    shuttlePointB.lon = shuttlePointA.lon + lonOffset;

    shuttleTargetB = true;
    currentShuttleTrips = 0.0f;
    rescueState.intent.targetAltitudeCm = rescueState.sensor.currentAltitudeCm;

    cpaDistToTargetCm = GPS_RESCUE_CPA_UNINITIALIZED;
    cpaWasClosing     = false;
    turnDirectionSign = 0;
}

static void handleShuttleProgress(void)
{
    int32_t targetLat = shuttleTargetB ? shuttlePointB.lat : shuttlePointA.lat;
    int32_t targetLon = shuttleTargetB ? shuttlePointB.lon : shuttlePointA.lon;
    currentVCLat = targetLat;
    currentVCLon = targetLon;

    uint32_t distToTargetCm;
    int32_t  bearingToTargetCd;
    GPS_distance_cm_bearing(&gpsSol.llh.lat, &gpsSol.llh.lon, &targetLat, &targetLon, &distToTargetCm, &bearingToTargetCd);

    rescueState.intent.distanceToTargetCm = distToTargetCm;
    rescueState.intent.directionToTargetCd = bearingToTargetCd;

    float bearingToTarget = (float)bearingToTargetCd / 100.0f;
    float currentTrackDeg = gpsSol.groundCourse / 10.0f;
    float error = currentTrackDeg - bearingToTarget;
    if (error > 180.0f) error -= 360.0f;
    else if (error <= -180.0f) error += 360.0f;
    error = getSmartHeadingError(error);

    float absError = fabsf(error);
    rescueState.sensor.absErrorAngle = absError;

    float dCm = (float)distToTargetCm;
    if (fwCPATouchCheck(dCm, GPS_RESCUE_TOUCH_ACTIVATION_CM,
                        GPS_RESCUE_TOUCH_PROXIMITY_CM,
                        &cpaDistToTargetCm, &cpaWasClosing)) {
        yawHeadingIterm   = 0.0f;
        turnDirectionSign = 0;

        if (shuttleTargetB) {
            shuttleTargetB = false;
        } else {
            shuttleTargetB = true;
            currentShuttleTrips += 1.0f;
            if (rescueState.phase == RESCUE_SHUTTLE_DESCENT && descentAltReached) {
                rescueState.phase = RESCUE_DESCENT;
                return;
            }
        }
    }

    float targetBankDeg = -(error * sbankGain);
    targetBankDeg = constrainf(targetBankDeg, -(float)gpsRescueConfig()->bankLimit, (float)gpsRescueConfig()->bankLimit);
    gpsRescueAngle[AI_ROLL] = targetBankDeg * 100.0f;

    if (absError < HEADING_HYST_LOW_DEG && turnDirectionSign == 0) {
        float errorBoost = constrainf(1.0f + (absError / HEADING_HYST_LOW_DEG), 1.0f, 2.0f);
        float yawP = error * gpsRescueConfig()->yawP * errorBoost * rescueState.intent.yawAttenuator / 10.0f;
        yawHeadingIterm += gpsRescueConfig()->yawP * 0.05f * error * rescueState.sensor.gpsRescueTaskIntervalSeconds;
        yawHeadingIterm = constrainf(yawHeadingIterm, -YAW_I_LIMIT, YAW_I_LIMIT);
        rescueYaw = (yawP + yawHeadingIterm) * headingYawGain;
    } else if (absError >= HEADING_HYST_HIGH_DEG || turnDirectionSign != 0) {
        yawHeadingIterm = 0.0f;
        rescueYaw = -(attitude.values.roll / 10.0f * bankYawGain * 3.0f);
    } else {
        yawHeadingIterm = 0.0f;
        rescueYaw = 0.0f;
    }
    rescueYaw = constrainf(rescueYaw, -GPS_RESCUE_MAX_YAW_RATE, GPS_RESCUE_MAX_YAW_RATE) * GET_DIRECTION(rcControlsConfig()->yaw_control_reversed);
}

static void handleShuttlePhase(void)
{
    handleShuttleProgress();
    if (rescueState.phase != RESCUE_SHUTTLE) return;
    float altErrM = (rescueState.sensor.currentAltitudeCm - rescueState.intent.targetAltitudeCm) * 0.01f;
    float absError = rescueState.sensor.absErrorAngle;
    float currentRollDeg = fabsf(attitude.values.roll / 10.0f);
    bool descentAllowed = (absError < 45.0f) || (currentRollDeg < gpsRescueConfig()->descentBankLimit);
    gpsRescueAngle[AI_PITCH] = calculateAltitudePitch(altErrM, true, descentAllowed);
    rescueThrottle = calculateVelocityThrottle();
}

static void handleShuttleDescentPhase(void)
{
    handleShuttleProgress();
    if (rescueState.phase != RESCUE_SHUTTLE_DESCENT) return;
    rescueState.intent.targetAltitudeCm = descentAlt * 100.0f;

    float altErrM = (rescueState.sensor.currentAltitudeCm - rescueState.intent.targetAltitudeCm) * 0.01f;
    float absError = rescueState.sensor.absErrorAngle;
    float currentRollDeg = fabsf(attitude.values.roll / 10.0f);
    bool descentAllowed = (absError < 45.0f) || (currentRollDeg < gpsRescueConfig()->descentBankLimit);
    gpsRescueAngle[AI_PITCH] = calculateAltitudePitch(altErrM, true, descentAllowed);
    rescueThrottle = calculateVelocityThrottle();
}

static void handleDescentPhase(void)
{
    float currentAltM = rescueState.sensor.currentAltitudeCm * 0.01f;
    float distToHomeM = rescueState.sensor.distanceToHomeM;
    float landingAltM = landingAlt;

    currentVCLat = GPS_home[0];
    currentVCLon = GPS_home[1];
    uint32_t distToTargetCm;
    int32_t  bearingToTargetCd;
    GPS_distance_cm_bearing(&gpsSol.llh.lat, &gpsSol.llh.lon, &currentVCLat, &currentVCLon, &distToTargetCm, &bearingToTargetCd);
    rescueState.intent.distanceToTargetCm = distToTargetCm;
    rescueState.intent.directionToTargetCd = bearingToTargetCd;

    if (isDescentFalling) {
        if (currentAltM <= descentAlt) {
            isDescentFalling = false;
            descentFallAligned = false;
            smoothedPitchNeedsReset = true;
            rescueState.intent.targetAltitudeCm = descentAlt * 100.0f;
        } else {
            float currentYawDeg = (float)attitude.values.yaw / 10.0f;
            float bearingToTargetDeg = (float)bearingToTargetCd / 100.0f;
            float rawHeadingError = currentYawDeg - bearingToTargetDeg;
            if (rawHeadingError <= -180.0f) rawHeadingError += 360.0f;
            else if (rawHeadingError > 180.0f) rawHeadingError -= 360.0f;
            float headingError = getSmartHeadingError(rawHeadingError);
            float absError = fabsf(headingError);

            if (!descentFallAligned) {
                float targetBankDeg = -(headingError * bankGain);
                targetBankDeg = constrainf(targetBankDeg, -(float)gpsRescueConfig()->bankLimit, (float)gpsRescueConfig()->bankLimit);
                gpsRescueAngle[AI_ROLL] = targetBankDeg * 100.0f;

                if (absError < HEADING_HYST_LOW_DEG) {
                    rescueYaw = (headingError * gpsRescueConfig()->yawP / 10.0f) * headingYawGain;
                } else {
                    rescueYaw = -(attitude.values.roll / 10.0f * bankYawGain * 3.0f);
                }
                rescueYaw = constrainf(rescueYaw, -GPS_RESCUE_MAX_YAW_RATE, GPS_RESCUE_MAX_YAW_RATE) * GET_DIRECTION(rcControlsConfig()->yaw_control_reversed);

                float altErrM = (rescueState.sensor.currentAltitudeCm - rescueState.intent.targetAltitudeCm) * 0.01f;
                gpsRescueAngle[AI_PITCH] = calculateAltitudePitch(altErrM, false, true);
                rescueThrottle = calculateVelocityThrottle();

                if (absError <= 5.0f) {
                    descentFallAligned = true;
                }
                return;
            } else {
                float maxPitch = (float)gpsRescueConfig()->maxRescueAngle;
                float altAboveDescent = currentAltM - descentAlt;
                float pitchDeg = 0.0f;

                if (altAboveDescent >= 15.0f) {
                    pitchDeg = maxPitch;
                } else if (altAboveDescent >= 10.0f) {
                    pitchDeg = 30.0f;
                } else if (altAboveDescent >= 8.0f) {
                    pitchDeg = 20.0f;
                } else if (altAboveDescent >= 6.0f) {
                    pitchDeg = 10.0f;
                } else if (altAboveDescent >= 4.0f) {
                    pitchDeg = 5.0f;
                }

                pitchDeg = constrainf(pitchDeg, 0.0f, maxPitch);
                gpsRescueAngle[AI_PITCH] = pitchDeg * 100.0f;

                if (currentAltM <= (descentAlt + DESCENT_HOME_TRACK_ALT_M)) {
                    float hErr = rescueState.sensor.errorAngle;
                    float targetBankDeg = -(hErr * bankGain);
                    targetBankDeg = constrainf(targetBankDeg, -(float)gpsRescueConfig()->bankLimit, (float)gpsRescueConfig()->bankLimit);
                    gpsRescueAngle[AI_ROLL] = targetBankDeg * 100.0f;

                    rescueYaw = (hErr * gpsRescueConfig()->yawP / 10.0f) * headingYawGain;
                    rescueYaw = constrainf(rescueYaw, -GPS_RESCUE_MAX_YAW_RATE, GPS_RESCUE_MAX_YAW_RATE)
                                * GET_DIRECTION(rcControlsConfig()->yaw_control_reversed);
                    rescueThrottle = calculateVelocityThrottle();
                } else {
                    gpsRescueAngle[AI_ROLL] = 0.0f;
                    rescueYaw = 0.0f;
                    rescueThrottle = (float)gpsRescueConfig()->throttleMin;
                }
                return;
            }
        }
    }

    float headingError = rescueState.sensor.errorAngle;
    float targetBankDeg = -(headingError * bankGain);
    targetBankDeg = constrainf(targetBankDeg, -(float)gpsRescueConfig()->bankLimit, (float)gpsRescueConfig()->bankLimit);
    gpsRescueAngle[AI_ROLL] = targetBankDeg * 100.0f;

    rescueYaw = (headingError * gpsRescueConfig()->yawP / 10.0f) * headingYawGain;
    rescueYaw = constrainf(rescueYaw, -GPS_RESCUE_MAX_YAW_RATE, GPS_RESCUE_MAX_YAW_RATE) * GET_DIRECTION(rcControlsConfig()->yaw_control_reversed);

    float distTo30m = fmaxf(1.0f, distToHomeM - 30.0f);
    float altDiffM = currentAltM - landingAltM;
    float groundSpeedMps = fmaxf(1.0f, (float)rescueState.sensor.groundSpeedCmS * 0.01f);

    float requiredDescendRateMps = (altDiffM * groundSpeedMps) / distTo30m;

    rescueState.intent.targetAltitudeCm -= (requiredDescendRateMps * 100.0f) * rescueState.sensor.altitudeDataIntervalSeconds;
    rescueState.intent.targetAltitudeCm = fmaxf(rescueState.intent.targetAltitudeCm, landingAlt * 100.0f);

    float altErrM = (rescueState.sensor.currentAltitudeCm - rescueState.intent.targetAltitudeCm) * 0.01f;
    gpsRescueAngle[AI_PITCH] = calculateAltitudePitch(altErrM, false, true);

    float startDist = rescueState.intent.descentDistanceM;
    float distRange = fmaxf(1.0f, startDist - 30.0f);
    float progress = constrainf((startDist - distToHomeM) / distRange, 0.0f, 1.0f);

    float startVel = (float)gpsRescueConfig()->groundSpeedCmS;
    float endVel = landingSpeed;
    rescueState.intent.targetVelocityCmS = startVel - progress * (startVel - endVel);

    rescueThrottle = calculateVelocityThrottle();
}

static void handleAttainAltPhase(void)
{
    currentVCLat = GPS_home[0];
    currentVCLon = GPS_home[1];
    GPS_distance_cm_bearing(&gpsSol.llh.lat, &gpsSol.llh.lon, &currentVCLat, &currentVCLon,
                            &rescueState.intent.distanceToTargetCm, &rescueState.intent.directionToTargetCd);

    gpsRescueAngle[AI_PITCH] = ascendPitch * 100.0f;
    rescueYaw = 0.0f;
    gpsRescueAngle[AI_ROLL] = 0.0f;
    rescueThrottle = calculateVelocityThrottle();
}

static void handleFlyHomePhase(void)
{
    // 경유 비행 없이 항상 홈포인트를 직접 타겟으로 비행
    currentVCLat = GPS_home[0];
    currentVCLon = GPS_home[1];

    uint32_t distToTargetCm;
    int32_t  bearingToTargetCd;
    GPS_distance_cm_bearing(&gpsSol.llh.lat, &gpsSol.llh.lon, &currentVCLat, &currentVCLon, &distToTargetCm, &bearingToTargetCd);

    rescueState.intent.distanceToTargetCm = distToTargetCm;
    rescueState.intent.directionToTargetCd = bearingToTargetCd;

    float currentYawDeg = (float)attitude.values.yaw / 10.0f;
    float bearingToTargetDeg = (float)bearingToTargetCd / 100.0f;
    float rawHeadingError = currentYawDeg - bearingToTargetDeg;
    if (rawHeadingError <= -180.0f) rawHeadingError += 360.0f;
    else if (rawHeadingError > 180.0f) rawHeadingError -= 360.0f;

    float headingError = getSmartHeadingError(rawHeadingError);
    float absError = fabsf(headingError);

    float targetBankDeg = -(headingError * bankGain);
    targetBankDeg = constrainf(targetBankDeg, -(float)gpsRescueConfig()->bankLimit, (float)gpsRescueConfig()->bankLimit);
    gpsRescueAngle[AI_ROLL] = targetBankDeg * 100.0f;

    if (absError < HEADING_HYST_LOW_DEG && turnDirectionSign == 0) {
        float errorBoost = constrainf(1.0f + (absError / HEADING_HYST_LOW_DEG), 1.0f, 2.0f);
        float yawP = headingError * gpsRescueConfig()->yawP * errorBoost * rescueState.intent.yawAttenuator / 10.0f;
        yawHeadingIterm += gpsRescueConfig()->yawP * 0.05f * headingError * rescueState.sensor.gpsRescueTaskIntervalSeconds;
        yawHeadingIterm = constrainf(yawHeadingIterm, -YAW_I_LIMIT, YAW_I_LIMIT);
        rescueYaw = (yawP + yawHeadingIterm) * headingYawGain;
    } else if (absError >= HEADING_HYST_HIGH_DEG || turnDirectionSign != 0) {
        yawHeadingIterm = 0.0f;
        rescueYaw = -(attitude.values.roll / 10.0f * bankYawGain * 3.0f);
    } else {
        yawHeadingIterm = 0.0f;
        rescueYaw = 0.0f;
    }
    rescueYaw = constrainf(rescueYaw, -GPS_RESCUE_MAX_YAW_RATE, GPS_RESCUE_MAX_YAW_RATE) * GET_DIRECTION(rcControlsConfig()->yaw_control_reversed);

    float altErrM = (rescueState.sensor.currentAltitudeCm - rescueState.intent.targetAltitudeCm) * 0.01f;
    float currentRollDeg = fabsf(attitude.values.roll / 10.0f);
    bool descentAllowed = (absError < 45.0f) || (currentRollDeg < gpsRescueConfig()->descentBankLimit);
    gpsRescueAngle[AI_PITCH] = calculateAltitudePitch(altErrM, false, descentAllowed);
    rescueThrottle = calculateVelocityThrottle();
}

static void handleLandingPhase(void)
{
    currentVCLat = GPS_home[0];
    currentVCLon = GPS_home[1];
    GPS_distance_cm_bearing(&gpsSol.llh.lat, &gpsSol.llh.lon, &currentVCLat, &currentVCLon,
                            &rescueState.intent.distanceToTargetCm, &rescueState.intent.directionToTargetCd);
    gpsRescueAngle[AI_PITCH] = landingPitch * 100.0f;
    gpsRescueAngle[AI_ROLL]  = 0.0f;
    rescueYaw = 0.0f;

    if (landingStartTime == 0) landingStartTime = micros();
    if (cmpTimeUs(micros(), landingStartTime) >= ATTAIN_ALT_TIMEOUT_US) {
        rescueThrottle = PWM_RANGE_MIN;
    } else {
        rescueThrottle = (float)gpsRescueConfig()->throttleMin;
    }
}

static void handleDoNothingPhase(void)
{
    currentVCLat = GPS_home[0];
    currentVCLon = GPS_home[1];
    GPS_distance_cm_bearing(&gpsSol.llh.lat, &gpsSol.llh.lon, &currentVCLat, &currentVCLon,
                            &rescueState.intent.distanceToTargetCm, &rescueState.intent.directionToTargetCd);
    gpsRescueAngle[AI_PITCH] = landingPitch * 100.0f;
    gpsRescueAngle[AI_ROLL]  = 0.0f;
    rescueYaw = 0.0f;
    rescueThrottle = gpsRescueConfig()->throttleMin;
}

static void rescueAttainPosition(void)
{
    switch (rescueState.phase) {
    case RESCUE_IDLE:
        gpsRescueAngle[AI_PITCH] = 0.0f;
        gpsRescueAngle[AI_ROLL] = 0.0f;
        rescueThrottle = rcCommand[THROTTLE];
        lastRescueYaw = 0.0f;
        return;
    case RESCUE_INITIALIZE:
        velocityIterm = 0.0f;
        altitudePitchIterm = 0.0f;
        yawHeadingIterm = 0.0f;
        currentShuttleTrips = 0.0f;
        shuttleTargetB = false;
        attainAltStartTime = 0;
        cpaDistToTargetCm = GPS_RESCUE_CPA_UNINITIALIZED;
        cpaWasClosing = false;
        descentAltReached = false;
        turnDirectionSign = 0;
        aPointValid = false;
        rescueState.intent.disarmThreshold = gpsRescueConfig()->disarmThreshold * 0.1f;
        rescueState.sensor.imuYawCogGain = 1.0f;
        gpsRescueAngle[AI_PITCH] = attitude.values.pitch / 10.0f * 100.0f;
        landingStartTime = 0;
        lastRescueYaw = 0.0f;
        return;
    case RESCUE_DO_NOTHING:      handleDoNothingPhase();      break;
    case RESCUE_ATTAIN_ALT:      handleAttainAltPhase();      break;
    case RESCUE_FLY_HOME:        handleFlyHomePhase();        break;
    case RESCUE_SHUTTLE:         handleShuttlePhase();        break;
    case RESCUE_SHUTTLE_DESCENT: handleShuttleDescentPhase(); break;
    case RESCUE_DESCENT:         handleDescentPhase();        break;
    case RESCUE_LANDING:         handleLandingPhase();        break;
    default: break;
    }

    rescueYaw = lastRescueYaw * 0.7f + rescueYaw * 0.3f;
    lastRescueYaw = rescueYaw;
}

static void performSanityChecks(void)
{
    static timeUs_t previousTimeUs = 0;
    static int8_t secondsLowSats = 0;
    const timeUs_t currentTimeUs = micros();

    if (rescueState.phase == RESCUE_IDLE) {
        rescueState.failure = RESCUE_HEALTHY;
        return;
    } else if (rescueState.phase == RESCUE_INITIALIZE) {
        previousTimeUs = currentTimeUs;
        prevDistanceToHomeCm = rescueState.sensor.distanceToHomeCm;
        secondsLowSats = 0;
    }

    if (!rescueState.sensor.healthy) {
        rescueState.failure = RESCUE_GPSLOST;
    } else if (rescueState.failure == RESCUE_GPSLOST) {
        rescueState.failure = RESCUE_HEALTHY;
    }

    if (rescueState.failure != RESCUE_HEALTHY || crashRecoveryModeActive()) {
        if (rescueState.failure != RESCUE_HEALTHY) {
            rescueDoNothingFromGpsFailure = true;
        }
        rescueState.phase = RESCUE_DO_NOTHING;
    }

    const timeDelta_t dTime = cmpTimeUs(currentTimeUs, previousTimeUs);
    if (dTime < 1000000) return;
    previousTimeUs = currentTimeUs;

    if (rescueState.phase == RESCUE_FLY_HOME) {
        const float velocityToHomeCmS = rescueState.sensor.velocityToHomeCmS;
        rescueState.intent.secondsFailing += (velocityToHomeCmS < 0.1f * rescueState.intent.targetVelocityCmS) ? 1 : -1;
        rescueState.intent.secondsFailing = constrain(rescueState.intent.secondsFailing, 0, 30);
        if (rescueState.intent.secondsFailing >= 30) {
#ifdef USE_MAG
            if (sensors(SENSOR_MAG) && gpsRescueConfig()->useMag && !magForceDisable) {
                magForceDisable = true;
                rescueState.intent.secondsFailing = 0;
            } else
#endif
            {
                rescueState.failure = RESCUE_FLYAWAY;
            }
        }
    }

    secondsLowSats += (!STATE(GPS_FIX) || (gpsSol.numSat < GPS_MIN_SAT_COUNT)) ? 1 : -1;
    secondsLowSats = constrain(secondsLowSats, 0, 10);
    if (secondsLowSats == 10) {
        rescueState.failure = RESCUE_LOWSATS;
        rescueDoNothingFromGpsFailure = true;
    } else if (secondsLowSats == 0 && rescueState.failure == RESCUE_LOWSATS && rescueState.sensor.healthy) {
        rescueState.failure = RESCUE_HEALTHY;
    }

    if (rescueState.failure == RESCUE_HEALTHY && !crashRecoveryModeActive() &&
        rescueState.phase == RESCUE_DO_NOTHING && rescueDoNothingFromGpsFailure) {
        rescueDoNothingFromGpsFailure = false;
        rescueState.phase = RESCUE_INITIALIZE;
    }
}

static float getSmartHeadingError(float currentError)
{
    float absError = fabsf(currentError);

    if (turnDirectionSign == 0 && absError > HEADING_LATCH_ON_DEG) {
        turnDirectionSign = (currentError > 0) ? 1 : -1;
    }

    if (turnDirectionSign != 0 && absError < HEADING_LATCH_OFF_DEG) {
        turnDirectionSign = 0;
    }

    if (turnDirectionSign != 0) {
        if (turnDirectionSign == 1 && currentError < -HEADING_LATCH_OFF_DEG) {
            return currentError + 360.0f;
        } else if (turnDirectionSign == -1 && currentError > HEADING_LATCH_OFF_DEG) {
            return currentError - 360.0f;
        }
    }

    return currentError;
}

static void sensorUpdate(void)
{
    const timeUs_t currentTimeUs = micros();
    static timeUs_t previousAltitudeDataTimeUs = 0;

    const timeDelta_t altitudeDataIntervalUs = cmpTimeUs(currentTimeUs, previousAltitudeDataTimeUs);
    rescueState.sensor.altitudeDataIntervalSeconds = altitudeDataIntervalUs * 0.000001f;
    previousAltitudeDataTimeUs = currentTimeUs;

    rescueState.sensor.currentAltitudeCm = getAltitude();
    rescueState.sensor.healthy = gpsIsHealthy();

    if (rescueState.phase == RESCUE_LANDING || rescueState.phase == RESCUE_DO_NOTHING) {
        rescueState.sensor.accMagnitude = (float)sqrtf(sq(acc.accADC[Z] - acc.dev.acc_1G) + sq(acc.accADC[X]) + sq(acc.accADC[Y])) * acc.dev.acc_1G_rec;
    }

    rescueState.sensor.directionToHome = GPS_directionToHome;
    float rawHeadingError = (attitude.values.yaw - rescueState.sensor.directionToHome) / 10.0f;
    if (rawHeadingError <= -180) rawHeadingError += 360;
    else if (rawHeadingError > 180) rawHeadingError -= 360;

    rescueState.sensor.errorAngle = getSmartHeadingError(rawHeadingError);
    rescueState.sensor.absErrorAngle = fabsf(rescueState.sensor.errorAngle);

    rescueState.sensor.groundSpeedCmS = (uint16_t)fmaxf(0.0f, pt3FilterApply(&velocityUpsampleLpf, (float)gpsSol.groundSpeed));

    if (!newGPSData) return;

    rescueState.sensor.distanceToHomeCm = GPS_distanceToHomeCm;
    rescueState.sensor.distanceToHomeM  = rescueState.sensor.distanceToHomeCm / 100.0f;
    rescueState.sensor.gpsDataIntervalSeconds = getGpsDataIntervalSeconds();
    rescueState.sensor.velocityToHomeCmS = ((prevDistanceToHomeCm - rescueState.sensor.distanceToHomeCm) / rescueState.sensor.gpsDataIntervalSeconds);
    prevDistanceToHomeCm = rescueState.sensor.distanceToHomeCm;

    if (gpsRescueConfig()->groundSpeedCmS) {
        const float rescueGroundspeed = (float)gpsRescueConfig()->groundSpeedCmS;
        const float groundspeedErrorRatio = fabsf(rescueState.sensor.groundSpeedCmS - rescueState.sensor.velocityToHomeCmS) / rescueGroundspeed;
        const float pitchForwardAngle = (gpsRescueAngle[AI_PITCH] > 0.0f) ? fminf(gpsRescueAngle[AI_PITCH] / 3000.0f, 2.0f) : 0.0f;
        rescueState.sensor.imuYawCogGain = (rescueState.phase != RESCUE_FLY_HOME && rescueState.phase != RESCUE_DESCENT) ? pitchForwardAngle : pitchForwardAngle + fminf(groundspeedErrorRatio, 3.5f);
    }
}

static bool checkGPSRescueIsAvailable(void)
{
    static timeUs_t previousTimeUs = 0;
    static int8_t secondsLowSats = 0;
    static bool lowsats = false, noGPSfix = false;
    const timeUs_t currentTimeUs = micros();

    if (!gpsIsHealthy() || !STATE(GPS_FIX_HOME)) return false;
    if (cmpTimeUs(currentTimeUs, previousTimeUs) < 1000000) return !(noGPSfix || lowsats);
    previousTimeUs = currentTimeUs;

    noGPSfix = !STATE(GPS_FIX);
    secondsLowSats = constrain(secondsLowSats + ((gpsSol.numSat < GPS_MIN_SAT_COUNT) ? 1 : -1), 0, 2);
    lowsats = (secondsLowSats == 2);
    return !(noGPSfix || lowsats);
}

static void setReturnAltitude(void)
{
    if (!ARMING_FLAG(ARMED)) {
        aPointValid = false;
        if (!gpsConfig()->gps_set_home_point_once) {
            rescueState.intent.maxAltitudeCm = 0.0f;
        }
        return;
    }
    rescueState.intent.maxAltitudeCm = fmaxf(rescueState.sensor.currentAltitudeCm, rescueState.intent.maxAltitudeCm);

    if (newGPSData) {
        rescueState.intent.targetAltitudeCm = rescueState.sensor.currentAltitudeCm;
        rescueState.intent.descentDistanceM = gpsRescueConfig()->descentDistanceM;
        const float initialClimbCm = gpsRescueConfig()->initialClimbM * 100.0f;
        switch (gpsRescueConfig()->altitudeMode) {
        case GPS_RESCUE_ALT_MODE_FIXED:
            rescueState.intent.returnAltitudeCm = gpsRescueConfig()->returnAltitudeM * 100.0f;
            break;
        case GPS_RESCUE_ALT_MODE_CURRENT:
            rescueState.intent.returnAltitudeCm = fmaxf(initialClimbCm, rescueState.sensor.currentAltitudeCm + initialClimbCm);
            break;
        default:
            rescueState.intent.returnAltitudeCm = rescueState.intent.maxAltitudeCm + initialClimbCm;
            break;
        }
    }
}

static void disarmOnImpact(void)
{
    if (rescueState.sensor.accMagnitude > rescueState.intent.disarmThreshold) {
        setArmingDisabled(ARMING_DISABLED_ARM_SWITCH);
        disarm(DISARM_REASON_GPS_RESCUE);
        fwRescueStop();
    }
}

static void initialiseRescueValues(void)
{
    rescueState.intent.secondsFailing = 0;
    rescueState.intent.yawAttenuator = 0.0f;
    rescueState.intent.targetVelocityCmS = (float)gpsRescueConfig()->groundSpeedCmS;
}

static void updateRescueParams(void)
{
    const pidProfile_t *profile3 = pidProfiles(2);

    bankGain        = (float)profile3->pid[PID_ROLL].P * 0.01f;
    bankPitchGain   = (float)profile3->pid[PID_ROLL].I / 100.0f;
    sbankGain       = (float)profile3->pid[PID_YAW].P * 0.01f;
    sbankPitchGain  = (float)profile3->pid[PID_YAW].I / 100.0f;
    bankYawGain     = constrainf((float)profile3->pid[PID_ROLL].D / 50.0f, 0.0f, 5.0f);
    shuttleCount    = (float)profile3->d_min[PID_ROLL];
    shuttleDistance = (float)profile3->pid[PID_ROLL].F;

    ascendPitch     = convertPidToPitchDeg(profile3->pid[PID_PITCH].P);
    midPitch        = convertPidToPitchDeg(profile3->pid[PID_PITCH].I);
    landingPitch    = convertPidToPitchDeg(profile3->pid[PID_PITCH].D);
    altHoldGain     = constrainf((float)profile3->pid[PID_PITCH].F / 10.0f, 0.0f, 25.0f);

    descentAlt      = (float)profile3->pid[PID_YAW].D;
    landingAlt      = (float)profile3->d_min[PID_YAW];
    headingYawGain  = constrainf((float)profile3->pid[PID_YAW].F / 100.0f, 0.0f, 2.5f);
    landingSpeed    = (float)profile3->d_min[PID_PITCH] * 100.0f;

    rescueState.intent.targetLandingAltitudeCm = 100.0f * landingAlt;
}

void gpsRescueFwUpdate(void)
{
    if (!FLIGHT_MODE(GPS_RESCUE_MODE)) {
        fwRescueStop();
    } else if (FLIGHT_MODE(GPS_RESCUE_MODE) && rescueState.phase == RESCUE_IDLE) {
        fwRescueStart();
        rescueAttainPosition();
        performSanityChecks();
    }

    sensorUpdate();
    rescueState.isAvailable = checkGPSRescueIsAvailable();

    if (rescueState.phase != lastPhase) {
        velocityIterm = 0.0f;
        altitudePitchIterm = 0.0f;
        yawHeadingIterm = 0.0f;
        prevAltMInitialized = false;
        smoothedPitchNeedsReset = true;
        turnDirectionSign = 0;
        isDescentFalling = false;
        descentFallAligned = false;

        const bool enteringShuttle = isShuttlePhase(rescueState.phase);
        const bool leavingShuttle  = isShuttlePhase(lastPhase);

        if (!enteringShuttle || !leavingShuttle) {
            if (!enteringShuttle) {
                currentShuttleTrips = 0.0f;
                shuttleTargetB = false;
                cpaDistToTargetCm = GPS_RESCUE_CPA_UNINITIALIZED;
                cpaWasClosing = false;
                descentAltReached = false;
            }
        }

        if (rescueState.phase == RESCUE_DESCENT && lastPhase != RESCUE_DESCENT) {
            if (shuttleCount == 0.0f && rescueState.sensor.currentAltitudeCm > (descentAlt + 15.0f) * 100.0f) {
                isDescentFalling = true;
            }
        }

        if (rescueState.phase == RESCUE_FLY_HOME) {
            rescueState.intent.secondsFailing = 0;
            prevDistanceToHomeCm = rescueState.sensor.distanceToHomeCm;
        }

        lastPhase = rescueState.phase;
    }

    switch (rescueState.phase) {
    case RESCUE_IDLE:
        setReturnAltitude();
        break;

    case RESCUE_INITIALIZE:
        currentVCLat = GPS_home[0];
        currentVCLon = GPS_home[1];
        GPS_distance_cm_bearing(&gpsSol.llh.lat, &gpsSol.llh.lon, &currentVCLat, &currentVCLon,
                                &rescueState.intent.distanceToTargetCm, &rescueState.intent.directionToTargetCd);

        if (!STATE(GPS_FIX_HOME)) {
            rescueState.failure = RESCUE_NO_HOME_POINT;
            rescueState.phase = RESCUE_DO_NOTHING;
        } else if (rescueState.sensor.distanceToHomeM < 5.0f &&
                   rescueState.sensor.currentAltitudeCm < rescueState.intent.targetLandingAltitudeCm) {
            rescueState.phase = RESCUE_ABORT;
        } else if (rescueState.sensor.distanceToHomeM < 30.0f) {
            rescueState.phase = RESCUE_DO_NOTHING;
        } else {
            initialiseRescueValues();
            // 초기 목표 귀환 고도 갱신 보장
            rescueState.intent.descentDistanceM = gpsRescueConfig()->descentDistanceM;
            const float initialClimbCm = gpsRescueConfig()->initialClimbM * 100.0f;
            switch (gpsRescueConfig()->altitudeMode) {
            case GPS_RESCUE_ALT_MODE_FIXED:
                rescueState.intent.returnAltitudeCm = gpsRescueConfig()->returnAltitudeM * 100.0f;
                break;
            case GPS_RESCUE_ALT_MODE_CURRENT:
                rescueState.intent.returnAltitudeCm = fmaxf(initialClimbCm, rescueState.sensor.currentAltitudeCm + initialClimbCm);
                break;
            default:
                rescueState.intent.returnAltitudeCm = rescueState.intent.maxAltitudeCm + initialClimbCm;
                break;
            }

            if (rescueState.sensor.currentAltitudeCm >= rescueState.intent.returnAltitudeCm) {
                rescueState.intent.targetAltitudeCm = rescueState.intent.returnAltitudeCm;
                rescueState.intent.yawAttenuator = 1.0f;
                rescueState.phase = RESCUE_FLY_HOME;
            } else {
                rescueState.phase = RESCUE_ATTAIN_ALT;
            }
        }
        break;

    case RESCUE_ATTAIN_ALT:
        if (attainAltStartTime == 0) attainAltStartTime = micros();
        if (cmpTimeUs(micros(), attainAltStartTime) >= ATTAIN_ALT_TIMEOUT_US ||
            rescueState.sensor.currentAltitudeCm >= rescueState.intent.returnAltitudeCm) {
            rescueState.intent.targetAltitudeCm = rescueState.intent.returnAltitudeCm;
            rescueState.intent.yawAttenuator = 1.0f;
            rescueState.phase = RESCUE_FLY_HOME;
            attainAltStartTime = 0;
        }
        break;

    case RESCUE_FLY_HOME:
        {
            float targetVelErr = gpsRescueConfig()->groundSpeedCmS - rescueState.intent.targetVelocityCmS;
            if (rescueState.intent.targetVelocityCmS < gpsRescueConfig()->groundSpeedCmS) {
                rescueState.intent.targetVelocityCmS += rescueState.sensor.gpsRescueTaskIntervalSeconds * targetVelErr;
            }
            if (newGPSData) {
                // 홈포인트로 직행 중 descentDistanceM 이내 진입 시 홈 근처 A-B 셔틀(또는 하강) 전환
                if (rescueState.sensor.distanceToHomeM <= rescueState.intent.descentDistanceM) {
                    rescuePointA.lat = gpsSol.llh.lat;
                    rescuePointA.lon = gpsSol.llh.lon;
                    aPointValid = true;
                    cpaDistToTargetCm = GPS_RESCUE_CPA_RESET_CM;
                    cpaWasClosing = true;
                    if (shuttleCount == 0.0f) {
                        rescueState.phase = RESCUE_DESCENT;
                    } else {
                        initShuttlePoints();
                        rescueState.phase = RESCUE_SHUTTLE;
                    }
                }
            }
        }
        break;

    case RESCUE_SHUTTLE:
        if (rescueState.sensor.currentAltitudeCm <= (descentAlt * 100.0f)) {
            descentAltReached = true;
        }
        if (currentShuttleTrips >= shuttleCount) {
            rescueState.phase = RESCUE_SHUTTLE_DESCENT;
        }
        break;

    case RESCUE_SHUTTLE_DESCENT:
        if (rescueState.sensor.currentAltitudeCm <= (descentAlt * 100.0f)) {
            descentAltReached = true;
        }
        break;

    case RESCUE_DESCENT:
        if (rescueState.sensor.distanceToHomeM <= 30.0f && rescueState.sensor.currentAltitudeCm <= (landingAlt * 100.0f)) {
            rescueState.phase = RESCUE_LANDING;
        }
        break;

    case RESCUE_LANDING:
        disarmOnImpact();
        break;

    case RESCUE_COMPLETE:
        fwRescueStop();
        break;

    case RESCUE_ABORT:
        rescueDoNothingFromGpsFailure = false;
        rescueState.phase = RESCUE_DO_NOTHING;
        break;

    case RESCUE_DO_NOTHING:
        disarmOnImpact();
        break;

    default:
        break;
    }

    performSanityChecks();
    rescueAttainPosition();
    newGPSData = false;
}

float gpsRescueFwGetYawRate(void) { return rescueYaw; }
float gpsRescueFwGetImuYawCogGain(void) { return rescueState.sensor.imuYawCogGain; }
float gpsRescueFwGetThrottle(void)
{
    float cmd = scaleRangef(rescueThrottle, MAX(rxConfig()->mincheck, PWM_RANGE_MIN), PWM_RANGE_MAX, 0.0f, 1.0f);
    return constrainf(cmd, 0.0f, 1.0f);
}
rescuePhase_e gpsRescueFwGetPhase(void) { return rescueState.phase; }
float gpsRescueFwGetTargetAltitude(void) { return rescueState.intent.targetAltitudeCm; }
float gpsRescueFwGetTargetVelocity(void) { return rescueState.intent.targetVelocityCmS; }
int32_t gpsRescueFwGetTargetLat(void) { return currentVCLat; }
int32_t gpsRescueFwGetTargetLon(void) { return currentVCLon; }
bool gpsRescueFwIsAPointValid(void) { return aPointValid; }
int32_t gpsRescueFwGetAPointLat(void) { return rescuePointA.lat; }
int32_t gpsRescueFwGetAPointLon(void) { return rescuePointA.lon; }
int32_t gpsRescueFwGetBPointLat(void) { return shuttlePointB.lat; }
int32_t gpsRescueFwGetBPointLon(void) { return shuttlePointB.lon; }
uint32_t gpsRescueFwGetTargetDistance(void) { return rescueState.intent.distanceToTargetCm; }
int32_t gpsRescueFwGetTargetDirection(void) { return rescueState.intent.directionToTargetCd; }

char gpsRescueFwGetTargetLabel(void)
{
    if (isShuttlePhase(rescueState.phase)) {
        return shuttleTargetB ? 'B' : 'A';
    }
    return 'H';
}

bool gpsRescueFwIsAvailable(void) { return rescueState.isAvailable; }
bool gpsRescueFwIsDisabled(void) { return (!STATE(GPS_FIX_HOME)); }

#ifdef USE_MAG
bool gpsRescueFwDisableMag(void) { return !(gpsRescueConfig()->useMag && rescueState.phase != RESCUE_FLY_HOME && !magForceDisable); }
#endif

uint16_t gpsRescueFwGetCurrentShuttleTrips(void) { return (uint16_t)currentShuttleTrips; }

#ifdef USE_POSITION_HOLD

// Fixed-wing Position Hold: infinite C-D shuttle between activation point (C)
// and a point (D) located shuttleDistance meters toward GPS_home.
// Keeps state completely separate from Rescue's A-B shuttle while reusing
// the same PID Profile 3 parameters and guidance/altitude/throttle math.
typedef struct fwPosHoldState_s {
    bool active;
    bool controlOk;
    bool targetD;
    gpsLocation_t pointC;
    gpsLocation_t pointD;
    int32_t targetLat;
    int32_t targetLon;
    uint32_t distanceToTargetCm;
    int32_t directionToTargetCd;
    float targetAltitudeCm;
    float targetVelocityCmS;
    float absErrorAngle;
    float angle[ANGLE_INDEX_COUNT]; // centidegrees
    float yawRate;
    float lastYawRate;
    float throttlePwm;
    float velocityIterm;
    float altitudePitchIterm;
    float yawHeadingIterm;
    float prevAltM;
    bool prevAltMInitialized;
    float smoothedPitch;
    bool smoothedPitchInitialized;
    float cpaDistToTargetCm;
    bool cpaWasClosing;
    int8_t turnDirectionSign;
    float dt;
    pt2Filter_t throttleDLpf;
    pt1Filter_t velocityDLpf;
    pt3Filter_t velocityUpsampleLpf;
} fwPosHoldState_t;

static fwPosHoldState_t fwPosHold;

static void fwPosHoldResetRuntime(void)
{
    fwPosHold.targetD = false;
    fwPosHold.targetLat = 0;
    fwPosHold.targetLon = 0;
    fwPosHold.distanceToTargetCm = 0;
    fwPosHold.directionToTargetCd = 0;
    fwPosHold.absErrorAngle = 0.0f;
    fwPosHold.angle[AI_ROLL] = 0.0f;
    fwPosHold.angle[AI_PITCH] = 0.0f;
    fwPosHold.yawRate = 0.0f;
    fwPosHold.lastYawRate = 0.0f;
    fwPosHold.throttlePwm = (float)gpsRescueConfigs(VTOL_PROFILE_AIRPLANE)->throttleHover;
    fwPosHold.velocityIterm = 0.0f;
    fwPosHold.altitudePitchIterm = 0.0f;
    fwPosHold.yawHeadingIterm = 0.0f;
    fwPosHold.prevAltM = 0.0f;
    fwPosHold.prevAltMInitialized = false;
    fwPosHold.smoothedPitch = 0.0f;
    fwPosHold.smoothedPitchInitialized = false;
    fwPosHold.cpaDistToTargetCm = GPS_RESCUE_CPA_UNINITIALIZED;
    fwPosHold.cpaWasClosing = false;
    fwPosHold.turnDirectionSign = 0;
}

void gpsRescueFwPosHoldInit(void)
{
    fwPosHold.active = false;
    fwPosHold.controlOk = false;
    fwPosHold.dt = HZ_TO_INTERVAL(POSHOLD_TASK_RATE_HZ);

    float cutoffHz = positionConfig()->altitude_d_lpf / 100.0f;
    pt2FilterInit(&fwPosHold.throttleDLpf, pt2FilterGain(cutoffHz, fwPosHold.dt));

    cutoffHz = gpsRescueConfigs(VTOL_PROFILE_AIRPLANE)->pitchCutoffHz / 100.0f;
    pt1FilterInit(&fwPosHold.velocityDLpf, pt1FilterGain(cutoffHz, fwPosHold.dt));

    pt3FilterInit(&fwPosHold.velocityUpsampleLpf, pt3FilterGain(cutoffHz * 4.0f, fwPosHold.dt));
    fwPosHoldResetRuntime();
}

void gpsRescueFwPosHoldReset(void)
{
    fwPosHold.active = false;
    fwPosHold.controlOk = false;
    fwPosHoldResetRuntime();
}

static void fwPosHoldInitCDPoints(void)
{
    fwPosHold.pointC = gpsSol.llh;

    const int32_t dLat = GPS_home[0] - fwPosHold.pointC.lat;
    const int32_t dLon = GPS_home[1] - fwPosHold.pointC.lon;

    const float latDegF = (float)fwPosHold.pointC.lat * 1e-7f;
    const float cosLat = fmaxf(fabsf(cosf(DEGREES_TO_RADIANS(latDegF))), 0.01f);

    const float dLonMeter = (float)dLon * 111111.0f * cosLat / 1e7f;
    const float dLatMeter = (float)dLat * 111111.0f / 1e7f;

    const float angleToHomeRad = atan2f(dLonMeter, dLatMeter);
    const float distM = (shuttleDistance > 0.0f) ? shuttleDistance : 50.0f;

    const int32_t latOffset = (int32_t)(cosf(angleToHomeRad) * distM / 111111.0f * 1e7f);
    const int32_t lonOffset = (int32_t)(sinf(angleToHomeRad) * distM / (111111.0f * cosLat) * 1e7f);

    fwPosHold.pointD.lat = fwPosHold.pointC.lat + latOffset;
    fwPosHold.pointD.lon = fwPosHold.pointC.lon + lonOffset;
    fwPosHold.pointD.altCm = fwPosHold.pointC.altCm;

    fwPosHold.targetD = true;
    fwPosHold.targetAltitudeCm = getAltitude();
    fwPosHold.targetVelocityCmS = (float)gpsRescueConfig()->groundSpeedCmS;
    fwPosHold.cpaDistToTargetCm = GPS_RESCUE_CPA_UNINITIALIZED;
    fwPosHold.cpaWasClosing = false;
    fwPosHold.turnDirectionSign = 0;
}

static float fwPosHoldSmartHeadingError(float currentError)
{
    const float absError = fabsf(currentError);

    if (fwPosHold.turnDirectionSign == 0 && absError > HEADING_LATCH_ON_DEG) {
        fwPosHold.turnDirectionSign = (currentError > 0.0f) ? 1 : -1;
    }
    if (fwPosHold.turnDirectionSign != 0 && absError < HEADING_LATCH_OFF_DEG) {
        fwPosHold.turnDirectionSign = 0;
    }
    if (fwPosHold.turnDirectionSign != 0) {
        if (fwPosHold.turnDirectionSign == 1 && currentError < -HEADING_LATCH_OFF_DEG) {
            return currentError + 360.0f;
        } else if (fwPosHold.turnDirectionSign == -1 && currentError > HEADING_LATCH_OFF_DEG) {
            return currentError - 360.0f;
        }
    }
    return currentError;
}

void gpsRescueFwPosHoldUpdate(bool active)
{
    if (!active) {
        if (fwPosHold.active || fwPosHold.controlOk) {
            gpsRescueFwPosHoldReset();
        }
        return;
    }

    if (!gpsIsHealthy() || !STATE(GPS_FIX) || !STATE(GPS_FIX_HOME)) {
        fwPosHold.controlOk = false;
        fwPosHold.angle[AI_ROLL] = 0.0f;
        fwPosHold.angle[AI_PITCH] = 0.0f;
        fwPosHold.yawRate = 0.0f;
        return;
    }

    if (!fwPosHold.active || !fwPosHold.controlOk) {
        updateRescueParams();
        fwPosHoldResetRuntime();
        fwPosHoldInitCDPoints();
        fwPosHold.active = true;
        fwPosHold.controlOk = true;
    }

    // Target C or D
    fwPosHold.targetLat = fwPosHold.targetD ? fwPosHold.pointD.lat : fwPosHold.pointC.lat;
    fwPosHold.targetLon = fwPosHold.targetD ? fwPosHold.pointD.lon : fwPosHold.pointC.lon;

    GPS_distance_cm_bearing(&gpsSol.llh.lat, &gpsSol.llh.lon,
                            &fwPosHold.targetLat, &fwPosHold.targetLon,
                            &fwPosHold.distanceToTargetCm, &fwPosHold.directionToTargetCd);

    const float bearingToTarget = (float)fwPosHold.directionToTargetCd / 100.0f;
    const float currentTrackDeg = gpsSol.groundCourse / 10.0f;
    float error = currentTrackDeg - bearingToTarget;
    if (error > 180.0f) {
        error -= 360.0f;
    } else if (error <= -180.0f) {
        error += 360.0f;
    }
    error = fwPosHoldSmartHeadingError(error);
    const float absError = fabsf(error);
    fwPosHold.absErrorAngle = absError;

    // CPA touch check toggles infinitely between C and D
    if (fwCPATouchCheck((float)fwPosHold.distanceToTargetCm,
                        GPS_RESCUE_TOUCH_ACTIVATION_CM,
                        GPS_RESCUE_TOUCH_PROXIMITY_CM,
                        &fwPosHold.cpaDistToTargetCm,
                        &fwPosHold.cpaWasClosing)) {
        fwPosHold.yawHeadingIterm = 0.0f;
        fwPosHold.turnDirectionSign = 0;
        fwPosHold.targetD = !fwPosHold.targetD;
    }

    // Roll bank guidance (matches RESCUE_SHUTTLE)
    const float bankLimit = (float)gpsRescueConfig()->bankLimit;
    const float targetBankDeg = constrainf(-(error * sbankGain), -bankLimit, bankLimit);
    fwPosHold.angle[AI_ROLL] = targetBankDeg * 100.0f;

    // Coordinated yaw rate (matches RESCUE_SHUTTLE)
    float yawCmd = 0.0f;
    if (absError < HEADING_HYST_LOW_DEG && fwPosHold.turnDirectionSign == 0) {
        const float errorBoost = constrainf(1.0f + (absError / HEADING_HYST_LOW_DEG), 1.0f, 2.0f);
        const float yawP = error * gpsRescueConfig()->yawP * errorBoost / 10.0f;
        fwPosHold.yawHeadingIterm += gpsRescueConfig()->yawP * 0.05f * error * fwPosHold.dt;
        fwPosHold.yawHeadingIterm = constrainf(fwPosHold.yawHeadingIterm, -YAW_I_LIMIT, YAW_I_LIMIT);
        yawCmd = (yawP + fwPosHold.yawHeadingIterm) * headingYawGain;
    } else if (absError >= HEADING_HYST_HIGH_DEG || fwPosHold.turnDirectionSign != 0) {
        fwPosHold.yawHeadingIterm = 0.0f;
        yawCmd = -(attitude.values.roll / 10.0f * bankYawGain * 3.0f);
    } else {
        fwPosHold.yawHeadingIterm = 0.0f;
        yawCmd = 0.0f;
    }
    yawCmd = constrainf(yawCmd, -GPS_RESCUE_MAX_YAW_RATE, GPS_RESCUE_MAX_YAW_RATE) * GET_DIRECTION(rcControlsConfig()->yaw_control_reversed);
    fwPosHold.yawRate = fwPosHold.lastYawRate * 0.7f + yawCmd * 0.3f;
    fwPosHold.lastYawRate = fwPosHold.yawRate;

    // Altitude hold pitch (matches RESCUE_SHUTTLE)
    const float currentAltCm = getAltitude();
    const float currentRollDeg = fabsf(attitude.values.roll / 10.0f);
    const bool descentAllowed = (absError < 45.0f) || (currentRollDeg < gpsRescueConfig()->descentBankLimit);
    float altErrM = constrainf((currentAltCm - fwPosHold.targetAltitudeCm) * 0.01f, -ALT_ERR_LIMIT_SHUTTLE_M, ALT_ERR_LIMIT_SHUTTLE_M);
    const float pTerm = altHoldGain * altErrM * 200.0f;

    const float currentAltM = currentAltCm * 0.01f;
    if (!fwPosHold.prevAltMInitialized) {
        fwPosHold.prevAltM = currentAltM;
        fwPosHold.prevAltMInitialized = true;
    }
    const float climbRateM = constrainf((currentAltM - fwPosHold.prevAltM) / fmaxf(fwPosHold.dt, 0.01f), -10.0f, 10.0f);
    fwPosHold.prevAltM = currentAltM;

    const float damping = climbRateM * 100.0f;
    const float bankFF = fmaxf(-(currentRollDeg * sbankPitchGain / 2.0f), BANK_FF_MAX_DEG) * 100.0f;

    if (fabsf(altErrM) > ALT_DEADBAND_M) {
        fwPosHold.altitudePitchIterm += altErrM * fwPosHold.dt;
    }
    fwPosHold.altitudePitchIterm = constrainf(fwPosHold.altitudePitchIterm, -ALT_I_LIMIT, ALT_I_LIMIT);

    const float outputMin = -MAX_PITCH_SHUTTLE_DEG * 100.0f;
    const float outputMax = descentAllowed ? (MAX_PITCH_SHUTTLE_DEG * 100.0f) : 0.0f;

    float piOutput = pTerm + (fwPosHold.altitudePitchIterm * 100.0f);
    if (piOutput < outputMin) {
        if (pTerm > outputMin) {
            fwPosHold.altitudePitchIterm = (outputMin - pTerm) / 100.0f;
        }
        piOutput = outputMin;
    } else if (piOutput > outputMax) {
        if (pTerm < outputMax) {
            fwPosHold.altitudePitchIterm = (outputMax - pTerm) / 100.0f;
        }
        piOutput = outputMax;
    }
    fwPosHold.altitudePitchIterm = constrainf(fwPosHold.altitudePitchIterm, -ALT_I_LIMIT, ALT_I_LIMIT);

    const float rawPitchLimited = constrainf(piOutput + bankFF + damping, outputMin, outputMax);
    const float targetFinalPitch = (midPitch * 100.0f) + rawPitchLimited;

    if (!fwPosHold.smoothedPitchInitialized) {
        const float midPitchCd = midPitch * 100.0f;
        fwPosHold.smoothedPitch = constrainf(attitude.values.pitch * 10.0f, midPitchCd + outputMin, midPitchCd + outputMax);
        fwPosHold.smoothedPitchInitialized = true;
    }
    const float alpha = (2.0f * M_PIf * fwPosHold.dt * 2.0f) / (2.0f * M_PIf * fwPosHold.dt * 2.0f + 1.0f);
    fwPosHold.smoothedPitch += alpha * (targetFinalPitch - fwPosHold.smoothedPitch);
    fwPosHold.angle[AI_PITCH] = fwPosHold.smoothedPitch;

    // Velocity-maintaining throttle (matches RESCUE_SHUTTLE)
    const float groundSpeedCmS = fmaxf(0.0f, pt3FilterApply(&fwPosHold.velocityUpsampleLpf, (float)gpsSol.groundSpeed));
    const float velocityError = fwPosHold.targetVelocityCmS - groundSpeedCmS;
    const float filteredVelocityError = pt1FilterApply(&fwPosHold.velocityDLpf, velocityError);
    const float proportional = VELOCITY_KP * filteredVelocityError;

    const float throttleHover = (float)gpsRescueConfig()->throttleHover;
    const float throttleMax = (float)gpsRescueConfig()->throttleMax;
    const float iLimit = fmaxf(fabsf((throttleMax - 150.0f) - throttleHover), 50.0f);
    fwPosHold.velocityIterm = constrainf(fwPosHold.velocityIterm + VELOCITY_KI * velocityError * fwPosHold.dt, -iLimit, iLimit);

    const float throttleCmd = throttleHover + proportional + fwPosHold.velocityIterm;
    const float hoverMin = fmaxf(throttleHover - 150.0f, (float)(gpsRescueConfig()->throttleMin + 10));
    const float hoverMax = fminf(throttleHover + 300.0f, throttleMax - 100.0f);
    fwPosHold.throttlePwm = pt2FilterApply(&fwPosHold.throttleDLpf, constrainf(throttleCmd, hoverMin, hoverMax));
}

bool gpsRescueFwPosHoldIsControlOk(void) { return fwPosHold.active && fwPosHold.controlOk; }
float gpsRescueFwPosHoldGetAngle(int axis) { return (axis >= 0 && axis < ANGLE_INDEX_COUNT) ? fwPosHold.angle[axis] : 0.0f; }
float gpsRescueFwPosHoldGetYawRate(void) { return fwPosHold.yawRate; }
float gpsRescueFwPosHoldGetThrottle(void)
{
    const float cmd = scaleRangef(fwPosHold.throttlePwm, MAX(rxConfig()->mincheck, PWM_RANGE_MIN), PWM_RANGE_MAX, 0.0f, 1.0f);
    return constrainf(cmd, 0.0f, 1.0f);
}
float gpsRescueFwPosHoldGetTargetAltitude(void) { return fwPosHold.targetAltitudeCm; }
float gpsRescueFwPosHoldGetTargetVelocity(void) { return fwPosHold.targetVelocityCmS; }
int32_t gpsRescueFwPosHoldGetTargetLat(void) { return fwPosHold.targetLat; }
int32_t gpsRescueFwPosHoldGetTargetLon(void) { return fwPosHold.targetLon; }
uint32_t gpsRescueFwPosHoldGetTargetDistance(void) { return fwPosHold.distanceToTargetCm; }
int32_t gpsRescueFwPosHoldGetTargetDirection(void) { return fwPosHold.directionToTargetCd; }
char gpsRescueFwPosHoldGetTargetLabel(void) { return fwPosHold.targetD ? 'D' : 'C'; }

#endif // USE_POSITION_HOLD

#endif /* USE_GPS_RESCUE */
