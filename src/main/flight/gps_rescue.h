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
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "common/axis.h"

#include "pg/gps_rescue.h"

// CPA(Closest Point of Approach) 터치 판정 상수 (고정익 셔틀용)
#define GPS_RESCUE_TOUCH_ACTIVATION_CM       2000.0f   // CPA 활성화 거리 (20m)
#define GPS_RESCUE_TOUCH_PROXIMITY_CM         500.0f   // 근접 폴백 (5m)
#define GPS_RESCUE_CPA_HYSTERESIS_CM           20.0f   // 거리 미분 히스테리시스 (cm)

// 내부 sentinel 값
#define GPS_RESCUE_CPA_RESET_CM            200000.0f   // 터치 감지 후 상태 리셋 sentinel (2km)
#define GPS_RESCUE_CPA_UNINITIALIZED           -1.0f   // CPA 상태 변수 미초기화 sentinel

#define TASK_GPS_RESCUE_RATE_HZ 100  // in sync with altitude task rate

#ifdef USE_MAG
#define GPS_RESCUE_USE_MAG  true
#else
#define GPS_RESCUE_USE_MAG  false
#endif

typedef enum {
    RESCUE_IDLE,
    RESCUE_INITIALIZE,
    RESCUE_ATTAIN_ALT,
    RESCUE_ROTATE,              // 멀티콥터 기수 회전 단계
    RESCUE_FLY_HOME,
    RESCUE_SHUTTLE,             // 고정익 홈 근처 A-B 셔틀 왕복
    RESCUE_SHUTTLE_DESCENT,     // 고정익 홈 근처 A-B 셔틀 하강
    RESCUE_DESCENT,
    RESCUE_LANDING,
    RESCUE_DO_NOTHING,
    RESCUE_ABORT,
    RESCUE_COMPLETE
} rescuePhase_e;

typedef enum {
    RESCUE_SANITY_OFF = 0,
    RESCUE_SANITY_ON,
    RESCUE_SANITY_FS_ONLY,
    RESCUE_SANITY_COUNT
} gpsRescueSanity_e;

typedef enum {
    GPS_RESCUE_ALT_MODE_MAX = 0,
    GPS_RESCUE_ALT_MODE_FIXED,
    GPS_RESCUE_ALT_MODE_CURRENT,
    GPS_RESCUE_ALT_MODE_COUNT
} gpsRescueAltitudeMode_e;

typedef enum {
    RESCUE_HEALTHY,
    RESCUE_FLYAWAY,
    RESCUE_GPSLOST,
    RESCUE_LOWSATS,
    RESCUE_CRASH_FLIP_DETECTED,
    RESCUE_STALLED,
    RESCUE_TOO_CLOSE,
    RESCUE_NO_HOME_POINT
} rescueFailureState_e;

extern float gpsRescueAngle[ANGLE_INDEX_COUNT]; // NOTE: ANGLES ARE IN CENTIDEGREES

// 통합 디스패처 인터페이스 (비행 제어 및 OSD 공용)
void gpsRescueInit(void);
void gpsRescueUpdate(void);
void gpsRescueNewGpsData(void);
void gpsRescueNotifyModeChange(void);

float         gpsRescueGetYawRate(void);
float         gpsRescueGetThrottle(void);
rescuePhase_e gpsRescueGetPhase(void);
float         gpsRescueGetTargetAltitude(void);
float         gpsRescueGetTargetVelocity(void);
int32_t       gpsRescueGetTargetLat(void);
int32_t       gpsRescueGetTargetLon(void);
uint32_t      gpsRescueGetTargetDistance(void);
int32_t       gpsRescueGetTargetDirection(void);
char          gpsRescueGetTargetLabel(void);
bool          gpsRescueIsConfigured(void);
bool          gpsRescueIsAvailable(void);
bool          gpsRescueIsDisabled(void);
bool          gpsRescueDisableMag(void);
float         gpsRescueGetImuYawCogGain(void);
bool          gpsRescueIsAPointValid(void);
int32_t       gpsRescueGetAPointLat(void);
int32_t       gpsRescueGetAPointLon(void);
int32_t       gpsRescueGetBPointLat(void);
int32_t       gpsRescueGetBPointLon(void);
uint16_t      gpsRescueGetCurrentShuttleTrips(void);

// 고정익 전용 레스큐 (gps_rescue_fw.c)
void          gpsRescueFwInit(void);
void          gpsRescueFwUpdate(void);
void          gpsRescueFwNewGpsData(void);
void          gpsRescueFwResetOnModeChange(void);
void          gpsRescueFwSyncMaxAltitude(float maxAltCm);
float         gpsRescueFwGetYawRate(void);
float         gpsRescueFwGetThrottle(void);
rescuePhase_e gpsRescueFwGetPhase(void);
float         gpsRescueFwGetTargetAltitude(void);
float         gpsRescueFwGetTargetVelocity(void);
int32_t       gpsRescueFwGetTargetLat(void);
int32_t       gpsRescueFwGetTargetLon(void);
uint32_t      gpsRescueFwGetTargetDistance(void);
int32_t       gpsRescueFwGetTargetDirection(void);
char          gpsRescueFwGetTargetLabel(void);
bool          gpsRescueFwIsAvailable(void);
bool          gpsRescueFwIsDisabled(void);
bool          gpsRescueFwDisableMag(void);
float         gpsRescueFwGetImuYawCogGain(void);
bool          gpsRescueFwIsAPointValid(void);
int32_t       gpsRescueFwGetAPointLat(void);
int32_t       gpsRescueFwGetAPointLon(void);
int32_t       gpsRescueFwGetBPointLat(void);
int32_t       gpsRescueFwGetBPointLon(void);
uint16_t      gpsRescueFwGetCurrentShuttleTrips(void);

#ifdef USE_POSITION_HOLD
// 고정익 Pos Hold 전용 C-D 셔틀 왕복 (레스큐 A-B와 독립 상태, 거리 파라미터 공유)
void          gpsRescueFwPosHoldInit(void);
void          gpsRescueFwPosHoldReset(void);
void          gpsRescueFwPosHoldUpdate(bool active);
bool          gpsRescueFwPosHoldIsControlOk(void);
float         gpsRescueFwPosHoldGetAngle(int axis);       // centidegrees
float         gpsRescueFwPosHoldGetYawRate(void);
float         gpsRescueFwPosHoldGetThrottle(void);        // normalized 0.0 - 1.0
float         gpsRescueFwPosHoldGetTargetAltitude(void);  // cm
float         gpsRescueFwPosHoldGetTargetVelocity(void);  // cm/s
int32_t       gpsRescueFwPosHoldGetTargetLat(void);
int32_t       gpsRescueFwPosHoldGetTargetLon(void);
uint32_t      gpsRescueFwPosHoldGetTargetDistance(void);  // cm
int32_t       gpsRescueFwPosHoldGetTargetDirection(void); // centidegrees
char          gpsRescueFwPosHoldGetTargetLabel(void);     // 'C' or 'D'
#endif

// 멀티콥터(트리콥터) 전용 레스큐 (gps_rescue_mc.c)
void          gpsRescueMcInit(void);
void          gpsRescueMcUpdate(void);
void          gpsRescueMcNewGpsData(void);
void          gpsRescueMcResetOnModeChange(void);
void          gpsRescueMcSyncMaxAltitude(float maxAltCm);
float         gpsRescueMcGetYawRate(void);
float         gpsRescueMcGetThrottle(void);
rescuePhase_e gpsRescueMcGetPhase(void);
float         gpsRescueMcGetTargetAltitude(void);
float         gpsRescueMcGetTargetVelocity(void);
bool          gpsRescueMcIsAvailable(void);
bool          gpsRescueMcIsDisabled(void);
bool          gpsRescueMcDisableMag(void);
float         gpsRescueMcGetImuYawCogGain(void);
