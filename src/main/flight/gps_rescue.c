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
 *  [Y3 VTOL 듀얼 GPS Rescue 통합 디스패처]
 *  - 비행기 모드(isFixedWing() == true): gpsRescueFw* 실행
 *  - 트리콥터 모드(isFixedWing() == false): gpsRescueMc* 실행
 *  - 모드 전환 시 gpsRescueNotifyModeChange()가 양쪽 레스큐를 리셋하여
 *    레스큐 활성 중에도 새 모드의 RESCUE_INITIALIZE 단계부터 재시작 보장
 *  - OSD 인터페이스는 비행기 기준으로 통일하여 양쪽 모드 모두 안전하게 반환
 */

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include "platform.h"

#ifdef USE_GPS_RESCUE

#include "common/axis.h"
#include "common/maths.h"

#include "config/config.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/failsafe.h"
#include "flight/mixer.h"
#include "flight/position.h"
#include "io/gps.h"

#include "gps_rescue.h"

float gpsRescueAngle[ANGLE_INDEX_COUNT] = { 0, 0 };
static float sharedMaxAltitudeCm = 0.0f;

void gpsRescueInit(void)
{
    gpsRescueAngle[AI_ROLL] = 0.0f;
    gpsRescueAngle[AI_PITCH] = 0.0f;
    sharedMaxAltitudeCm = 0.0f;
    gpsRescueFwInit();
    gpsRescueMcInit();
}

void gpsRescueNewGpsData(void)
{
    gpsRescueFwNewGpsData();
    gpsRescueMcNewGpsData();
}

void gpsRescueNotifyModeChange(void)
{
    gpsRescueFwResetOnModeChange();
    gpsRescueMcResetOnModeChange();
    gpsRescueAngle[AI_ROLL] = 0.0f;
    gpsRescueAngle[AI_PITCH] = 0.0f;
}

void gpsRescueUpdate(void)
{
    if (!ARMING_FLAG(ARMED) && !gpsConfig()->gps_set_home_point_once) {
        sharedMaxAltitudeCm = 0.0f;
    } else if (ARMING_FLAG(ARMED)) {
        sharedMaxAltitudeCm = fmaxf(sharedMaxAltitudeCm, getAltitude());
        gpsRescueFwSyncMaxAltitude(sharedMaxAltitudeCm);
        gpsRescueMcSyncMaxAltitude(sharedMaxAltitudeCm);
    }

    if (isFixedWing()) {
        gpsRescueFwUpdate();
    } else {
        gpsRescueMcUpdate();
    }
}

bool gpsRescueIsConfigured(void)
{
    return failsafeConfig()->failsafe_procedure == FAILSAFE_PROCEDURE_GPS_RESCUE || isModeActivationConditionPresent(BOXGPSRESCUE);
}

float gpsRescueGetYawRate(void)
{
    return isFixedWing() ? gpsRescueFwGetYawRate() : gpsRescueMcGetYawRate();
}

float gpsRescueGetThrottle(void)
{
    return isFixedWing() ? gpsRescueFwGetThrottle() : gpsRescueMcGetThrottle();
}

rescuePhase_e gpsRescueGetPhase(void)
{
    return isFixedWing() ? gpsRescueFwGetPhase() : gpsRescueMcGetPhase();
}

float gpsRescueGetTargetAltitude(void)
{
    return isFixedWing() ? gpsRescueFwGetTargetAltitude() : gpsRescueMcGetTargetAltitude();
}

float gpsRescueGetTargetVelocity(void)
{
    return isFixedWing() ? gpsRescueFwGetTargetVelocity() : gpsRescueMcGetTargetVelocity();
}

int32_t gpsRescueGetTargetLat(void)
{
    return isFixedWing() ? gpsRescueFwGetTargetLat() : GPS_home[0];
}

int32_t gpsRescueGetTargetLon(void)
{
    return isFixedWing() ? gpsRescueFwGetTargetLon() : GPS_home[1];
}

uint32_t gpsRescueGetTargetDistance(void)
{
    return isFixedWing() ? gpsRescueFwGetTargetDistance() : GPS_distanceToHomeCm;
}

int32_t gpsRescueGetTargetDirection(void)
{
    return isFixedWing() ? gpsRescueFwGetTargetDirection() : ((int32_t)GPS_directionToHome * 10);
}

char gpsRescueGetTargetLabel(void)
{
    return isFixedWing() ? gpsRescueFwGetTargetLabel() : 'H';
}

bool gpsRescueIsAvailable(void)
{
    return isFixedWing() ? gpsRescueFwIsAvailable() : gpsRescueMcIsAvailable();
}

bool gpsRescueIsDisabled(void)
{
    return isFixedWing() ? gpsRescueFwIsDisabled() : gpsRescueMcIsDisabled();
}

#ifdef USE_MAG
bool gpsRescueDisableMag(void)
{
    return isFixedWing() ? gpsRescueFwDisableMag() : gpsRescueMcDisableMag();
}
#endif

float gpsRescueGetImuYawCogGain(void)
{
    return isFixedWing() ? gpsRescueFwGetImuYawCogGain() : gpsRescueMcGetImuYawCogGain();
}

bool gpsRescueIsAPointValid(void)
{
    return isFixedWing() ? gpsRescueFwIsAPointValid() : false;
}

int32_t gpsRescueGetAPointLat(void)
{
    return isFixedWing() ? gpsRescueFwGetAPointLat() : 0;
}

int32_t gpsRescueGetAPointLon(void)
{
    return isFixedWing() ? gpsRescueFwGetAPointLon() : 0;
}

int32_t gpsRescueGetBPointLat(void)
{
    return isFixedWing() ? gpsRescueFwGetBPointLat() : 0;
}

int32_t gpsRescueGetBPointLon(void)
{
    return isFixedWing() ? gpsRescueFwGetBPointLon() : 0;
}

uint16_t gpsRescueGetCurrentShuttleTrips(void)
{
    return isFixedWing() ? gpsRescueFwGetCurrentShuttleTrips() : 0;
}

#endif /* USE_GPS_RESCUE */
