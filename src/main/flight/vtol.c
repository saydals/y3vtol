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

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "platform.h"

#include "common/maths.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "flight/mixer.h"

#include "vtol.h"

uint8_t currentVtolProfileIndex = VTOL_PROFILE_AIRPLANE;

PG_REGISTER_WITH_RESET_TEMPLATE(vtolConfig_t, vtolConfig, PG_VTOL_CONFIG, 1);

PG_RESET_TEMPLATE(vtolConfig_t, vtolConfig,
    .mc2fw_delay_ms = 0,
    .fw2mc_delay_ms = 0,
    .mc2fw_tilt_ms  = 0,
    .fw2mc_tilt_ms  = 0,
    .mc2fw_motor_delay_ms = 1000,
);

// 신규 PG (버전 0): 기존 PG_VTOL_CONFIG의 EEPROM 설정을 리셋하지 않기 위해 분리
PG_REGISTER_WITH_RESET_TEMPLATE(vtolTailConfig_t, vtolTailConfig, PG_VTOL_TAIL_CONFIG, 0);

PG_RESET_TEMPLATE(vtolTailConfig_t, vtolTailConfig,
    .mc2fw_motor_fade_ms = 0,
    .tail_ff = 20,
    .tail_idle = 6,
    .tail_max = 100,
    .level_pitch = 0,
);

static bool     tiltTransitionActive = false;
static timeMs_t transitionStartMs = 0;
static uint16_t activeDelayMs = 0;
static uint16_t activeTiltMs = 0;
static int16_t  startTiltServoPwm[VTOL_TILT_SERVO_COUNT] = { 1500, 1500 };
static float    transitionFromHoverWeight = 0.0f;
static float    transitionToHoverWeight = 0.0f;

static bool     motorTransitionActive = false;
static timeMs_t motorTransitionStartMs = 0;
static uint16_t activeMotorDelayMs = 0;
static uint16_t activeMotorFadeMs = 0;
static int      tailClampSign = 0;

void vtolNotifyTransitionStart(uint8_t fromProfile, uint8_t toProfile, const int16_t currentServos[])
{
    if (fromProfile == toProfile) {
        return;
    }

    const bool isMcToFw = (fromProfile == VTOL_PROFILE_TRICOPTER && toProfile == VTOL_PROFILE_AIRPLANE);

    // MC -> FW 전환 시 M3 꼬리 모터 정지 지연 타이머 시작 (ARMED 상태에서만, 지상 전환 후 스풀업 방지 - M-2)
    if (isMcToFw && ARMING_FLAG(ARMED) && vtolConfig()->mc2fw_motor_delay_ms > 0) {
        motorTransitionStartMs = millis();
        activeMotorDelayMs = vtolConfig()->mc2fw_motor_delay_ms;
        activeMotorFadeMs = vtolTailConfig()->mc2fw_motor_fade_ms;
        motorTransitionActive = true;
    } else {
        motorTransitionActive = false;
    }

    const uint16_t delayMs = isMcToFw ? vtolConfig()->mc2fw_delay_ms : vtolConfig()->fw2mc_delay_ms;
    const uint16_t tiltMs  = isMcToFw ? vtolConfig()->mc2fw_tilt_ms  : vtolConfig()->fw2mc_tilt_ms;

    if (delayMs == 0 && tiltMs == 0) {
        tiltTransitionActive = false;
        return;
    }

    for (int i = 0; i < VTOL_TILT_SERVO_COUNT; i++) {
        startTiltServoPwm[i] = (currentServos[i] > 0) ? currentServos[i] : 1500;
    }

    transitionStartMs = millis();
    activeDelayMs = delayMs;
    activeTiltMs = tiltMs;
    transitionFromHoverWeight = (fromProfile == VTOL_PROFILE_TRICOPTER) ? 1.0f : 0.0f;
    transitionToHoverWeight = (toProfile == VTOL_PROFILE_TRICOPTER) ? 1.0f : 0.0f;
    tiltTransitionActive = true;
}

void vtolApplyTiltServoTransition(int16_t targetServos[])
{
    if (!tiltTransitionActive) {
        return;
    }

    const uint32_t elapsedMs = millis() - transitionStartMs;
    const uint32_t totalMs = (uint32_t)activeDelayMs + (uint32_t)activeTiltMs;

    if (elapsedMs >= totalMs) {
        tiltTransitionActive = false;
        return;
    }

    if (elapsedMs < activeDelayMs) {
        // 딜레이 구간: 이전 모드의 마지막 틸트 서보 각도 유지
        for (int i = 0; i < VTOL_TILT_SERVO_COUNT; i++) {
            targetServos[i] = startTiltServoPwm[i];
        }
        return;
    }

    // 선형 슬루(이동) 구간: startTiltServoPwm -> targetServos 선형 보간
    const float progress = constrainf((float)(elapsedMs - activeDelayMs) / (float)activeTiltMs, 0.0f, 1.0f);
    for (int i = 0; i < VTOL_TILT_SERVO_COUNT; i++) {
        const float interp = (float)startTiltServoPwm[i] + ((float)targetServos[i] - (float)startTiltServoPwm[i]) * progress;
        targetServos[i] = (int16_t)lrintf(interp);
    }
}

bool vtolIsTiltTransitionActive(void)
{
    return tiltTransitionActive;
}

float vtolGetTransitionHoverWeight(void)
{
    if (!tiltTransitionActive) {
        return (vtolGetActiveProfile() == VTOL_PROFILE_TRICOPTER) ? 1.0f : 0.0f;
    }

    const uint32_t elapsedMs = millis() - transitionStartMs;
    const uint32_t totalMs = (uint32_t)activeDelayMs + (uint32_t)activeTiltMs;

    if (elapsedMs >= totalMs) {
        return transitionToHoverWeight;
    }
    if (elapsedMs < activeDelayMs || activeTiltMs == 0) {
        return transitionFromHoverWeight;
    }

    const float progress = constrainf((float)(elapsedMs - activeDelayMs) / (float)activeTiltMs, 0.0f, 1.0f);
    return transitionFromHoverWeight + (transitionToHoverWeight - transitionFromHoverWeight) * progress;
}

bool vtolIsMc2FwMotorDelayActive(void)
{
    if (!motorTransitionActive) {
        return false;
    }

    if (!ARMING_FLAG(ARMED) || vtolGetActiveProfile() != VTOL_PROFILE_AIRPLANE) {
        motorTransitionActive = false;
        return false;
    }

    // Hold + Fade 구간 동안 활성
    if ((uint32_t)(millis() - motorTransitionStartMs) >= (uint32_t)activeMotorDelayMs + (uint32_t)activeMotorFadeMs) {
        motorTransitionActive = false;
        return false;
    }

    return true;
}

float vtolGetMc2FwTailGain(void)
{
    if (!vtolIsMc2FwMotorDelayActive()) {
        return 0.0f;
    }

    const uint32_t elapsedMs = millis() - motorTransitionStartMs;
    if (elapsedMs < activeMotorDelayMs || activeMotorFadeMs == 0) {
        return 1.0f;
    }

    const float x = constrainf((float)(elapsedMs - activeMotorDelayMs) / (float)activeMotorFadeMs, 0.0f, 1.0f);
    const float s = x * x * (3.0f - 2.0f * x);
    return 1.0f - s;
}

// Y3 트리콥터 모드 판정: 모터 3개(M1~M3)로 구성된 트리콥터 믹서
bool vtolTailControlActive(void)
{
#ifdef USE_SERVOS
    return mixerIsTricopter() && getMotorCount() == VTOL_MOTOR_COUNT;
#else
    return false;
#endif
}

// 지상 게이트 G_air(T): T<0.05 -> 0, 0.05..0.20 선형 램프, >0.20 -> 1
float vtolTailAirGate(float throttle)
{
    return constrainf((throttle - 0.05f) / 0.15f, 0.0f, 1.0f);
}

int vtolTailClampSign(void)
{
    return tailClampSign;
}

void vtolTailSetClampSign(int sign)
{
    tailClampSign = sign;
}
