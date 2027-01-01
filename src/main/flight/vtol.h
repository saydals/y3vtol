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
 *  [Y3 VTOL 듀얼 프로파일 & 전이 서보 딜레이 제어 모듈]
 *  - PID Profile 1, 2, 3 (0-based: 0, 1, 2) -> VTOL_PROFILE_AIRPLANE (0)
 *    (아밍/비행 시 PID Profile 1 강제, 디스암 시 PID Profile 3은 Wing Rescue 튜닝용)
 *  - PID Profile 4, 5, 6 (0-based: 3, 4, 5) -> VTOL_PROFILE_TRICOPTER (1)
 *    (아밍/비행 시 PID Profile 4 강제)
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "common/time.h"
#include "pg/pg.h"

#define VTOL_PROFILE_COUNT    2
#define VTOL_MOTOR_COUNT      3
#define VTOL_TILT_SERVO_COUNT 2

typedef enum {
    VTOL_PROFILE_AIRPLANE  = 0,  // PID Profile 1, 2, 3 (0, 1, 2)
    VTOL_PROFILE_TRICOPTER = 1,  // PID Profile 4, 5, 6 (3, 4, 5)
} vtolProfile_e;

typedef struct vtolConfig_s {
    uint16_t mc2fw_delay_ms;  // 트리콥터 -> 비행기 전환 시 틸트 서보(Servo 1,2) 이동 대기 딜레이 (ms)
    uint16_t fw2mc_delay_ms;  // 비행기 -> 트리콥터 전환 시 틸트 서보(Servo 1,2) 이동 대기 딜레이 (ms)
    uint16_t mc2fw_tilt_ms;   // 트리콥터 -> 비행기 전환 시 틸트 서보(Servo 1,2) 선형 이동 시간 (ms, 0=즉시)
    uint16_t fw2mc_tilt_ms;   // 비행기 -> 트리콥터 전환 시 틸트 서보(Servo 1,2) 선형 이동 시간 (ms, 0=즉시)
    uint16_t mc2fw_motor_delay_ms; // 트리콥터 -> 비행기 전환 시 M3 꼬리 모터 정지 지연 시간 (ms, 0=즉시 정지)
} vtolConfig_t;

PG_DECLARE(vtolConfig_t, vtolConfig);

// M3 테일 모터 설정 (PG_VTOL_CONFIG는 불변 유지, 신규 파라미터는 별도 PG에 수용)
typedef struct vtolTailConfig_s {
    uint16_t mc2fw_motor_fade_ms; // MC->FW 전환 Hold 종료 후 M3를 0으로 서서히 줄이는 시간 (ms, 0=즉시 정지)
    uint8_t  tail_ff;             // M3 쓰로틀 피드포워드 K_ff (%)
    uint8_t  tail_idle;           // 호버 중 M3 최소 아이들 (%)
    uint8_t  tail_max;            // M3 최대 출력 상한 (%)
    int16_t  level_pitch;         // 트리콥터 목표 피치 수평 기준 오프셋 (0.1deg 단위)
} vtolTailConfig_t;

PG_DECLARE(vtolTailConfig_t, vtolTailConfig);

extern uint8_t currentVtolProfileIndex;

static inline uint8_t vtolGetActiveProfile(void)
{
    return currentVtolProfileIndex;
}

static inline void vtolSetActiveProfile(uint8_t vtolProfileIndex)
{
    currentVtolProfileIndex = (vtolProfileIndex < VTOL_PROFILE_COUNT) ? vtolProfileIndex : VTOL_PROFILE_AIRPLANE;
}

static inline uint8_t vtolProfileFromPidProfile(uint8_t pidProfileIndex)
{
    return (pidProfileIndex >= 3) ? VTOL_PROFILE_TRICOPTER : VTOL_PROFILE_AIRPLANE;
}

static inline uint8_t vtolCanonicalFlightPidProfile(uint8_t pidProfileIndex)
{
    // 아밍/비행 중: 비행기(0,1,2) -> Profile 1(0), 트리콥터(3,4,5) -> Profile 4(3) 강제
    return (pidProfileIndex >= 3) ? 3 : 0;
}

void vtolNotifyTransitionStart(uint8_t fromProfile, uint8_t toProfile, const int16_t currentServos[]);
void vtolApplyTiltServoTransition(int16_t targetServos[]);
bool vtolIsTiltTransitionActive(void);
float vtolGetTransitionHoverWeight(void); // 1.0 = Tricopter hover, 0.0 = Airplane cruise
bool vtolIsMc2FwMotorDelayActive(void);
float vtolGetMc2FwTailGain(void);   // Hold 1.0 -> Fade smoothstep 1->0 -> 0
bool vtolTailControlActive(void);   // Y3 트리콥터 모드에서 M3 독립 제어 사용 여부
float vtolTailAirGate(float throttle); // G_air(T)
int vtolTailClampSign(void);        // M3 포화 방향 (-1 idle / 0 / +1 max)
void vtolTailSetClampSign(int sign);
