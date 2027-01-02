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
    int16_t  level_pitch;         // [미사용/예약] 기존 EEPROM 레이아웃 보존용 (ADJUSTMENT_LEVEL_PITCH로 대체)
} vtolTailConfig_t;

PG_DECLARE(vtolTailConfig_t, vtolTailConfig);

// Y3 VTOL 양방향 모드 전환 제어 세부 옵션 (신규 PG_VTOL_TRANS_CONFIG: 기존 EEPROM 설정 보존)
typedef struct vtolTransConfig_s {
    uint8_t  mc2fw_roll_gain;       // MC->FW 전환 중간(45도) M1/M2 롤 제어 비례값 (%, 0..200, 기본 100)
    uint8_t  mc2fw_yaw_motor_gain;  // MC->FW 전환 중간(45도) M1/M2 차동추력 요 비례값 (%, 0..200, 기본 100)
    uint8_t  mc2fw_yaw_servo_gain;  // MC->FW 전환 중간(45도) S1/S2 틸트서보 요 비례값 (%, 0..200, 기본 100)
    uint8_t  fw2mc_roll_gain;       // FW->MC 전환 중간(45도) M1/M2 롤 제어 비례값 (%, 0..200, 기본 100)
    uint8_t  fw2mc_yaw_motor_gain;  // FW->MC 전환 중간(45도) M1/M2 차동추력 요 비례값 (%, 0..200, 기본 100)
    uint8_t  fw2mc_yaw_servo_gain;  // FW->MC 전환 중간(45도) S1/S2 틸트서보 요 비례값 (%, 0..200, 기본 100)
    uint8_t  mc2fw_pitch_gain;      // MC->FW 전환 중 모터(M1/M2 Stab Pitch + M3) 피치 제어 비례값 (%, 0..200, 기본 100)
    uint8_t  mc2fw_lift_comp;       // MC->FW 전환 중 수직 양력 저하 자동 쓰로틀 보정 (%, 0..100, 기본 0)
    uint16_t fw2mc_min_throttle;    // FW->MC 전환 중 활공 급하강 방지 최소 쓰로틀 하한 (us, 1000..2000, 기본 1000=비활성)
    uint8_t  trans_iterm_carry;     // 모드 전환 순간 PID I-term 인계 비율 (%, 0..100, 기본 100)
    uint8_t  trans_force_angle;     // 전환 및 M3 홀드 구간 동안 ANGLE 모드 강제 (0=OFF, 1=ON, 기본 ON)
    uint8_t  tri_force_angle;       // 트리콥터 프로파일에서 상시 ANGLE 강제, 타 모드 스위치 무시 (0=OFF, 1=ON, 기본 ON)
} vtolTransConfig_t;

PG_DECLARE(vtolTransConfig_t, vtolTransConfig);

typedef enum {
    VTOL_TRANS_IDLE = 0,
    VTOL_TRANS_PREP = 1,
    VTOL_TRANS_TILT = 2,
} vtolTransPhase_e;

typedef struct vtolTransAuthority_s {
    float theta;               // 추정 틸트각 (rad, 0 = 트리콥터 수직, pi/2 = 비행기 전방)
    float tau;                 // 정규화 각도 비율 (0.0 = 호버, 1.0 = 비행기)
    float c;                   // cos(theta)
    float s;                   // sin(theta)
    float wRollMotor;          // M1/M2 롤 가중치: cos(theta) * K(roll_gain)
    float wPitchMotor;         // M1/M2 Stab Pitch 가중치: cos(theta) * K_pitch
    float wYawMotor;           // M1/M2 요 가중치: sin(theta) * K(yaw_motor_gain)
    float wYawServo;           // S1/S2 요 가중치: cos(theta) * K(yaw_servo_gain)
    float wTiltPitchServo;     // S1/S2 전후진 보완(RC Pitch 등) 가중치: cos(theta)
    float wTailPitchGain;      // M3 피치 PID 게인 배율 (MC->FW 중반~홀드: mc2fw_pitch_gain 반영)
    float wTailFw2Mc;          // FW->MC M3 진입 가중치: 1 - sin(theta)
    float throttleScale;       // MC->FW 쓰로틀 보정 배율 (>= 1.0)
    float throttleFloor;       // FW->MC 정규화 최소 쓰로틀 하한 (0.0..1.0)
    bool  mc2fw;               // 현재 전환 방향 (true = 트리->비행기)
    bool  active;              // 틸트 전환 진행 중 여부
    vtolTransPhase_e phase;
} vtolTransAuthority_t;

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
void vtolCaptureHandoverState(uint8_t prevPidProfileIndex, uint8_t nextPidProfileIndex);
void vtolRestoreItermHandover(void);
void vtolUpdateTransition(void);
const vtolTransAuthority_t *vtolGetTransitionAuthority(void);
void vtolApplyTiltServoTransition(int16_t targetServos[]);
bool vtolIsTiltTransitionActive(void);
float vtolGetTransitionHoverWeight(void); // 1.0 = Tricopter hover, 0.0 = Airplane cruise
bool vtolIsMc2FwMotorDelayActive(void);
float vtolGetMc2FwTailGain(void);   // Tilt/Hold 1.0 -> Fade smoothstep 1->0 -> 0
float vtolGetMotorOutputLimitBlendPercent(void); // 전환 활성 시 블렌딩된 motor_output_limit(%), 비활성 시 -1.0f
bool vtolShouldForceAngleMode(void);
void vtolMarkLevelTrimDirty(void);
void vtolCommitLevelTrimOnDisarm(void);
bool vtolTailControlActive(void);   // Y3 트리콥터 모드에서 M3 독립 제어 사용 여부
float vtolTailAirGate(float throttle); // G_air(T)
int vtolTailClampSign(void);        // M3 포화 방향 (-1 idle / 0 / +1 max)
void vtolTailSetClampSign(int sign);
