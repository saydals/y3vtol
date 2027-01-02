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

#include "build/debug.h"
#include "common/axis.h"
#include "common/maths.h"
#include "config/config.h"
#include "config/feature.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "flight/failsafe.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/servos.h"
#include "io/beeper.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "sensors/sensors.h"

#include "vtol.h"

#define VTOL_HALF_PI (M_PIf * 0.5f)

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

// Y3 VTOL 양방향 전환 세부 제어 설정 (신규 PG 563: 기존 EEPROM 설정 보존)
// 버전 0 유지: tri_force_angle 추가 시 pgLoad()가 기본값 리셋 후 MIN(size, pgSize) 복사하므로
// 기존 12바이트 EEPROM 설정을 유지한 채 tri_force_angle만 기본값(1)으로 안전 초기화됨
PG_REGISTER_WITH_RESET_TEMPLATE(vtolTransConfig_t, vtolTransConfig, PG_VTOL_TRANS_CONFIG, 0);

PG_RESET_TEMPLATE(vtolTransConfig_t, vtolTransConfig,
    .mc2fw_roll_gain = 100,
    .mc2fw_yaw_motor_gain = 100,
    .mc2fw_yaw_servo_gain = 100,
    .fw2mc_roll_gain = 100,
    .fw2mc_yaw_motor_gain = 100,
    .fw2mc_yaw_servo_gain = 100,
    .mc2fw_pitch_gain = 100,
    .mc2fw_lift_comp = 0,
    .fw2mc_min_throttle = 1000,
    .trans_iterm_carry = 100,
    .trans_force_angle = 1,
    .tri_force_angle = 1,
);

static bool     thetaInitialized = false;
static float    currentTheta = VTOL_HALF_PI; // 0 = 호버(수직), pi/2 = 비행기(전방)
static bool     tiltTransitionActive = false;
static bool     activeIsMc2Fw = true;
static timeMs_t transitionStartMs = 0;
static uint16_t activeDelayMs = 0;
static uint32_t activeEffectiveTiltMs = 0;
static float    thetaStart = 0.0f;
static float    thetaTarget = 0.0f;

static bool     motorTransitionActive = false;
static timeMs_t motorTiltEndMs = 0;
static uint16_t activeMotorDelayMs = 0;
static uint16_t activeMotorFadeMs = 0;
static int      tailClampSign = 0;

static bool     itermHandoverPending = false;
static bool     levelTrimDirty = false;
static float    savedIterm[XYZ_AXIS_COUNT] = { 0.0f, 0.0f, 0.0f };
static float    limitTriPercent = 100.0f;
static float    limitFwPercent = 100.0f;

static vtolTransAuthority_t currentAuthority;

static inline float vtolProfileRestingTheta(uint8_t vtolProfile)
{
    return (vtolProfile == VTOL_PROFILE_TRICOPTER) ? 0.0f : VTOL_HALF_PI;
}

// 양 끝(0도, 90도)에서는 1.0으로 원래 프로파일 값과 일치하고 45도 중간에서만 비례값을 조절하는 곡선
static inline float vtolMidCurve(uint8_t gainPercent, float sin2Theta)
{
    const float k = 1.0f + ((float)gainPercent * 0.01f - 1.0f) * sin2Theta;
    return (k > 0.0f) ? k : 0.0f;
}

static float normalizeMotorOutputLimit(uint8_t rawLimit)
{
    return (rawLimit > 0 && rawLimit <= 100) ? (float)rawLimit : 100.0f;
}

static void vtolComputeAuthority(float theta, bool mc2fw, bool active, vtolTransPhase_e phase, float prepRamp)
{
    const vtolTransConfig_t *cfg = vtolTransConfig();
    theta = constrainf(theta, 0.0f, VTOL_HALF_PI);

    const float tau = theta / VTOL_HALF_PI;
    float c = cos_approx(theta);
    float s = sin_approx(theta);
    if (theta <= 0.0f) {
        c = 1.0f;
        s = 0.0f;
    } else if (theta >= VTOL_HALF_PI) {
        c = 0.0f;
        s = 1.0f;
    }
    const float sin2 = constrainf(2.0f * c * s, 0.0f, 1.0f);

    const uint8_t rollGain     = mc2fw ? cfg->mc2fw_roll_gain      : cfg->fw2mc_roll_gain;
    const uint8_t yawMotorGain = mc2fw ? cfg->mc2fw_yaw_motor_gain : cfg->fw2mc_yaw_motor_gain;
    const uint8_t yawServoGain = mc2fw ? cfg->mc2fw_yaw_servo_gain : cfg->fw2mc_yaw_servo_gain;

    const float kRoll     = active ? vtolMidCurve(rollGain, sin2)     : 1.0f;
    const float kYawMotor = active ? vtolMidCurve(yawMotorGain, sin2) : 1.0f;
    const float kYawServo = active ? vtolMidCurve(yawServoGain, sin2) : 1.0f;

    // MC->FW 피치 게인: 스위치 직후(theta=0) 단차 방지를 위해 0~45도에서 1.0 -> g_pitch로 진입 후 홀드 종료까지 유지
    float kPitch = 1.0f;
    if (mc2fw && (active || motorTransitionActive)) {
        const float gPitch = (float)cfg->mc2fw_pitch_gain * 0.01f;
        kPitch = (theta < (VTOL_HALF_PI * 0.5f)) ? (1.0f + (gPitch - 1.0f) * sin2) : gPitch;
        if (kPitch < 0.0f) {
            kPitch = 0.0f;
        }
    }

    currentAuthority.theta = theta;
    currentAuthority.tau = tau;
    currentAuthority.c = c;
    currentAuthority.s = s;
    currentAuthority.wRollMotor = c * kRoll;
    currentAuthority.wPitchMotor = c * kPitch;
    currentAuthority.wYawMotor = s * kYawMotor;
    currentAuthority.wYawServo = c * kYawServo;
    currentAuthority.wTiltPitchServo = c;
    currentAuthority.wTailPitchGain = kPitch;
    currentAuthority.wTailFw2Mc = 1.0f - s;
    currentAuthority.throttleScale = 1.0f;
    currentAuthority.throttleFloor = 0.0f;
    currentAuthority.mc2fw = mc2fw;
    currentAuthority.active = active;
    currentAuthority.phase = phase;

    if (active && ARMING_FLAG(ARMED) && !FLIGHT_MODE(GPS_RESCUE_MODE) && !failsafeIsActive()) {
        if (mc2fw && cfg->mc2fw_lift_comp > 0) {
            currentAuthority.throttleScale = constrainf(1.0f + ((float)cfg->mc2fw_lift_comp * 0.01f) * sin2, 1.0f, 2.0f);
        } else if (!mc2fw && cfg->fw2mc_min_throttle > 1000) {
            const float floorNorm = constrainf(((float)cfg->fw2mc_min_throttle - 1000.0f) * 0.001f, 0.0f, 1.0f);
            currentAuthority.throttleFloor = floorNorm * constrainf(prepRamp, 0.0f, 1.0f);
        }
    }
}

void vtolCaptureHandoverState(uint8_t prevPidProfileIndex, uint8_t nextPidProfileIndex)
{
    if (prevPidProfileIndex < PID_PROFILE_COUNT && nextPidProfileIndex < PID_PROFILE_COUNT) {
        const float prevLim = normalizeMotorOutputLimit(pidProfiles(prevPidProfileIndex)->motor_output_limit);
        const float nextLim = normalizeMotorOutputLimit(pidProfiles(nextPidProfileIndex)->motor_output_limit);
        if (vtolProfileFromPidProfile(prevPidProfileIndex) == VTOL_PROFILE_TRICOPTER) {
            limitTriPercent = prevLim;
            limitFwPercent = nextLim;
        } else {
            limitFwPercent = prevLim;
            limitTriPercent = nextLim;
        }
    }

    if (ARMING_FLAG(ARMED)) {
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            savedIterm[axis] = pidData[axis].I;
        }
        itermHandoverPending = true;
    } else {
        itermHandoverPending = false;
    }
}

void vtolRestoreItermHandover(void)
{
    if (!itermHandoverPending) {
        return;
    }
    itermHandoverPending = false;

    if (!ARMING_FLAG(ARMED)) {
        return;
    }

    const float carry = constrainf((float)vtolTransConfig()->trans_iterm_carry * 0.01f, 0.0f, 1.0f);
    if (carry <= 0.0f) {
        return;
    }

    const float lim = pidRuntime.itermLimit;
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        pidData[axis].I = constrainf(savedIterm[axis] * carry, -lim, lim);
    }
}

void vtolNotifyTransitionStart(uint8_t fromProfile, uint8_t toProfile, const int16_t currentServos[])
{
    UNUSED(currentServos);

    if (fromProfile == toProfile) {
        return;
    }

    const timeMs_t now = millis();
    const bool isMcToFw = (toProfile == VTOL_PROFILE_AIRPLANE);

    if (!thetaInitialized) {
        currentTheta = vtolProfileRestingTheta(fromProfile);
        thetaInitialized = true;
    }

    thetaStart = tiltTransitionActive ? currentTheta : vtolProfileRestingTheta(fromProfile);
    thetaTarget = vtolProfileRestingTheta(toProfile);
    activeIsMc2Fw = isMcToFw;

    const uint16_t delayMs = isMcToFw ? vtolConfig()->mc2fw_delay_ms : vtolConfig()->fw2mc_delay_ms;
    const uint16_t fullTiltMs = isMcToFw ? vtolConfig()->mc2fw_tilt_ms : vtolConfig()->fw2mc_tilt_ms;
    const float remainingFraction = fabsf(thetaTarget - thetaStart) / VTOL_HALF_PI;
    const uint32_t effectiveTiltMs = (uint32_t)lrintf((float)fullTiltMs * remainingFraction);

    transitionStartMs = now;
    activeDelayMs = delayMs;
    activeEffectiveTiltMs = effectiveTiltMs;

    if (delayMs == 0 && effectiveTiltMs == 0) {
        currentTheta = thetaTarget;
        tiltTransitionActive = false;
    } else {
        currentTheta = thetaStart;
        tiltTransitionActive = true;
    }

    // MC -> FW 전환 시 M3 꼬리 모터 유지 타이머: 틸트 완료(theta = 90도) 시점부터 Hold + Fade 진행
    const uint16_t motorDelayMs = vtolConfig()->mc2fw_motor_delay_ms;
    const uint16_t motorFadeMs = vtolTailConfig()->mc2fw_motor_fade_ms;
    if (isMcToFw && ARMING_FLAG(ARMED) && (tiltTransitionActive || motorDelayMs > 0 || motorFadeMs > 0)) {
        motorTiltEndMs = now + (uint32_t)delayMs + effectiveTiltMs;
        activeMotorDelayMs = motorDelayMs;
        activeMotorFadeMs = motorFadeMs;
        motorTransitionActive = true;
    } else {
        motorTransitionActive = false;
    }

    vtolUpdateTransition();
}

void vtolUpdateTransition(void)
{
    if (!thetaInitialized) {
        currentTheta = vtolProfileRestingTheta(vtolGetActiveProfile());
        thetaInitialized = true;
    }

    vtolTransPhase_e phase = VTOL_TRANS_IDLE;
    float prepRamp = 1.0f;

    if (tiltTransitionActive) {
        const uint32_t elapsedMs = millis() - transitionStartMs;
        const uint32_t totalMs = (uint32_t)activeDelayMs + activeEffectiveTiltMs;

        if (elapsedMs >= totalMs) {
            currentTheta = thetaTarget;
            tiltTransitionActive = false;
            phase = VTOL_TRANS_IDLE;
        } else if (elapsedMs < activeDelayMs) {
            currentTheta = thetaStart;
            phase = VTOL_TRANS_PREP;
            prepRamp = (activeDelayMs > 0) ? ((float)elapsedMs / (float)activeDelayMs) : 1.0f;
        } else {
            phase = VTOL_TRANS_TILT;
            const float p = (activeEffectiveTiltMs > 0)
                ? constrainf((float)(elapsedMs - activeDelayMs) / (float)activeEffectiveTiltMs, 0.0f, 1.0f)
                : 1.0f;
            currentTheta = thetaStart + (thetaTarget - thetaStart) * p;
        }
    } else {
        currentTheta = vtolProfileRestingTheta(vtolGetActiveProfile());
    }

    // M3 Hold/Fade 만료 상태 동기화
    const bool m3HoldActive = vtolIsMc2FwMotorDelayActive();
    const bool mc2fwContext = tiltTransitionActive ? activeIsMc2Fw : (vtolGetActiveProfile() == VTOL_PROFILE_AIRPLANE);

    vtolComputeAuthority(currentTheta, mc2fwContext, tiltTransitionActive, phase, prepRamp);

    const float m3Weight = m3HoldActive
        ? vtolGetMc2FwTailGain()
        : ((vtolGetActiveProfile() == VTOL_PROFILE_TRICOPTER) ? (tiltTransitionActive ? currentAuthority.wTailFw2Mc : 1.0f) : 0.0f);

    DEBUG_SET(DEBUG_VTOL_TRANS, 0, (int16_t)phase + (m3HoldActive ? 10 : 0));
    DEBUG_SET(DEBUG_VTOL_TRANS, 1, (int16_t)lrintf(RADIANS_TO_DEGREES(currentAuthority.theta) * 10.0f));
    DEBUG_SET(DEBUG_VTOL_TRANS, 2, (int16_t)lrintf(currentAuthority.wRollMotor * 100.0f));
    DEBUG_SET(DEBUG_VTOL_TRANS, 3, (int16_t)lrintf(currentAuthority.wYawMotor * 100.0f));
    DEBUG_SET(DEBUG_VTOL_TRANS, 4, (int16_t)lrintf(currentAuthority.wYawServo * 100.0f));
    DEBUG_SET(DEBUG_VTOL_TRANS, 5, (int16_t)lrintf(currentAuthority.wPitchMotor * 100.0f));
    DEBUG_SET(DEBUG_VTOL_TRANS, 6, (int16_t)lrintf(currentAuthority.throttleScale * 100.0f));
    DEBUG_SET(DEBUG_VTOL_TRANS, 7, (int16_t)lrintf(m3Weight * 100.0f));
}

const vtolTransAuthority_t *vtolGetTransitionAuthority(void)
{
    if (!thetaInitialized) {
        vtolUpdateTransition();
    }
    return &currentAuthority;
}

void vtolApplyTiltServoTransition(int16_t targetServos[])
{
    if (!tiltTransitionActive) {
        return;
    }

    // writeServos()가 mixTable()과 별도 주기로 호출될 수 있으므로 최신 각도 보장
    vtolUpdateTransition();
    if (!tiltTransitionActive) {
        return;
    }

#ifdef USE_SERVOS
    const vtolTransAuthority_t *a = &currentAuthority;
    const bool gimbalTiltEnabled = featureIsEnabled(FEATURE_SERVO_TILT);

    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        if (gimbalTiltEnabled && (i == SERVO_GIMBAL_PITCH || i == SERVO_GIMBAL_ROLL)) {
            continue;
        }

        const servoParam_t *triConf = &servoProfiles(VTOL_PROFILE_TRICOPTER)->servoConf[i];
        const servoParam_t *fwConf  = &servoProfiles(VTOL_PROFILE_AIRPLANE)->servoConf[i];

        const int16_t triMid = servoGetProfileMiddleOrForward(VTOL_PROFILE_TRICOPTER, i);
        const int16_t fwMid  = servoGetProfileMiddleOrForward(VTOL_PROFILE_AIRPLANE, i);
        const float basePwm  = (1.0f - a->tau) * (float)triMid + a->tau * (float)fwMid;

        float triDefl = 0.0f;
        float fwDefl  = 0.0f;

        if (i < VTOL_TILT_SERVO_COUNT) {
            // S1, S2 틸트 서보: 기본 각도 이동 + (TRI Stab Yaw * K_yawServo + TRI RC/Stab Pitch) * cos(theta)
            triDefl = servoEvalProfileDeflectionPwm(VTOL_PROFILE_TRICOPTER, i, a->wYawServo, a->wTiltPitchServo);
            fwDefl  = servoEvalProfileDeflectionPwm(VTOL_PROFILE_AIRPLANE,  i, a->s, a->s);
        } else {
            // S3~S8 조종면(에일러론/엘리베이터 등): FW->MC 스냅 방지 및 sin(theta) 연속 블렌딩
            triDefl = servoEvalProfileDeflectionPwm(VTOL_PROFILE_TRICOPTER, i, 1.0f - a->s, 1.0f - a->s);
            fwDefl  = servoEvalProfileDeflectionPwm(VTOL_PROFILE_AIRPLANE,  i, a->s, a->s);
        }

        const int16_t unionMin = MIN(triConf->min, fwConf->min);
        const int16_t unionMax = MAX(triConf->max, fwConf->max);
        targetServos[i] = constrain((int16_t)lrintf(basePwm + triDefl + fwDefl), unionMin, unionMax);
    }
#else
    UNUSED(targetServos);
#endif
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
    return 1.0f - currentAuthority.tau;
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

    const timeMs_t now = millis();
    // 틸트 진행 중(now < motorTiltEndMs)에는 항상 M3 유지
    if ((int32_t)(now - motorTiltEndMs) < 0) {
        return true;
    }

    // 틸트 완료 시점부터 Hold + Fade 시간 동안 활성
    const uint32_t postTiltElapsed = (uint32_t)(now - motorTiltEndMs);
    if (postTiltElapsed >= (uint32_t)activeMotorDelayMs + (uint32_t)activeMotorFadeMs) {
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

    const timeMs_t now = millis();
    if ((int32_t)(now - motorTiltEndMs) < 0) {
        return 1.0f;
    }

    const uint32_t postTiltElapsed = (uint32_t)(now - motorTiltEndMs);
    if (postTiltElapsed < activeMotorDelayMs || activeMotorFadeMs == 0) {
        return 1.0f;
    }

    const float x = constrainf((float)(postTiltElapsed - activeMotorDelayMs) / (float)activeMotorFadeMs, 0.0f, 1.0f);
    const float s = x * x * (3.0f - 2.0f * x);
    return 1.0f - s;
}

float vtolGetMotorOutputLimitBlendPercent(void)
{
    if (!tiltTransitionActive) {
        return -1.0f;
    }
    return limitTriPercent + (limitFwPercent - limitTriPercent) * currentAuthority.tau;
}

bool vtolShouldForceAngleMode(void)
{
    if (!sensors(SENSOR_ACC) || FLIGHT_MODE(GPS_RESCUE_MODE)) {
        return false;
    }
    // Y3 VTOL: 트리콥터 프로파일에서는 모드 스위치와 무관하게 ANGLE 강제 (호버 Acro/Horizon 금지)
    // 비행기 프로파일은 전환/M3 홀드 구간의 기존 강제(trans_force_angle)만 적용
    if (vtolTransConfig()->tri_force_angle && vtolGetActiveProfile() == VTOL_PROFILE_TRICOPTER) {
        return true;
    }
    if (!vtolTransConfig()->trans_force_angle) {
        return false;
    }
    return tiltTransitionActive || vtolIsMc2FwMotorDelayActive();
}

void vtolMarkLevelTrimDirty(void)
{
    levelTrimDirty = true;
}

void vtolCommitLevelTrimOnDisarm(void)
{
    if (!levelTrimDirty || ARMING_FLAG(ARMED)) {
        return;
    }
    levelTrimDirty = false;
    writeEEPROM();
    beeper(BEEPER_ACC_CALIBRATION);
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
