/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "platform.h"

#ifdef USE_SERVOS

#include "build/build_config.h"

#include "common/filter.h"
#include "common/maths.h"
#include "common/time.h"

#include "config/config.h"
#include "config/config_reset.h"
#include "config/feature.h"

#include "drivers/pwm_output.h"
#include "drivers/time.h"

#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/imu.h"
#include "flight/failsafe.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/servos.h"

#include "io/gimbal.h"
#include "io/gps.h"

#include "pg/pg.h"
#include "pg/gps_rescue.h"
#include "pg/pg_ids.h"
#include "pg/rx.h"

#include "rx/rx.h"


PG_REGISTER_WITH_RESET_FN(servoConfig_t, servoConfig, PG_SERVO_CONFIG, 0);

void pgResetFn_servoConfig(servoConfig_t *servoConfig)
{
    servoConfig->dev.servoCenterPulse = 1500;
    servoConfig->dev.servoPwmRate = 50;
    servoConfig->tri_unarmed_servo = 1;
    servoConfig->servo_lowpass_freq = 0;
    servoConfig->channelForwardingStartChannel = AUX1;
    servoConfig->ready_to_arm_wiggle_hz = 4;
    servoConfig->servo_trim_step = 5;
    servoConfig->trim_aileron_dir = 1;
    servoConfig->trim_elevator_dir = 1;
    servoConfig->trim_rudder_dir = 1;

#ifdef SERVO1_PIN
    servoConfig->dev.ioTags[0] = IO_TAG(SERVO1_PIN);
#endif
#ifdef SERVO2_PIN
    servoConfig->dev.ioTags[1] = IO_TAG(SERVO2_PIN);
#endif
#ifdef SERVO3_PIN
    servoConfig->dev.ioTags[2] = IO_TAG(SERVO3_PIN);
#endif
#ifdef SERVO4_PIN
    servoConfig->dev.ioTags[3] = IO_TAG(SERVO4_PIN);
#endif
#ifdef SERVO5_PIN
    servoConfig->dev.ioTags[4] = IO_TAG(SERVO5_PIN);
#endif
#ifdef SERVO6_PIN
    servoConfig->dev.ioTags[5] = IO_TAG(SERVO6_PIN);
#endif
#ifdef SERVO7_PIN
    servoConfig->dev.ioTags[6] = IO_TAG(SERVO7_PIN);
#endif
#ifdef SERVO8_PIN
    servoConfig->dev.ioTags[7] = IO_TAG(SERVO8_PIN);
#endif
}

PG_REGISTER_ARRAY(servoMixerProfile_t, VTOL_PROFILE_COUNT, customServoMixerProfiles, PG_SERVO_MIXER, 1);

PG_REGISTER_ARRAY_WITH_RESET_FN(servoProfile_t, VTOL_PROFILE_COUNT, servoProfiles, PG_SERVO_PARAMS, 1);

void pgResetFn_servoProfiles(servoProfile_t *instance)
{
    for (int p = 0; p < VTOL_PROFILE_COUNT; p++) {
        for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
            RESET_CONFIG(servoParam_t, &instance[p].servoConf[i],
                .min = DEFAULT_SERVO_MIN,
                .max = DEFAULT_SERVO_MAX,
                .middle = DEFAULT_SERVO_MIDDLE,
                .rate = 100,
                .forwardFromChannel = CHANNEL_FORWARDING_DISABLED
            );
        }
    }
}

// no template required since default is zero
PG_REGISTER(gimbalConfig_t, gimbalConfig, PG_GIMBAL_CONFIG, 0);

int16_t servo[MAX_SUPPORTED_SERVOS];

static uint8_t servoRuleCount = 0;
static servoMixer_t currentServoMixer[MAX_SERVO_RULES];
static int16_t lastServoInput[INPUT_SOURCE_COUNT];
static int useServo;

// ============================================================
// Ready-to-Arm Wiggle constants
// ============================================================
#define READY_TO_ARM_WIGGLE_DURATION_US     1000000   // 1초 (에일러론 위글, WP/GPS 조건 시 동시 위글)
#define READY_TO_ARM_WIGGLE_INTERVAL_US     10000000  // 10초
#define READY_TO_ARM_WIGGLE_BOOT_DELAY_MS   5000      // 5초
#define READY_TO_ARM_WIGGLE_AMPLITUDE       150        // ±150
#define WIGGLE_STICK_THRESHOLD              20         // rcData가 midrc에서 ±20 이상 벗어나면 사용자 입력

typedef enum {
    WIGGLE_PHASE_IDLE,
    WIGGLE_PHASE_AILERON,       // 에일러론 위글, WP/GPS 조건 시 동시 위글 (1초)
} wigglePhase_e;

// ============================================================
// Ready-to-Arm Wiggle state variables
// ============================================================
static wigglePhase_e wigglePhase      = WIGGLE_PHASE_IDLE;
static timeUs_t      wiggleStartUs    = 0;
static timeUs_t      lastWiggleTimeUs = 0;

#define COUNT_SERVO_RULES(rules) (sizeof(rules) / sizeof(servoMixer_t))
// mixer rule format servo, input, rate, speed, min, max, box
// Y3 VTOL 비행기 기본 서보 믹서:
// Servo 1(0), Servo 2(1)는 틸트 서보(90도 전방 고정: middle 유지, 믹싱 제외)
// Servo 3(2) = 에일러론(Roll), Servo 4(3) = 엘리베이터(Pitch) (4서보 FLYINGRCVTOLMINI 기본 호환)
// Servo 5(4) = 추가 에일러론(Roll), Servo 6(5) = 러더(Yaw) (6서보 이상 확장 보드용)
static const servoMixer_t servoMixerAirplane[] = {
    { 2, INPUT_STABILIZED_ROLL,  100, 0, 0, 100, 0 },
    { 3, INPUT_STABILIZED_PITCH, 100, 0, 0, 100, 0 },
    { 4, INPUT_STABILIZED_ROLL,  100, 0, 0, 100, 0 },
    { 5, INPUT_STABILIZED_YAW,   100, 0, 0, 100, 0 },
};

static const servoMixer_t servoMixerFlyingWing[] = {
    { SERVO_FLAPPERON_1, INPUT_STABILIZED_ROLL,  100, 0, 0, 100, 0 },
    { SERVO_FLAPPERON_1, INPUT_STABILIZED_PITCH, 100, 0, 0, 100, 0 },
    { SERVO_FLAPPERON_2, INPUT_STABILIZED_ROLL, -100, 0, 0, 100, 0 },
    { SERVO_FLAPPERON_2, INPUT_STABILIZED_PITCH, 100, 0, 0, 100, 0 },
    { SERVO_THROTTLE,    INPUT_STABILIZED_THROTTLE, 100, 0, 0, 100, 0 },
};

// Y3 VTOL 트리콥터 기본 서보 믹서: Servo 1(0), Servo 2(1) 틸트 서보(Yaw) + 조종면(Servo 3~6) 유지 (F3)
static const servoMixer_t servoMixerTri[] = {
    { 0, INPUT_STABILIZED_YAW,    100, 0, 0, 100, 0 },
    { 1, INPUT_STABILIZED_YAW,   -100, 0, 0, 100, 0 },
    { 2, INPUT_STABILIZED_ROLL,   100, 0, 0, 100, 0 },
    { 3, INPUT_STABILIZED_PITCH,  100, 0, 0, 100, 0 },
    { 4, INPUT_STABILIZED_ROLL,   100, 0, 0, 100, 0 },
    { 5, INPUT_STABILIZED_YAW,    100, 0, 0, 100, 0 },
};

#if defined(USE_UNCOMMON_MIXERS)
static const servoMixer_t servoMixerBI[] = {
    { SERVO_BICOPTER_LEFT, INPUT_STABILIZED_YAW,   100, 0, 0, 100, 0 },
    { SERVO_BICOPTER_LEFT, INPUT_STABILIZED_PITCH, -100, 0, 0, 100, 0 },
    { SERVO_BICOPTER_RIGHT, INPUT_STABILIZED_YAW,   100, 0, 0, 100, 0 },
    { SERVO_BICOPTER_RIGHT, INPUT_STABILIZED_PITCH, 100, 0, 0, 100, 0 },
};

static const servoMixer_t servoMixerDual[] = {
    { SERVO_DUALCOPTER_LEFT, INPUT_STABILIZED_PITCH, 100, 0, 0, 100, 0 },
    { SERVO_DUALCOPTER_RIGHT, INPUT_STABILIZED_ROLL,  100, 0, 0, 100, 0 },
};

static const servoMixer_t servoMixerSingle[] = {
    { SERVO_SINGLECOPTER_1, INPUT_STABILIZED_YAW,   100, 0, 0, 100, 0 },
    { SERVO_SINGLECOPTER_1, INPUT_STABILIZED_PITCH, 100, 0, 0, 100, 0 },
    { SERVO_SINGLECOPTER_2, INPUT_STABILIZED_YAW,   100, 0, 0, 100, 0 },
    { SERVO_SINGLECOPTER_2, INPUT_STABILIZED_PITCH, 100, 0, 0, 100, 0 },
    { SERVO_SINGLECOPTER_3, INPUT_STABILIZED_YAW,   100, 0, 0, 100, 0 },
    { SERVO_SINGLECOPTER_3, INPUT_STABILIZED_ROLL,  100, 0, 0, 100, 0 },
    { SERVO_SINGLECOPTER_4, INPUT_STABILIZED_YAW,   100, 0, 0, 100, 0 },
    { SERVO_SINGLECOPTER_4, INPUT_STABILIZED_ROLL,  100, 0, 0, 100, 0 },
};

static const servoMixer_t servoMixerHeli[] = {
    { SERVO_HELI_LEFT, INPUT_STABILIZED_PITCH,   -50, 0, 0, 100, 0 },
    { SERVO_HELI_LEFT, INPUT_STABILIZED_ROLL,    -87, 0, 0, 100, 0 },
    { SERVO_HELI_LEFT, INPUT_RC_AUX1,    100, 0, 0, 100, 0 },
    { SERVO_HELI_RIGHT, INPUT_STABILIZED_PITCH,  -50, 0, 0, 100, 0 },
    { SERVO_HELI_RIGHT, INPUT_STABILIZED_ROLL,  87, 0, 0, 100, 0 },
    { SERVO_HELI_RIGHT, INPUT_RC_AUX1,    100, 0, 0, 100, 0 },
    { SERVO_HELI_TOP, INPUT_STABILIZED_PITCH,   100, 0, 0, 100, 0 },
    { SERVO_HELI_TOP, INPUT_RC_AUX1,    100, 0, 0, 100, 0 },
    { SERVO_HELI_RUD, INPUT_STABILIZED_YAW, 100, 0, 0, 100, 0 },
};
#else
#define servoMixerBI NULL
#define servoMixerDual NULL
#define servoMixerSingle NULL
#define servoMixerHeli NULL
#endif // USE_UNCOMMON_MIXERS

static const servoMixer_t servoMixerGimbal[] = {
    { SERVO_GIMBAL_PITCH, INPUT_GIMBAL_PITCH, 125, 0, 0, 100, 0 },
    { SERVO_GIMBAL_ROLL, INPUT_GIMBAL_ROLL,  125, 0, 0, 100, 0 },
};

const mixerRules_t servoMixers[] = {
    { 0, NULL },                // entry 0
    { COUNT_SERVO_RULES(servoMixerTri), servoMixerTri },       // MULTITYPE_TRI
    { 0, NULL },                // MULTITYPE_QUADP
    { 0, NULL },                // MULTITYPE_QUADX
    { COUNT_SERVO_RULES(servoMixerBI), servoMixerBI },        // MULTITYPE_BI
    { COUNT_SERVO_RULES(servoMixerGimbal), servoMixerGimbal },    // * MULTITYPE_GIMBAL
    { 0, NULL },                // MULTITYPE_Y6
    { 0, NULL },                // MULTITYPE_HEX6
    { COUNT_SERVO_RULES(servoMixerFlyingWing), servoMixerFlyingWing },// * MULTITYPE_FLYING_WING
    { 0, NULL },                // MULTITYPE_Y4
    { 0, NULL },                // MULTITYPE_HEX6X
    { 0, NULL },                // MULTITYPE_OCTOX8
    { 0, NULL },                // MULTITYPE_OCTOFLATP
    { 0, NULL },                // MULTITYPE_OCTOFLATX
    { COUNT_SERVO_RULES(servoMixerAirplane), servoMixerAirplane },  // * MULTITYPE_AIRPLANE
    { COUNT_SERVO_RULES(servoMixerHeli), servoMixerHeli },                // * MULTITYPE_HELI_120_CCPM
    { 0, NULL },                // * MULTITYPE_HELI_90_DEG
    { 0, NULL },                // MULTITYPE_VTAIL4
    { 0, NULL },                // MULTITYPE_HEX6H
    { 0, NULL },                // * MULTITYPE_PPM_TO_SERVO
    { COUNT_SERVO_RULES(servoMixerDual), servoMixerDual },      // MULTITYPE_DUALCOPTER
    { COUNT_SERVO_RULES(servoMixerSingle), servoMixerSingle },    // MULTITYPE_SINGLECOPTER
    { 0, NULL },                // MULTITYPE_ATAIL4
    { 0, NULL },                // MULTITYPE_CUSTOM
    { 0, NULL },                // MULTITYPE_CUSTOM_PLANE
    { 0, NULL },                // MULTITYPE_CUSTOM_TRI
    { 0, NULL },
};

int16_t determineServoMiddleOrForwardFromChannel(servoIndex_e servoIndex)
{
    const uint8_t channelToForwardFrom = servoParams(servoIndex)->forwardFromChannel;

    if (channelToForwardFrom != CHANNEL_FORWARDING_DISABLED && channelToForwardFrom < rxRuntimeState.channelCount) {
        return scaleRangef(constrainf(rcData[channelToForwardFrom], PWM_RANGE_MIN, PWM_RANGE_MAX), PWM_RANGE_MIN, PWM_RANGE_MAX, servoParams(servoIndex)->min, servoParams(servoIndex)->max);
    }

    return servoParams(servoIndex)->middle;
}

int16_t servoGetProfileMiddleOrForward(uint8_t vtolProfileIdx, uint8_t servoIndex)
{
    if (vtolProfileIdx >= VTOL_PROFILE_COUNT || servoIndex >= MAX_SUPPORTED_SERVOS) {
        return DEFAULT_SERVO_MIDDLE;
    }
    const servoParam_t *conf = &servoProfiles(vtolProfileIdx)->servoConf[servoIndex];
    const uint8_t channelToForwardFrom = (uint8_t)conf->forwardFromChannel;
    if (channelToForwardFrom != CHANNEL_FORWARDING_DISABLED && channelToForwardFrom < rxRuntimeState.channelCount) {
        return scaleRangef(constrainf(rcData[channelToForwardFrom], PWM_RANGE_MIN, PWM_RANGE_MAX), PWM_RANGE_MIN, PWM_RANGE_MAX, conf->min, conf->max);
    }
    return conf->middle;
}

float servoEvalProfileDeflectionPwm(uint8_t vtolProfileIdx, uint8_t targetServo, float yawWeight, float otherWeight)
{
    if (vtolProfileIdx >= VTOL_PROFILE_COUNT || targetServo >= MAX_SUPPORTED_SERVOS) {
        return 0.0f;
    }

    const uint8_t mode = mixerConfigs(vtolProfileIdx)->mixerMode;
    const servoMixer_t *rules = NULL;
    uint8_t ruleCount = 0;
    const servoMixer_t *custom = &customServoMixerProfiles(vtolProfileIdx)->rules[0];

    if (mode == MIXER_CUSTOM_AIRPLANE || mode == MIXER_CUSTOM_TRI
        || ((mode == MIXER_AIRPLANE || mode == MIXER_TRI) && custom[0].rate != 0)) {
        rules = custom;
        while (ruleCount < MAX_SERVO_RULES && custom[ruleCount].rate != 0) {
            ruleCount++;
        }
    } else if (mode < ARRAYLEN(servoMixers) && servoMixers[mode].rule) {
        rules = servoMixers[mode].rule;
        ruleCount = servoMixers[mode].servoRuleCount;
    }

    if (!rules || ruleCount == 0) {
        return 0.0f;
    }

    const servoParam_t *conf = &servoProfiles(vtolProfileIdx)->servoConf[targetServo];
    if ((uint8_t)conf->forwardFromChannel != CHANNEL_FORWARDING_DISABLED) {
        return 0.0f;
    }

    float rawSum = 0.0f;
    for (uint8_t i = 0; i < ruleCount; i++) {
        if (rules[i].targetChannel != targetServo || rules[i].inputSource >= INPUT_SOURCE_COUNT || rules[i].inputSource == INPUT_RESERVED_14) {
            continue;
        }
        if (rules[i].box != 0 && !IS_RC_MODE_ACTIVE(BOXSERVO1 + rules[i].box - 1)) {
            continue;
        }

        const uint8_t from = rules[i].inputSource;
        const int16_t SERVO_MIXER_FULL_RANGE = 1000;
        const int16_t ruleMin = rules[i].min * SERVO_MIXER_FULL_RANGE / 100 - SERVO_MIXER_FULL_RANGE / 2;
        const int16_t ruleMax = rules[i].max * SERVO_MIXER_FULL_RANGE / 100 - SERVO_MIXER_FULL_RANGE / 2;
        const int32_t dir = (conf->reversedSources & (1U << from)) ? -1 : 1;
        const int32_t clipped = constrain(((int32_t)lastServoInput[from] * rules[i].rate) / 100, ruleMin, ruleMax);
        const float weight = (from == INPUT_STABILIZED_YAW) ? yawWeight : otherWeight;
        rawSum += (float)(dir * clipped) * weight;
    }

    rawSum = (rawSum * (float)conf->rate) * 0.01f;

    const float rangeDown = (float)(conf->middle - conf->min);
    const float rangeUp   = (float)(conf->max - conf->middle);
    if (rawSum < 0.0f) {
        return rawSum * rangeDown / 500.0f;
    } else if (rawSum > 0.0f) {
        return rawSum * rangeUp / 500.0f;
    }
    return 0.0f;
}

/**
 * 서보 출력을 사용자 설정 min/max/middle에 맞게 비례 스케일링
 * - 기본 설정(1000-1500-2000)과 다를 때만 적용
 * - AUX Channel Forwarding 활성화 시 이중 스케일링 방지 (constrain만 수행)
 * - uint8_t 캐스팅으로 부호 확장(Sign Extension) 버그 방지
 */
static void scaleServoOutput(int i)
{
    int16_t min = servoParams(i)->min;
    int16_t max = servoParams(i)->max;
    int16_t middle = servoParams(i)->middle;

    const int16_t DEFAULT_HALF_RANGE = 500;

    int16_t rangeDown = middle - min;
    int16_t rangeUp = max - middle;

    // 기본 설정과 다를 때만 스케일링
    if (rangeDown == DEFAULT_HALF_RANGE && rangeUp == DEFAULT_HALF_RANGE) {
        servo[i] = constrain(servo[i], min, max);
        return;
    }

    // uint8_t 캐스팅으로 부호 확장 버그 방지
    const uint8_t channelToForwardFrom = servoParams(i)->forwardFromChannel;
    if (channelToForwardFrom != CHANNEL_FORWARDING_DISABLED) {
        servo[i] = constrain(servo[i], min, max);
        return;
    }

    int16_t deviation = servo[i] - middle;
    int32_t scaled = middle;

    if (deviation < 0) {
        scaled += (int32_t)deviation * rangeDown / DEFAULT_HALF_RANGE;
    } else if (deviation > 0) {
        scaled += (int32_t)deviation * rangeUp / DEFAULT_HALF_RANGE;
    } else {
        servo[i] = constrain(servo[i], min, max);
        return;
    }

    servo[i] = constrain((int16_t)scaled, min, max);
}

int servoDirection(int servoIndex, int inputSource)
{
    // determine the direction (reversed or not) from the direction bitfield of the servo
    if (servoParams(servoIndex)->reversedSources & (1 << inputSource)) {
        return -1;
    } else {
        return 1;
    }
}

void loadCustomServoMixer(void)
{
    // reset settings
    servoRuleCount = 0;
    memset(currentServoMixer, 0, sizeof(currentServoMixer));

    // load custom mixer into currentServoMixer
    for (int i = 0; i < MAX_SERVO_RULES; i++) {
        // check if done
        if (customServoMixers(i)->rate == 0) {
            break;
        }
        currentServoMixer[i] = *customServoMixers(i);
        servoRuleCount++;
    }
}

uint8_t getActiveServoRuleCount(void)
{
    return servoRuleCount;
}

const servoMixer_t *getCurrentServoMixer(void)
{
    return currentServoMixer;
}

static void servoConfigureOutput(void)
{
    if (useServo) {
        servoRuleCount = servoMixers[getMixerMode()].servoRuleCount;
        if (servoMixers[getMixerMode()].rule) {
            for (int i = 0; i < servoRuleCount; i++)
                currentServoMixer[i] = servoMixers[getMixerMode()].rule[i];
        }
    }

    switch (getMixerMode()) {
    case MIXER_CUSTOM_AIRPLANE:
    case MIXER_CUSTOM_TRI:
        loadCustomServoMixer();
        break;
    case MIXER_AIRPLANE:
    case MIXER_TRI:
        if (customServoMixers(0)->rate != 0) {
            loadCustomServoMixer();
        }
        break;
    default:
        break;
    }
}

void servosOnModeSwitch(void)
{
    useServo = mixers[getMixerMode()].useServo;
    if (featureIsEnabled(FEATURE_SERVO_TILT) || featureIsEnabled(FEATURE_CHANNEL_FORWARDING)) {
        useServo = 1;
    }

    if (mixerIsTricopter()) {
        servosTricopterInit();
    }

    servoConfigureOutput();
    wigglePhase = WIGGLE_PHASE_IDLE;
}


void servosInit(void)
{
    // enable servos for mixes that require them. note, this shifts motor counts.
    useServo = mixers[getMixerMode()].useServo;
    // if we want camstab/trig, that also enables servos, even if mixer doesn't
    if (featureIsEnabled(FEATURE_SERVO_TILT) || featureIsEnabled(FEATURE_CHANNEL_FORWARDING)) {
        useServo = 1;
    }

    // give all servos a default command
    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        servo[i] = DEFAULT_SERVO_MIDDLE;
    }

    if (mixerIsTricopter()) {
        servosTricopterInit();
    }

    servoConfigureOutput();

    // Initialize Ready-to-Arm Wiggle state
    wigglePhase = WIGGLE_PHASE_IDLE;
    wiggleStartUs = 0;
    lastWiggleTimeUs = 0;
}

void servoMixerLoadMix(int index)
{
    // we're 1-based
    index++;
    // clear existing
    for (int i = 0; i < MAX_SERVO_RULES; i++) {
        customServoMixersMutable(i)->targetChannel = customServoMixersMutable(i)->inputSource = customServoMixersMutable(i)->rate = customServoMixersMutable(i)->box = 0;
    }
    for (int i = 0; i < servoMixers[index].servoRuleCount; i++) {
        *customServoMixersMutable(i) = servoMixers[index].rule[i];
    }
}

STATIC_UNIT_TESTED void forwardAuxChannelsToServos(uint8_t firstServoIndex)
{
    // start forwarding from this channel
    int channelOffset = servoConfig()->channelForwardingStartChannel;
    const int maxAuxChannelCount = MIN(MAX_AUX_CHANNEL_COUNT, rxConfig()->max_aux_channel);
    for (int servoOffset = 0; servoOffset < maxAuxChannelCount && channelOffset < MAX_SUPPORTED_RC_CHANNEL_COUNT; servoOffset++) {
        pwmWriteServo(firstServoIndex + servoOffset, rcData[channelOffset++]);
    }
}

// Write and keep track of written servos

static uint32_t servoWritten;

STATIC_ASSERT(sizeof(servoWritten) * 8 >= MAX_SUPPORTED_SERVOS, servoWritten_is_too_small);

static void writeServoWithTracking(uint8_t index, servoIndex_e servoname)
{
    pwmWriteServo(index, servo[servoname]);
    servoWritten |= (1 << servoname);
}

static void updateGimbalServos(uint8_t firstServoIndex)
{
    writeServoWithTracking(firstServoIndex + 0, SERVO_GIMBAL_PITCH);
    writeServoWithTracking(firstServoIndex + 1, SERVO_GIMBAL_ROLL);
}

static void servoTable(void);
static void filterServos(void);

void writeServos(void)
{
    servoWritten = 0;
    servoTable();
    vtolApplyTiltServoTransition(servo);
    filterServos();

    uint8_t servoIndex = 0;
    switch (getMixerMode()) {
    case MIXER_TRI:
    case MIXER_CUSTOM_TRI:
        // 트리콥터 모드에서도 비행기와 동일하게 Servo 1~8(servo[0..7]) 1:1 물리 핀 순서로 출력
        if (!(servosTricopterIsEnabledServoUnarmed() || ARMING_FLAG(ARMED))) {
            servo[0] = 0;
            servo[1] = 0;
        }
        for (int i = SERVO_PLANE_INDEX_MIN; i <= SERVO_PLANE_INDEX_MAX; i++) {
            writeServoWithTracking(servoIndex++, i);
        }
        break;

    case MIXER_FLYING_WING:
        writeServoWithTracking(servoIndex++, SERVO_FLAPPERON_1);
        writeServoWithTracking(servoIndex++, SERVO_FLAPPERON_2);
        break;

    case MIXER_CUSTOM_AIRPLANE:
    case MIXER_AIRPLANE:
        for (int i = SERVO_PLANE_INDEX_MIN; i <= SERVO_PLANE_INDEX_MAX; i++) {
            writeServoWithTracking(servoIndex++, i);
        }
        break;

#ifdef USE_UNCOMMON_MIXERS
    case MIXER_BICOPTER:
        writeServoWithTracking(servoIndex++, SERVO_BICOPTER_LEFT);
        writeServoWithTracking(servoIndex++, SERVO_BICOPTER_RIGHT);
        break;

    case MIXER_HELI_120_CCPM:
        writeServoWithTracking(servoIndex++, SERVO_HELI_LEFT);
        writeServoWithTracking(servoIndex++, SERVO_HELI_RIGHT);
        writeServoWithTracking(servoIndex++, SERVO_HELI_TOP);
        writeServoWithTracking(servoIndex++, SERVO_HELI_RUD);
        break;

    case MIXER_DUALCOPTER:
        writeServoWithTracking(servoIndex++, SERVO_DUALCOPTER_LEFT);
        writeServoWithTracking(servoIndex++, SERVO_DUALCOPTER_RIGHT);
        break;

    case MIXER_SINGLECOPTER:
        for (int i = SERVO_SINGLECOPTER_INDEX_MIN; i <= SERVO_SINGLECOPTER_INDEX_MAX; i++) {
            writeServoWithTracking(servoIndex++, i);
        }
        break;
#endif // USE_UNCOMMON_MIXERS

    default:
        break;
    }

    // Two servos for SERVO_TILT, if enabled
    if (featureIsEnabled(FEATURE_SERVO_TILT) || getMixerMode() == MIXER_GIMBAL) {
        updateGimbalServos(servoIndex);
        servoIndex += 2;
    }

    // Scan servos and write those marked forwarded and not written yet
    for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        const uint8_t channelToForwardFrom = servoParams(i)->forwardFromChannel;
        if ((channelToForwardFrom != CHANNEL_FORWARDING_DISABLED) && !(servoWritten & (1 << i))) {
            pwmWriteServo(servoIndex++, servo[i]);
        }
    }

    // forward AUX to remaining servo outputs (not constrained)
    if (featureIsEnabled(FEATURE_CHANNEL_FORWARDING)) {
        forwardAuxChannelsToServos(servoIndex);
        servoIndex += MAX_AUX_CHANNEL_COUNT;
    }
}

// ============================================================
// Ready-to-Arm Wiggle — Arming 준비 완료 시 서보 주기적 알림
// GPS Fix / Waypoint 존재 여부에 따라 엘리베이터 추가 위글
// ============================================================

// GPS 조건 만족? (minSats 이상 + GPS Fix)
static bool isWiggleGpsReady(void)
{
#if defined(USE_GPS) && defined(USE_GPS_RESCUE)
    return STATE(GPS_FIX) && (gpsSol.numSat >= gpsRescueConfig()->minSats);
#else
    return false;
#endif
}

// 엘리베이터 위글 조건: GPS OK + minSats 만족
static bool isWiggleElevatorReady(void)
{
    return isWiggleGpsReady();
}

static void updateReadyToArmWiggle(void)
{
    // 고정익 모드에서만 조종면 위글 수행 (트리콥터 틸트 서보 보호)
    if (!isFixedWing()) {
        wigglePhase = WIGGLE_PHASE_IDLE;
        return;
    }

    // OFF (0Hz)
    if (servoConfig()->ready_to_arm_wiggle_hz == 0) return;

    // 부팅 유예
    if (millis() < READY_TO_ARM_WIGGLE_BOOT_DELAY_MS) return;

    // Armed 또는 한 번이라도 무장된 적이 있으면(공중 disarm 후 활공 등) → 중단 (F10)
    if (ARMING_FLAG(ARMED) || ARMING_FLAG(WAS_EVER_ARMED)) {
        wigglePhase = WIGGLE_PHASE_IDLE;
        return;
    }

    // Arming 불가 → 중단 + 타이머 리셋
    if (isArmingDisabled()) {
        wigglePhase = WIGGLE_PHASE_IDLE;
        lastWiggleTimeUs = 0;
        return;
    }

    // 사용자 입력(스틱 조작) 감지 → 위글 중단 + 인터벌 타이머 재설정
    if ((fabsf(rcData[ROLL]  - rxConfig()->midrc) > WIGGLE_STICK_THRESHOLD) ||
        (fabsf(rcData[PITCH] - rxConfig()->midrc) > WIGGLE_STICK_THRESHOLD) ||
        (fabsf(rcData[YAW]   - rxConfig()->midrc) > WIGGLE_STICK_THRESHOLD)) {
        wigglePhase = WIGGLE_PHASE_IDLE;
        lastWiggleTimeUs = micros();
        return;
    }

    timeUs_t now = micros();
    const timeUs_t elapsed = cmpTimeUs(now, wiggleStartUs);

    switch (wigglePhase) {

    case WIGGLE_PHASE_IDLE:
        // 10초 인터벌 대기 후 위글 시작
        if (lastWiggleTimeUs == 0 ||
            cmpTimeUs(now, lastWiggleTimeUs) >= READY_TO_ARM_WIGGLE_INTERVAL_US) {
            wigglePhase = WIGGLE_PHASE_AILERON;
            wiggleStartUs = now;
            lastWiggleTimeUs = now;
        }
        break;

    case WIGGLE_PHASE_AILERON:
        // 에일러론 위글, WP/GPS 조건 시 동시 위글 (1초)
        if (elapsed > READY_TO_ARM_WIGGLE_DURATION_US) {
            wigglePhase = WIGGLE_PHASE_IDLE;
        }
        break;
    }
}

// 에일러론 위글 오프셋 (기존, Phase AILERON에서 활성)
static int16_t getReadyToArmWiggleOffset(void)
{
    if (wigglePhase != WIGGLE_PHASE_AILERON) return 0;

    float t = (float)cmpTimeUs(micros(), wiggleStartUs) * 1e-6f;
    return (int16_t)(sin_approx(2.0f * M_PIf * (float)servoConfig()->ready_to_arm_wiggle_hz * t)
                     * READY_TO_ARM_WIGGLE_AMPLITUDE);
}

// 엘리베이터 위글 오프셋 (GPS Fix 만족 시 활성)
static int16_t getReadyToArmWiggleElevatorOffset(void)
{
    if (wigglePhase != WIGGLE_PHASE_AILERON) return 0;
    if (!isWiggleElevatorReady()) return 0;

    float t = (float)cmpTimeUs(micros(), wiggleStartUs) * 1e-6f;
    return (int16_t)(sin_approx(2.0f * M_PIf * (float)servoConfig()->ready_to_arm_wiggle_hz * t)
                     * READY_TO_ARM_WIGGLE_AMPLITUDE);
}

void servoMixer(void)
{
    int16_t input[INPUT_SOURCE_COUNT]; // Range [-500:+500]
    static int16_t currentOutput[MAX_SERVO_RULES];

    if (FLIGHT_MODE(PASSTHRU_MODE) && isFixedWing() && !failsafeIsActive()) {
        // Direct passthru from RX (fixed-wing only, disabled in failsafe - F6)
        input[INPUT_STABILIZED_ROLL] = rcCommand[ROLL];
        input[INPUT_STABILIZED_PITCH] = rcCommand[PITCH];
        input[INPUT_STABILIZED_YAW] = rcCommand[YAW];
    } else {
        // Assisted modes (gyro only or gyro+acc according to AUX configuration in Gui
        input[INPUT_STABILIZED_ROLL] = pidData[FD_ROLL].Sum * PID_SERVO_MIXER_SCALING;
        input[INPUT_STABILIZED_PITCH] = pidData[FD_PITCH].Sum * PID_SERVO_MIXER_SCALING;
        input[INPUT_STABILIZED_YAW] = pidData[FD_YAW].Sum * PID_SERVO_MIXER_SCALING;

        // Reverse yaw servo when inverted in 3D mode
        if (featureIsEnabled(FEATURE_3D) && (rcData[THROTTLE] < rxConfig()->midrc)) {
            input[INPUT_STABILIZED_YAW] *= -1;
        }
    }

    input[INPUT_GIMBAL_PITCH] = scaleRange(attitude.values.pitch, -1800, 1800, -500, +500);
    input[INPUT_GIMBAL_ROLL] = scaleRange(attitude.values.roll, -1800, 1800, -500, +500);

    input[INPUT_STABILIZED_THROTTLE] = motor[0] - 1000 - 500;  // Since it derives from rcCommand or mincommand and must be [-500:+500]

    // center the RC input value around the RC middle value
    // by subtracting the RC middle value from the RC input value, we get:
    // data - middle = input
    // 2000 - 1500 = +500
    // 1500 - 1500 = 0
    // 1000 - 1500 = -500
    input[INPUT_RC_ROLL]     = rcData[ROLL]     - rxConfig()->midrc;
    input[INPUT_RC_PITCH]    = rcData[PITCH]    - rxConfig()->midrc;
    input[INPUT_RC_YAW]      = rcData[YAW]      - rxConfig()->midrc;
    input[INPUT_RC_THROTTLE] = rcData[THROTTLE] - rxConfig()->midrc;
    input[INPUT_RC_AUX1]     = rcData[AUX1]     - rxConfig()->midrc;
    input[INPUT_RC_AUX2]     = rcData[AUX2]     - rxConfig()->midrc;
    input[INPUT_RC_AUX3]     = rcData[AUX3]     - rxConfig()->midrc;
    input[INPUT_RC_AUX4]     = rcData[AUX4]     - rxConfig()->midrc;

    // ★ Ready-to-Arm Wiggle (GPS/WP 조건에 따라 Elevator/Rudder 동시 위글)
    updateReadyToArmWiggle();
    input[INPUT_STABILIZED_ROLL] += getReadyToArmWiggleOffset();
    // 엘리베이터 위글: GPS Fix 만족 시 PITCH에도 오프셋 주입
    input[INPUT_STABILIZED_PITCH] += getReadyToArmWiggleElevatorOffset();

    memcpy(lastServoInput, input, sizeof(lastServoInput));

    for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        servo[i] = 0;
    }

    // mix servos according to rules
    for (int i = 0; i < servoRuleCount; i++) {
        if (currentServoMixer[i].inputSource == INPUT_RESERVED_14) {
            continue;
        }
        // consider rule if no box assigned or box is active
        if (currentServoMixer[i].box == 0 || IS_RC_MODE_ACTIVE(BOXSERVO1 + currentServoMixer[i].box - 1)) {
            uint8_t target = currentServoMixer[i].targetChannel;
            uint8_t from = currentServoMixer[i].inputSource;
            const int16_t SERVO_MIXER_FULL_RANGE = 1000;
            int16_t min = currentServoMixer[i].min * SERVO_MIXER_FULL_RANGE / 100 - SERVO_MIXER_FULL_RANGE / 2;
            int16_t max = currentServoMixer[i].max * SERVO_MIXER_FULL_RANGE / 100 - SERVO_MIXER_FULL_RANGE / 2;

            if (currentServoMixer[i].speed == 0)
                currentOutput[i] = input[from];
            else {
                if (currentOutput[i] < input[from])
                    currentOutput[i] = constrain(currentOutput[i] + currentServoMixer[i].speed, currentOutput[i], input[from]);
                else if (currentOutput[i] > input[from])
                    currentOutput[i] = constrain(currentOutput[i] - currentServoMixer[i].speed, input[from], currentOutput[i]);
            }

            int32_t ruleOutput = servoDirection(target, from) * constrain(((int32_t)currentOutput[i] * currentServoMixer[i].rate) / 100, min, max);
            servo[target] += ruleOutput;
        } else {
            currentOutput[i] = 0;
        }
    }

    for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        servo[i] = ((int32_t)servoParams(i)->rate * servo[i]) / 100L;
        servo[i] += determineServoMiddleOrForwardFromChannel(i);
    }
}


static void servoTable(void)
{
    // airplane / servo mixes
    switch (getMixerMode()) {
    case MIXER_CUSTOM_TRI:
    case MIXER_TRI:
        servosTricopterMixer();
        break;
    case MIXER_CUSTOM_AIRPLANE:
    case MIXER_FLYING_WING:
    case MIXER_AIRPLANE:
    case MIXER_BICOPTER:
    case MIXER_DUALCOPTER:
    case MIXER_SINGLECOPTER:
    case MIXER_HELI_120_CCPM:
    case MIXER_GIMBAL:
        servoMixer();
        break;

    /*
    case MIXER_GIMBAL:
        servo[SERVO_GIMBAL_PITCH] = (((int32_t)servoParams(SERVO_GIMBAL_PITCH)->rate * attitude.values.pitch) / 50) + determineServoMiddleOrForwardFromChannel(SERVO_GIMBAL_PITCH);
        servo[SERVO_GIMBAL_ROLL] = (((int32_t)servoParams(SERVO_GIMBAL_ROLL)->rate * attitude.values.roll) / 50) + determineServoMiddleOrForwardFromChannel(SERVO_GIMBAL_ROLL);
        break;
    */

    default:
        break;
    }

    // camera stabilization
    if (featureIsEnabled(FEATURE_SERVO_TILT)) {
        // center at fixed position, or vary either pitch or roll by RC channel
        servo[SERVO_GIMBAL_PITCH] = determineServoMiddleOrForwardFromChannel(SERVO_GIMBAL_PITCH);
        servo[SERVO_GIMBAL_ROLL] = determineServoMiddleOrForwardFromChannel(SERVO_GIMBAL_ROLL);

        if (IS_RC_MODE_ACTIVE(BOXCAMSTAB)) {
            if (gimbalConfig()->mode == GIMBAL_MODE_MIXTILT) {
                servo[SERVO_GIMBAL_PITCH] -= (-(int32_t)servoParams(SERVO_GIMBAL_PITCH)->rate) * attitude.values.pitch / 50 - (int32_t)servoParams(SERVO_GIMBAL_ROLL)->rate * attitude.values.roll / 50;
                servo[SERVO_GIMBAL_ROLL] += (-(int32_t)servoParams(SERVO_GIMBAL_PITCH)->rate) * attitude.values.pitch / 50 + (int32_t)servoParams(SERVO_GIMBAL_ROLL)->rate * attitude.values.roll / 50;
            } else {
                servo[SERVO_GIMBAL_PITCH] += (int32_t)servoParams(SERVO_GIMBAL_PITCH)->rate * attitude.values.pitch / 50;
                servo[SERVO_GIMBAL_ROLL] += (int32_t)servoParams(SERVO_GIMBAL_ROLL)->rate * attitude.values.roll  / 50;
            }
        }
    }

    // Scale and constrain servos — asymmetric support with AUX forwarding protection
    for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        scaleServoOutput(i);
    }
}

bool isMixerUsingServos(void)
{
    return useServo;
}

static biquadFilter_t servoFilter[MAX_SUPPORTED_SERVOS];

void servosFilterInit(void)
{
    if (servoConfig()->servo_lowpass_freq) {
        for (int servoIdx = 0; servoIdx < MAX_SUPPORTED_SERVOS; servoIdx++) {
            biquadFilterInitLPF(&servoFilter[servoIdx], servoConfig()->servo_lowpass_freq, targetPidLooptime);
        }
    }

}
static void filterServos(void)
{
#if defined(MIXER_DEBUG)
    uint32_t startTime = micros();
#endif
    if (servoConfig()->servo_lowpass_freq) {
        const bool transActive = vtolIsTiltTransitionActive();
        for (int servoIdx = 0; servoIdx < MAX_SUPPORTED_SERVOS; servoIdx++) {
            servo[servoIdx] = lrintf(biquadFilterApply(&servoFilter[servoIdx], (float)servo[servoIdx]));
            // Sanity check (전환 중에는 두 프로파일 합집합 범위로 제한하여 틸트 클리핑 방지)
            int16_t minLim = servoParams(servoIdx)->min;
            int16_t maxLim = servoParams(servoIdx)->max;
            if (transActive) {
                minLim = MIN(servoProfiles(VTOL_PROFILE_TRICOPTER)->servoConf[servoIdx].min,
                             servoProfiles(VTOL_PROFILE_AIRPLANE)->servoConf[servoIdx].min);
                maxLim = MAX(servoProfiles(VTOL_PROFILE_TRICOPTER)->servoConf[servoIdx].max,
                             servoProfiles(VTOL_PROFILE_AIRPLANE)->servoConf[servoIdx].max);
            }
            servo[servoIdx] = constrain(servo[servoIdx], minLim, maxLim);
        }
    }
#if defined(MIXER_DEBUG)
    debug[0] = (int16_t)(micros() - startTime);
#endif
}
#endif // USE_SERVOS
