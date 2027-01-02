# Y3 VTOL 펌웨어 코드 에러 검사 리포트

- **검사 일시**: 2027-01-03
- **대상 워크스페이스**: `/home/betaflight/y3vtol` (`HEAD: 0948546` + 미커밋 변경 3개 파일: `vtol.c`, `vtol.h`, `settings.c`)
- **코드 수정 여부**: 없음 (검사 및 보고 전용)

---

## 1. 요약

| 구분 | 결과 |
|---|---|
| 기본 타겟 컴파일 (`FLYINGRCVTOLMINI`, `SOLOGOODF405WING`, `STM32F405`) | **통과** (에러 0, 경고 0 — `-Wall -Wextra -Werror -Wpedantic`) |
| 조건부 기능 플래그 조합 빌드/심볼 검사 (`CLOUD_BUILD` 등) | **결함 발견** (`USE_GPS`/`USE_GPS_RESCUE` 제외 시 링크 에러 심볼 존재) |
| 정적 분석 및 로직/안전성 정밀 검토 | **총 11건 발견** (Critical 1, High 2, Medium 6, Low 2 그룹) |

> **참고 (빌드 산출물 상태)**: `obj/betaflight_4.5.4_STM32F405_FLYINGRCVTOLMINI.hex`는 미커밋 수정(`vtol_tri_force_angle`) 이후 빌드되어 있으나, `obj/betaflight_4.5.4_STM32F405_SOLOGOODF405WING.hex`는 수정 이전 타임스탬프입니다.

---

## 2. 빌드 및 컴파일러 검사 결과

- **사용 툴체인**: `./tools/gcc-arm-none-eabi-10.3-2021.10/bin/arm-none-eabi-gcc`
- **표준 프로젝트 플래그**: `-std=gnu17 -Wall -Wextra -Werror -Wpedantic -Wunsafe-loop-optimizations -Wdouble-promotion -Wold-style-definition -O2`
- **결과**:
  - `FLYINGRCVTOLMINI`: 전체 수정/VTOL 대상 `.c` 파일 컴파일 통과 (0 errors, 0 warnings)
  - `SOLOGOODF405WING`: 전체 수정/VTOL 대상 `.c` 파일 컴파일 통과 (0 errors, 0 warnings)
  - `STM32F405` (기본): 전체 수정/VTOL 대상 `.c` 파일 컴파일 통과 (0 errors, 0 warnings)
  - 추가 정적 경고(`-Wshadow -Wlogical-op -Wduplicated-cond -Wduplicated-branches -Wnull-dereference`): VTOL 신규 코드(`vtol.c`, `position_hold.c`, `autopilot.c`, `gps_rescue_fw.c`, `gps_rescue_mc.c`)에서는 `PG_REGISTER_WITH_RESET_TEMPLATE` 매크로의 `-Wcast-qual` 외 논리/중복조건 경고 없음. 상류 Betaflight 코드(`mixer.c`, `msp.c`, `blackbox.c`, `cli.c`)에만 기존 `-Wshadow` 경고 존재.

---

## 3. 발견된 코드 에러 및 버그 상세

### [CRITICAL] #1. MC→FW 전환 시 M3 꼬리 모터 유지/감쇠(`mc2fw_motor_delay_ms`, `mc2fw_motor_fade_ms`) 즉시 취소 버그

- **위치**:
  - `src/main/config/config.c:921-927` (`changePidProfile`)
  - `src/main/flight/vtol.c:259-269` (`vtolNotifyTransitionStart`)
  - `src/main/flight/vtol.c:304` (`vtolUpdateTransition`)
  - `src/main/flight/vtol.c:418-426` (`vtolIsMc2FwMotorDelayActive`)
- **원인**:
  1. `changePidProfile()`에서 `vtolSetActiveProfile()`을 호출하는 `loadPidProfile()`보다 **먼저** `vtolNotifyTransitionStart(prevVtolProfile, nextVtolProfile, servo)`가 호출됩니다.
  2. `vtolNotifyTransitionStart()`는 MC→FW 전환 시 `motorTransitionActive = true;`를 설정한 직후, 함수 끝(269행)에서 `vtolUpdateTransition()`을 호출합니다.
  3. `vtolUpdateTransition()`(304행)은 `vtolIsMc2FwMotorDelayActive()`를 호출하며, 이 함수(423행)는 아래 조건을 검사합니다.
     ```c
     if (!ARMING_FLAG(ARMED) || vtolGetActiveProfile() != VTOL_PROFILE_AIRPLANE) {
         motorTransitionActive = false;
         return false;
     }
     ```
  4. 아직 `loadPidProfile()` 실행 전이므로 `vtolGetActiveProfile()`은 여전히 `VTOL_PROFILE_TRICOPTER (1)`을 반환합니다. 따라서 `motorTransitionActive`가 설정된 지 5줄 만에 **항상 `false`로 즉시 초기화**됩니다.
- **영향**:
  - 비행 중 트리콥터→비행기(MC→FW) 전환 시 `mc2fw_motor_delay_ms`(M3 홀드)와 `mc2fw_motor_fade_ms`(M3 페이드아웃)가 **전혀 동작하지 않습니다**.
  - 전환 직후 `mixerInit()` → `mixerResetDisarmedMotors()`(`mixer_init.c:579`)와 `applyMixToMotors()`(`mixer.c:498`)에서 M3 꼬리 모터가 **첫 프레임에 즉시 정지(`disarmMotorOutput`)** 됩니다. 전방 모터가 틸트 대기(`mc2fw_delay_ms`) 또는 틸트 진행(`mc2fw_tilt_ms`) 중일 때도 꼬리 추력이 즉시 소실되어 피치 지지력을 잃습니다.
  - `vtolShouldForceAngleMode()`의 M3 홀드 구간 ANGLE 강제(`vtol.c:478`), `vtolComputeAuthority()`의 홀드 구간 `mc2fw_pitch_gain` 유지(`vtol.c:150`), `DEBUG_VTOL_TRANS`의 M3 홀드 상태 출력도 함께 무력화됩니다.
  - 부수적으로 `delayMs == 0 && effectiveTiltMs == 0` 즉시 전환 시 `vtolUpdateTransition()` 299행이 이전 프로파일 기준 resting `theta`를 계산하는 1프레임 불일치도 발생합니다.

---

### [HIGH] #2. `SOLOGOODF405WING` 타겟에서 `SERVO5_PIN`, `SERVO6_PIN` 기본 리소스 초기화 누락

- **위치**:
  - `src/config/configs/SOLOGOODF405WING/config.h:64-65, 109-110`
  - `src/main/flight/servos.c:80-91` (`pgResetFn_servoConfig`)
- **원인**:
  - `SOLOGOODF405WING/config.h`는 `SERVO5_PIN (PB10)`, `SERVO6_PIN (PB11)`과 `TIMER_PIN_MAPPING`을 정의하고 있으며, `servoMixerAirplane` / `servoMixerTri`에서도 서보 5·6번(추가 에일러론/러더)을 기본 믹싱합니다.
  - 그러나 `servos.c`의 `pgResetFn_servoConfig()`는 `SERVO1_PIN` ~ `SERVO4_PIN`(`ioTags[0..3]`)만 초기화하고 `SERVO5_PIN` ~ `SERVO8_PIN`에 대한 매핑 코드가 없습니다.
- **영향**:
  - `SOLOGOODF405WING` 보드 초기화(`defaults`) 시 서보 5번(PB10), 6번(PB11)이 미할당(`NONE`) 상태로 남아 CLI에서 수동으로 `resource SERVO 5/6`을 지정하기 전까지 물리 출력이 나오지 않습니다.

---

### [HIGH] #3. 트리콥터 `POS_HOLD` 무지자기 모드(`pos_hold_without_mag = ON`) 시 GPS 헤딩 미확정 판별 실패

- **위치**:
  - `src/main/flight/position_hold.c:107-118` (`sensorsOk`)
  - `src/main/flight/imu.c:91, 191-196, 660, 677`
- **원인**:
  - Betaflight 2025.12.5에서 이식된 `position_hold.c:116`은 지자기(Mag)가 없거나 비정상일 때 `posHoldWithoutMag && canUseGPSHeading` 조건으로 GPS 기반 헤딩이 확정되었는지 확인합니다.
  - 그러나 본 코드베이스(Betaflight 4.5 기반)의 `imu.c:193`에서는 `USE_GPS`가 컴파일되어 있으면 부팅 직후 `canUseGPSHeading = true;`로 **고정**되며 이후 한 번도 갱신되지 않습니다. 실제 GPS COG 헤딩 초기화 여부는 `imuCalculateEstimatedAttitude()` 내부의 함수 지역 정적 변수 `static bool gpsHeadingInitialized = false;`로만 관리됩니다.
- **영향**:
  - 지자기 없이 `pos_hold_without_mag = ON` 설정 후 수직 이륙 직후(전진 비행으로 `GPS_COG_MIN_GROUNDSPEED`를 넘어 진북 기준 요각이 초기화되기 전) `POS_HOLD`를 활성화하면 `sensorsOk()`가 `true`를 반환합니다.
  - `autopilot.c:303`이 미교정 요각(`attitude.values.yaw`)으로 ENU 위치 오차를 기체 좌표계로 회전시켜 오방향 가속(toilet-bowling / flyaway)이 10m sanity check 발동 전까지 발생할 수 있습니다.

---

### [MEDIUM] #4. 트리콥터 `POS_HOLD` 중 스틱 조작 시 각도 제한(`0.5 * ap_max_angle`) 미적용 (Dead Store)

- **위치**:
  - `src/main/flight/pid.c:386-420` (`pidLevel`)
- **원인**:
  - 386행에서 `angleTarget = angleLimit * currentPidSetpoint * maxSetpointRateInv;`로 이미 `angleTarget`을 계산한 후, 413행에서 `angleLimit = fminf(0.5f * autopilotConfig()->maxAngle, angleLimit);`로 `angleLimit`만 변경합니다.
  - 이후 `pidLevel()` 내부에서 `angleLimit` 변수는 다시 사용되지 않으며 `angleTarget`도 재계산되거나 클램핑되지 않습니다. (402행, 409행의 `angleLimit = 85.0f;` 역시 미사용)
- **영향**:
  - 트리콥터 `POS_HOLD` 활성화 중 파일럿이 스틱으로 위치를 이동할 때 의도된 `0.5 * ap_max_angle` 제한이 적용되지 않고 일반 ANGLE 모드의 전체 `angle_limit`이 그대로 적용됩니다.

---

### [MEDIUM] #5. 선택적 기능 플래그(`USE_GPS`, `USE_GPS_RESCUE`, `USE_ACC`) 비활성 빌드 시 링크 에러 및 가드 누락

- **위치**:
  - `src/main/flight/servos.c:558-561` (`isWiggleGpsReady`)
  - `src/main/fc/core.c:584` (`tryArm`)
  - `src/main/target/common_post.h:528-531`
- **원인**:
  1. `servos.c:560`이 `#if defined(USE_GPS) && defined(USE_GPS_RESCUE)` 가드 없이 `gpsSol.numSat`과 `gpsRescueConfig()->minSats`를 참조합니다. (`-DCLOUD_BUILD -DUSE_SERVOS -DUSE_ACC` 빌드 오브젝트에서 미정의 심볼 `gpsSol`, `gpsRescueConfigs_SystemArray` 확인)
  2. `core.c:584`가 `#ifdef USE_GPS` 내부에서 `#ifdef USE_GPS_RESCUE` 가드 없이 `gpsRescueConfig()->minSats`를 참조합니다. (`USE_GPS` 활성 + `USE_ACC` 비활성 조합 시 `common_post.h`가 `USE_GPS_RESCUE`를 `#undef`하여 링크 에러 발생)
  3. `common_post.h:528-531`의 `#if !defined(USE_ACC)` 블록에서 `USE_GPS_RESCUE`, `USE_ACRO_TRAINER`는 `#undef`되지만 `USE_POSITION_HOLD`는 `#undef`되지 않습니다.
- **영향**:
  - 현재 기본 Y3 VTOL 타겟(`FLYINGRCVTOLMINI`, `SOLOGOODF405WING`, `STM32F405`)에서는 영향이 없으나, GPS 또는 ACC를 제외한 `CLOUD_BUILD` / 커스텀 빌드 시 링크 실패가 발생합니다.

---

### [MEDIUM] #6. 고정익 GPS Rescue / FW PosHold 피치 스무딩 초기값 이중 오프셋 및 클램프 불일치

- **위치**:
  - `src/main/flight/gps_rescue_fw.c:368-376` (`calculateAltitudePitch`)
  - `src/main/flight/gps_rescue_fw.c:1473-1481` (`gpsRescueFwPosHoldUpdate`)
- **원인**:
  - 정상 출력 목표는 `targetFinalPitch = (midPitch * 100.0f) + rawPitchLimited;`이며 범위는 `[midPitch*100 + outputMin, midPitch*100 + outputMax]`입니다.
  - 그러나 스무딩 필터 초기화 시 아래와 같이 계산합니다.
    ```c
    smoothedPitch = constrainf((midPitch * 100.0f) + (attitude.values.pitch * 10.0f), outputMin, outputMax);
    ```
  - `attitude.values.pitch * 10.0f`는 이미 절대 피치각(centideg)이므로 `midPitch * 100.0f`를 더하면 초기 오프셋이 이중 적용되며, 클램프 구간도 `midPitch * 100.0f`가 누락된 `[outputMin, outputMax]`로 제한됩니다.
- **영향**:
  - `midPitch`(PID Profile 3 Pitch I)가 0이 아닐 때 고정익 GPS Rescue 진입/페이즈 전환 또는 FW PosHold 진입 직후 초기 피치 명령에 불필요한 점프(단차)가 발생합니다.

---

### [MEDIUM] #7. 고정익 GPS Rescue `RESCUE_INITIALIZE` 도달 불가능 분기 및 `shuttleDistance == 0` 미방어

- **위치**:
  - `src/main/flight/gps_rescue_fw.c:1032-1037` (`gpsRescueFwUpdate`)
  - `src/main/flight/gps_rescue_fw.c:398-417` (`initShuttlePoints`)
- **원인**:
  1. `else if (rescueState.sensor.distanceToHomeM < 30.0f)`가 `else if (rescueState.sensor.distanceToHomeM < 5.0f && ...)`보다 먼저 평가되므로 `< 5.0f` 분기(`RESCUE_ABORT`)는 **절대 도달하지 않는 죽은 코드(Dead Code)**입니다.
  2. FW PosHold의 `fwPosHoldInitCDPoints()`(1359행)는 `(shuttleDistance > 0.0f) ? shuttleDistance : 50.0f` 폴백을 두었지만, Rescue의 `initShuttlePoints()`(413행)에는 폴백이 없습니다.
- **영향**:
  - `< 5m` 저고도 조건 분기가 무효화되며, Profile 3 Roll F(`shuttleDistance`)가 0이고 `shuttleCount > 0`인 설정에서는 `shuttlePointB == shuttlePointA`가 되어 셔틀 왕복이 정상 거리로 형성되지 않고 즉시 터치 카운트됩니다.

---

### [MEDIUM] #8. `processRxModes()` 내 `GPS_RESCUE_MODE`와 `POS_HOLD_MODE`/`vtolShouldForceAngleMode()` 평가 순서 역전

- **위치**:
  - `src/main/fc/core.c:984-1037` (`processRxModes`)
- **원인**:
  - `POS_HOLD_MODE` 활성 조건(989행)과 `vtolShouldForceAngleMode()`(1001행, 내부에서 `FLIGHT_MODE(GPS_RESCUE_MODE)` 검사)가 모두 `GPS_RESCUE_MODE`를 참조하지만, 실제 `GPS_RESCUE_MODE` 플래그 갱신은 그 아래인 1029~1036행에서 수행됩니다.
- **영향**:
  - `POS_HOLD` 상태에서 `GPS_RESCUE`로 진입하는 첫 RX 프레임 동안 `POS_HOLD_MODE`와 `GPS_RESCUE_MODE`가 동시에 활성화되어 `pid.c:395`에서 `POS_HOLD` 목표각이 `GPS_RESCUE` 목표각을 1프레임 덮어씁니다 (다음 RX 프레임에서 해소).

---

### [MEDIUM] #9. `ADJUSTMENT_LEVEL_ROLL` / `ADJUSTMENT_LEVEL_PITCH` 연속(노브) 모드 불필요 EEPROM 기록 및 `-1` OSD 표시 누락

- **위치**:
  - `src/main/fc/rc_adjustments.c:503-525, 738, 840-873`
  - `src/main/flight/vtol.c:480-492`
- **원인**:
  1. 연속(Absolute/노브) 모드에서는 `rcData[channelIndex]`가 RC 지터로 ±1us만 변해도 `applyAbsoluteAdjustment()`가 실행되며, 계산된 `newValue`가 기존 `accelerometerTrims` 값과 동일해도 무조건 `vtolMarkLevelTrimDirty()`를 호출합니다.
  2. 이로 인해 노브를 조작하지 않았더라도 매 디스암마다 `vtolCommitLevelTrimOnDisarm()`이 `writeEEPROM()`과 비퍼를 실행할 수 있습니다.
  3. `updateOsdAdjustmentData()`(738행)는 `newValue == -1`을 "변경 없음/미지원" 센티넬로 취급하므로, 음수 값을 갖는 `LEVEL_ROLL`/`LEVEL_PITCH`가 정확히 `-1`(-0.1°)일 때 OSD 표시가 갱신되지 않습니다.

---

### [LOW] #10. 미사용 데드 파라미터 `vtol_level_pitch` 잔존

- **위치**:
  - `src/main/flight/vtol.h:57`
  - `src/main/flight/vtol.c:64`
  - `src/main/cli/settings.c:1815`
- **원인**:
  - 커밋 `94aea27`에서 `pid.c`의 `vtolTailConfig()->level_pitch` 적용 코드와 `vtolGetHoverPitchOffsetScale()`을 제거하고 `ADJUSTMENT_LEVEL_ROLL/PITCH`(`accelerometerTrims`)로 대체했으나, 구조체 필드와 CLI 설정(`vtol_level_pitch`)은 그대로 남아 있습니다.
- **영향**:
  - 사용자가 CLI에서 `vtol_level_pitch`를 설정해도 비행 제어에 아무 효과가 없습니다. (EEPROM 레이아웃 유지를 위해 구조체 필드는 reserved로 두더라도 CLI 노출 여부는 검토 필요)

---

### [LOW] #11. 기타 경미한 코드/설정 주의사항

1. **미커밋 `PG_VTOL_TRANS_CONFIG` 구조체 크기 변경 시 PG 버전 미증가** (`src/main/flight/vtol.h:75`, `src/main/flight/vtol.c:68`):
   - `uint8_t tri_force_angle` 추가로 `sizeof(vtolTransConfig_t)`가 12→14바이트로 커졌으나 PG 버전은 `0` 유지. `pgLoad()`(`pg.c:75-85`)가 `pgResetInstance()` 후 `MIN(size, pgSize)`를 복사하므로 기존 12바이트 EEPROM 업그레이드 시 `tri_force_angle = 1`로 안전하게 초기화되지만, Betaflight PG 버전 규약상 버전 증가 또는 호환 의도 명시가 권장됩니다.
2. **중복 `#include`** (`src/main/fc/core.c:65, 77`): `#include "flight/vtol.h"`가 두 번 포함되어 있습니다.
3. **MC GPS Rescue 0 나눗셈 방어 미흡** (`src/main/flight/gps_rescue_mc.c:352, 423, 497`):
   - `targetAltitudeChange == 0.0f`일 때 `actualAltitudeChange / targetAltitudeChange`가 `NaN`/`Inf`를 생성(상류 BF 4.5 동일 패턴).
   - `imuYawGain == 0` 또는 `descentDistanceM == 0.0f`일 때 0 나눗셈 방어 코드 없음(CLI 범위 설정 시에는 정상 범위로 제한됨).
4. **`FEATURE_MOTOR_STOP` + 비-에어모드와 `vtol_fw2mc_min_throttle` 상호작용** (`src/main/flight/mixer.c:901-909`):
   - `FEATURE_MOTOR_STOP` 활성 및 `AIRMODE` 비활성 상태에서 스로틀 스틱이 `mincheck` 미만이면 `applyMotorStop()`이 `vtolAuth->throttleFloor`보다 우선하여 모터를 정지시킵니다.
5. **부팅 시 FW PosHold 기본 `throttlePwm`의 활성 프로파일 의존** (`src/main/flight/gps_rescue_fw.c:1302, 1318`):
   - 부팅 시 `gpsRescueFwPosHoldInit()` → `fwPosHoldResetRuntime()`이 `gpsRescueConfigs(VTOL_PROFILE_AIRPLANE)` 대신 `gpsRescueConfig()`를 읽어 트리콥터 부팅 시 트리콥터 `throttleHover`가 초기 대입됩니다(실제 FW PosHold 활성 시 재초기화되므로 비행 중 실해는 없음).
6. **CRSF 비-레거시(표준 Betaflight) 모드에서 `POS_HOLD_MODE` 문자열 미표시** (`src/main/telemetry/crsf.c:542-559`):
   - `CRSF_TELEMETRY_MODE_LEGACY`에서는 `"POSHOLD"`를 전송하지만, 표준 모드에서는 `POS_HOLD_MODE` 분기가 없어 `"STAB"`으로 표시됩니다.
