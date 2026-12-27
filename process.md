# Y3 VTOL 커스텀 베타플라이트 펌웨어 사전 조사 및 구현 계획서 (`process.md`)

---

## 1. 사전 조사 결론: **완전 구현 가능 (포기 사유 없음)**

`/home/betaflight/autopilot` (Betaflight 4.5.4 기반 고정익 개조 펌웨어), `/home/betaflight/master` (공식 Betaflight 저장소 — `origin/4.5-maintenance` 브랜치 포함), `/home/betaflight/inav` (INAV `mixer_profile` 구조), 그리고 `/home/betaflight/masterconfig` (공식 Betaflight Configurator 프론트엔드 소스) 4개 코드베이스를 정밀 대조 조사한 결과, **`todolist.txt`의 핵심 요구사항(PID 프로파일 전환을 이용한 2개의 독립 믹서/모터/서보 프로파일 저장 + 공식 컨피규레이터 완벽 호환 + CLI 공통/독립 파라미터 분리 + 듀얼 GPS 레스큐)은 우회 편법 없이 매우 깔끔하고 직관적인 구조로 100% 구현 가능**합니다.

### 1.1 핵심 검증 수치 (STM32F405 1MB 기준)
현재 `autopilot` 저장소에 빌드된 F405 ELF(`betaflight_STM32F405_FLYINGRC_F4WING.elf`) 및 링커 스크립트(`stm32_flash_f405.ld`) 실측 결과입니다.

| 리소스 항목 | F405 가용 용량 | 현재 `autopilot` 사용량 | Y3 VTOL 추가 예상량 | 여유 공간 | 판정 |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **코드 플래시 (`FLASH1`)** | 992 KB | ~434 KB (43.8%) | +15 ~ 25 KB (MC 레스큐 등) | **~533 KB 여유** | 매우 충분 |
| **설정 저장소 (`FLASH_CONFIG`)** | 16,384 B (16 KB) | **4,110 B** (76개 PG 합산) | **+約 400 ~ 460 B** (웨이포인트 PG 제거 시 오히려 감소 가능) | **~11,800 B 여유** | 매우 충분 |
| **메모리 (`RAM` + `CCM`)** | 192 KB (128K+64K) | ~91.7 KB (`data`+`bss`) | +約 2 KB | **~98 KB 여유** | 매우 충분 |

### 1.2 가장 우려했던 핵심 난제(#2)의 검증 결과
1. **공식 컨피규레이터 호환성 (`masterconfig` 소스 직접 검증 완료)**:
   - 공식 Betaflight Configurator는 **탭을 이동할 때마다** 해당 탭의 데이터를 MSP로 다시 요청합니다.
     - `SetupTab.vue`: 탭 진입 시 `MSP_MIXER_CONFIG` 재요청 → **3D 기체 모델 즉시 변경 (리부트 불필요)**
     - `MotorsTab.vue`: 탭 진입 시 `MSP_MIXER_CONFIG`, `MSP_MOTOR_CONFIG` 재요청 → **기체 타입(Tricopter ↔ Airplane), 모터 다이어그램, 슬라이더 즉시 변경 (리부트 불필요)**
     - `ServosTab.vue`: 탭 진입 시 `MSP_SERVO_CONFIGURATIONS`, `MSP_SERVO_MIX_RULES` 재요청 및 기체 종류와 무관하게 `Servo 1 ~ Servo 8` 전체 표시 → **서보 min/mid/max/rate/채널포워딩 즉시 변경 (리부트 불필요)**
   - 즉, PID 프로파일을 `1, 2, 3 (비행기)` ↔ `4, 5, 6 (트리콥터)`으로 전환(컨피규레이터 PID 탭 드롭다운, 조종기 스틱 단축키, AUX 프로파일 전환 스위치, CLI `profile` 명령 모두 동일하게 `changePidProfile()`을 호출)한 뒤 **탭 페이지만 이동해도 공식 컨피규레이터가 비행기 또는 트리콥터로 즉시 인식**합니다. (`PID_PROFILE_COUNT`를 기존 4에서 `6`으로 확장하면 공식 컨피규레이터가 `MSP_STATUS_EX`의 `numProfiles=6`을 읽어 자동으로 Profile 1~6을 표시하며, 2단 AUX 스위치 1000/2000 사용 시에도 `<1500` → 비행기, `≥1500` → 트리콥터로 자연스럽게 양분됩니다.)
2. **사전 조사에서 발견한 필수 선결 패치 5건 (구현 시 함께 해결해야 할 함정들)**:
   - **[함정 1] `API_VERSION_MINOR` 불일치**: 현재 `autopilot`의 `msp_protocol.h`에 `API_VERSION_MINOR`가 `50`(`1.50`)으로 올라가 있습니다. 공식 Betaflight 4.5는 `1.46`이며, 공식 컨피규레이터 최신 버전은 `1.47~1.49`일 때 신규 버전 전용 MSP 패킷 포맷으로 파싱하여 설정이 깨지거나 구버전(10.10.x)에서 버전 경고가 발생합니다. → **`API_VERSION_MINOR`를 공식 4.5 규격인 `46`(`1.46`)으로 복원**해야 공식 컨피규레이터와 100% 호환됩니다.
   - **[함정 2] `MSP_MIXER_CONFIG` 비행기 강제 보고 코드**: 현재 `autopilot/src/main/msp/msp.c:1587`에 `sbufWriteU8(dst, MIXER_AIRPLANE);`으로 하드코딩되어 있습니다. → **현재 활성 VTOL 믹서 프로파일의 `mixerConfig()->mixerMode`를 정상 반환하도록 복원**해야 합니다.
   - **[함정 3] 베타플라이트 순정 트리콥터 서보 핀 매핑 불일치**: 순정 Betaflight의 `writeServos()`는 `MIXER_TRI` / `MIXER_CUSTOM_TRI`일 때 논리 서보 3번(`SERVO_RUDDER`) 단 1개만 물리 `SERVO 1` 핀에 출력하고 물리 `SERVO 2` 핀은 아예 신호를 내보내지 않으며, `MIXER_AIRPLANE`은 논리 `servo[0..7]`을 물리 `SERVO 1..8` 핀에 1:1 출력합니다. → **트리콥터에서도 물리 `SERVO 1 ~ 8` 핀과 컨피규레이터 `Servo 1 ~ 8`(`servo 0 ~ 7`)이 비행기 모드와 완벽히 동일한 1:1 인덱스를 쓰도록 통일하고, 기본 트리콥터 믹서가 `Servo 1`, `Servo 2` 2개를 Yaw로 구동하도록 수정**해야 배선과 세팅이 일치합니다.
   - **[함정 4] 비행기 모드 부팅 시 3번 모터 하드웨어 미초기화 / 전환 시 잔류 회전 문제**: 부팅 시 `init.c`의 `motorDevInit()`이 현재 모드의 `getMotorCount()`만큼만 타이머/DShot 채널을 초기화하므로, 비행기 모드(모터 2개 사용)로 부팅하면 3번 모터 핀이 초기화되지 않아 트리콥터로 전환해도 3번 모터가 돌지 않습니다. 반대로 트리콥터에서 비행기로 전환 시 `motor[2]` 배열에 이전 출력값이 남으면 3번 모터가 계속 돕니다. → **하드웨어 초기화(`motorDevInit`)는 항상 두 프로파일의 최대 모터 수(3개)로 초기화하고, 비행기 모드에서는 미사용 모터(`i >= mixerRuntime.motorCount` 즉 3번 모터)에 매 루프 `disarmMotorOutput`을 강제 출력**하여 즉시 완전 정지시킵니다.
   - **[함정 5] `msp_box.c` 모드 비트마스크 고정**: `PASSTHRU`와 `SERVO1~3` 박스가 비행기 믹서일 때만 활성화되면 프로파일 전환 시 `MSP_STATUS_EX`의 모드 비트 순서가 밀립니다. → Y3 VTOL 전용 펌웨어이므로 `BOXPASSTHRU`, `BOXSERVO1~3`, `BOXGPSRESCUE`를 상시 등록(모드 탭 노출 유지, 실제 `PASSTHRU` 동작은 기존처럼 비행기 모드에서만 적용)하여 두 모드 간 `aux` 모드 테이블을 완벽히 공유합니다.

---

## 2. 기반 코드베이스 선정 전략

- **뼈대(Base) 저장소**: `/home/betaflight/autopilot` (Betaflight **4.5.4** 기반)을 새 작업 디렉터리(또는 브랜치)로 복사하여 사용합니다.
  - 이유: 고정익 비행 제어(로드리게스 I-term 회전, 서보 범위 500~2500 비례 스케일링, 예약 짐벌 서보 제거, 서보 트림 모드, 보드 정렬 튜닝 모드, `ADJUSTMENT_PID_PROFILE` AUX 프로파일 전환, 고정익 GPS 레스큐 및 Profile 3 매핑, OSD 레스큐 표시)가 이미 모두 구현·검증되어 있습니다.
- **멀티콥터 레스큐 이식 원본**: `/home/betaflight/master` 저장소의 **`origin/4.5-maintenance` 브랜치** (`src/main/flight/gps_rescue.c`, 998라인)에서 가져옵니다.
  - 이유: `master`의 최신 `HEAD`(2026.6-alpha)는 `autopilot.c` 기반으로 레스큐 아키텍처가 전면 개편되었으나, 같은 저장소 내 `origin/4.5-maintenance` 브랜치는 `autopilot`(4.5.4)과 `position.h`, `gps.h`, `imu.h`, `pid.h`, `gpsRescueConfig_t` 구조가 **1:1로 일치**하므로 충돌 없이 즉시 결합됩니다.

---

## 3. 세부 아키텍처 및 구현 방법

### 3.1 PID 프로파일 연동 듀얼 믹서 프로파일 (핵심 설계)

#### 1) PID 프로파일 ↔ 기체 모드 매핑 규칙 (최종 확정)
| 선택된 PID 프로파일 (1-기준) | 내부 인덱스 (0-기준) | 매핑되는 VTOL 기체 프로파일 | 비고 (디스암 / 컨피규레이터 상태) | **아밍(Arming) 및 비행 중 강제 적용 PID** |
| :---: | :---: | :---: | :--- | :---: |
| **Profile 1** | `0` | **VTOL Profile 0: 비행기** | 비행기 주 비행용 PID + 비행기 세팅 편집 | **Profile 1 (`index 0`) 유지** |
| **Profile 2** | `1` | **VTOL Profile 0: 비행기** | 비행기 세팅 조회/편집 | **Profile 1 (`index 0`)로 강제 전환** |
| **Profile 3** | `2` | **VTOL Profile 0: 비행기** | **비행기 Wing Rescue 파라미터 튜닝용** (기체는 비행기 유지) | **Profile 1 (`index 0`)로 강제 전환** |
| **Profile 4, 5, 6** | `3, 4, 5` | **VTOL Profile 1: 트리콥터** | 트리콥터 주 비행용 PID(4번) + 트리콥터 세팅 조회/편집 | **Profile 4 (`index 3`)로 강제 고정** |

- **전환 트리거**: 별도의 전환 모드를 새로 만들지 않고 기존 프로파일 전환 경로인 `changePidProfile(uint8_t pidProfileIndex)` 하나로 통합합니다. (`PID_PROFILE_COUNT = 6`)
  - 디스암 중: 조종기 스틱 단축키(`THR_LO + YAW_LO + ...`, Profile 4 진입 단축키 추가), 조종기 AUX 스위치(`Adjustments` 탭의 `PID Profile` — `switchPositions = 6`이므로 2단 스위치 1000/2000만 써도 1000=`Profile 1(비행기)`, 2000=`Profile 6→4(트리콥터)` 즉시 전환), 컨피규레이터 `PID Tuning` 탭의 프로파일 1~6 선택, CLI `profile 0..5` 모두 동작.
  - 아밍 시(`tryArm()`) 및 아밍 중(`ARMING_FLAG(ARMED)`) 프로파일 변경 시: `{1, 2, 3}` 그룹은 무조건 **PID Profile 1 (`0`)** 로, `{4, 5, 6}` 그룹은 무조건 **PID Profile 4 (`3`)** 로 정규화하여 잘못된 PID(특히 레스큐 튜닝용 Profile 3)로 비행하는 사고를 원천 차단합니다.

#### 2) 2개로 독립 분리되는 데이터 vs 공통 공유 데이터 (INAV `mixer_profile` 패턴 적용)
기존 코드 전체의 호출부를 대량 수정하지 않도록, PG 배열(크기 2: `[0]=트리콥터`, `[1]=비행기`)로 선언하고 기존 접근 매크로가 현재 활성 VTOL 프로파일(`0` 또는 `1`)을 가리키도록 설계합니다.

- **독립 저장 항목 (각 2세트 보유: `[0] Tricopter`, `[1] Airplane`)**
  1. **기체 타입 및 믹서 설정 (`mixerConfigs[2]`)**:
     - `mixerMode` (기본값: `[0] = MIXER_TRI` 또는 `MIXER_CUSTOM_TRI`, `[1] = MIXER_AIRPLANE` 또는 `MIXER_CUSTOM_AIRPLANE`)
     - `yaw_motors_reversed`, `mixer_type` 등 `mixerConfig_t` 필드
  2. **커스텀 모터 믹서 (`customMotorMixers[2][MAX_SUPPORTED_MOTORS]`)**:
     - `[0]` 트리콥터 `mmix` (3모터: 후방 M1/M3 + 전방 좌/우 틸트 모터, 기본 `mixerTricopter` 또는 사용자 `mmix`)
     - `[1]` 차동추력 비행기 `mmix` (전방 2모터 추진 + Yaw 차동추력 할당, 3번 꼬리 모터는 제외/정지)
  3. **서보 개별 설정 (`servoParams[2][MAX_SUPPORTED_SERVOS]`)**:
     - 각 서보(`Servo 1 ~ 8`)의 `min`, `max`, `middle`, `rate`, `forwardFromChannel`, `reversedSources`
     - 덕분에 동일한 물리 서보 1, 2번(틸트 서보)이 **트리콥터 모드에서는 수직(90°) 중립값 + Yaw 가동 범위**를 갖고, **비행기 모드에서는 전방(0°) 고정 중립값**을 독립적으로 가집니다.
  4. **서보 믹서 규칙 (`customServoMixers[2][MAX_SERVO_RULES]`)**:
     - `[0]` 트리콥터 `smix` (Servo 1, 2가 Yaw만 담당)
     - `[1]` 비행기 `smix` (Servo 1, 2는 고정, Servo 3, 4 에일러론, Servo 5 엘리베이터 등 자유 구성)
  5. **PID 프로파일 (`pidProfiles[6]`)**:
     - 6개 프로파일로 구성하여 `Profile 1` = 비행기 주 비행 전용 (`1,2,3 → 비행기`), `Profile 3` = 비행기 레스큐 게인 전용, `Profile 4` = 트리콥터 주 비행 전용 (`4,5,6 → 트리콥터`)으로 역할 고정.
  6. **GPS 레스큐 설정 (`gpsRescueConfigs[2]`)**:
     - 별도 `wing_rescue` 이름을 만들면 공식 컨피규레이터 호환이 깨지므로, 공식 `PG_GPS_RESCUE` 구조체를 2세트(`[0]=비행기`, `[1]=트리콥터`)로 분리하여 공식 컨피규레이터 Failsafe 탭과 CLI `gps_rescue_*` 명령을 100% 그대로 사용하면서 모드별 속도/하강거리/스로틀을 독립 저장합니다.

- **공통 공유 항목 (1세트 공유 — `MASTER_VALUE` / `HARDWARE_VALUE`)**
  - 핀 리소스(`resource MOTOR 1~3`, `resource SERVO 1~8`), ESC 프로토콜(`DSHOT300` 등), 시리얼 포트(`serial`), 수신기(`rx`), 모드 스위치(`aux`), Adjustments(`adjrange`), 레이트 프로파일(`rateprofile`), OSD 레이아웃, 센서/보드 정렬 등 나머지 모든 파라미터.

---

### 3.2 트리콥터 2서보 Yaw 및 비행기 차동추력 모터/서보 구성

| 물리 출력 핀 | 컨피규레이터 표시 | CLI 인덱스 | **트리콥터 모드 (Profile 1)** | **차동추력 비행기 모드 (Profile 2 / 3)** |
| :---: | :---: | :---: | :--- | :--- |
| `MOTOR 1` | Motor 1 | `mmix 0` | 추력 + Roll/Pitch 제어 | 전방 추진 + Yaw 차동추력 |
| `MOTOR 2` | Motor 2 | `mmix 1` | 추력 + Roll/Pitch 제어 | 전방 추진 + Yaw 차동추력 |
| `MOTOR 3` | Motor 3 | `mmix 2` | 꼬리 리프트 (추력 + Pitch 제어) | **완전 정지 (`disarmMotorOutput` 고정)** |
| `SERVO 1` | Servo 1 | `servo 0` | **틸트 서보 1**: 수직 중립 + **Yaw 제어** | **틸트 서보 1**: 전방 90° 기울여 고정 (`middle` 고정) |
| `SERVO 2` | Servo 2 | `servo 1` | **틸트 서보 2**: 수직 중립 + **Yaw 제어** (반대 방향) | **틸트 서보 2**: 전방 90° 기울여 고정 (`middle` 고정) |
| `SERVO 3` | Servo 3 | `servo 2` | 중립 유지 (`middle`) | **에일러론 1** (Roll) |
| `SERVO 4` | Servo 4 | `servo 3` | 중립 유지 (`middle`) | **에일러론 2** (Roll) |
| `SERVO 5` | Servo 5 | `servo 4` | 중립 유지 (`middle`) | **엘리베이터 1** (Pitch) |
| `SERVO 6~8` | Servo 6~8 | `servo 5~7` | 중립 유지 (`middle`) | 추가 엘리베이터 / 러더 / 플랩 등 최대 6서보 확장 가능 |

- **모터 순서 주의사항 반영**:
  - 공식 Betaflight 기본 `mixerTricopter`는 `[0]=REAR, [1]=RIGHT, [2]=LEFT` 순서를 사용하지만, INAV Y3 VTOL이나 일반 배선에서는 `[0]=전방R, [1]=전방L, [2]=꼬리(REAR)` 순서로 배선하여 비행기 모드(모터 1, 2번 사용, 3번 정지)와 맞추는 것이 훨씬 편리합니다.
  - 이를 위해:
    1) `CUSTOM_TRI` + `mmix`로 `M1=전방R, M2=전방L, M3=꼬리`를 구성하거나,
    2) 아예 본 커스텀 펌웨어의 기본 `MIXER_TRI` 테이블 자체를 Y3 VTOL 표준(`M1=전방R, M2=전방L, M3=꼬리`) 또는 기존 모터 리오더링과 호환되게 맞추고, 기본 `MIXER_AIRPLANE` 역시 차동추력 2모터(`M1=좌/우 Yaw 포함, M2=우/좌 Yaw 포함, M3=정지`) 기본값을 내장하면 공식 컨피규레이터에서 기체만 골라도 기본 세팅이 즉시 잡힙니다. (4절 확인 사항 참조)
- **트리콥터 서보 출력 개선 (`servos.c`)**:
  - `servoMixerTri` 기본 규칙을 `Servo 1 (index 0)` + `Servo 2 (index 1)` 2개 모두 `INPUT_STABILIZED_YAW`를 받도록 확장하고(방향은 컨피규레이터 Servos 탭의 Rate 부호 `+100%` / `-100%`로 간편 반전), `MIXER_TRI`에서도 `customServoMixers` 오버라이드를 허용합니다.
  - `writeServos()`에서 트리콥터 모드일 때도 `servo[0..7]`을 물리 `SERVO 1..8` 핀에 1:1 순서로 출력하며, 디스암 시 `tri_unarmed_servo == 0`이면 틸트 서보(`0, 1`) 신호 차단 로직도 동일하게 유지합니다.

---

### 3.3 CLI 동작 및 `diff` / `dump` 호환성 해결 방법

사용자가 가장 까다로울 것으로 지목한 **"CLI에서도 독립 항목은 2개로 나뉘어 보이고, 공통 항목은 동일한 파라미터를 사용"** 하는 요구사항은 Betaflight CLI의 `profile` 섹션 구조를 확장하여 다음과 같이 깔끔하게 해결합니다.

1. **실시간 CLI 조회/수정**:
   - 공통 파라미터(`set serialrx_provider`, `resource`, `aux`, `adjrange`, `feature` 등)는 현재 어떤 프로파일에 있든 동일한 `MASTER` 메모리를 읽고 씁니다.
   - `profile 0` (트리콥터) 상태일 때 `mixer`, `mmix`, `servo`, `smix`, `get yaw_motors_reversed` 등을 치면 **트리콥터 설정**이 조회·수정됩니다.
   - `profile 1` (비행기) 상태일 때 `mixer`, `mmix`, `servo`, `smix`, `get yaw_motors_reversed` 등을 치면 **비행기 설정**이 조회·수정됩니다.
2. **`diff` / `dump` 및 `diff all` / `dump all` 백업·복원 완벽 호환**:
   - `cli.c`의 `settings.h`에서 `clivalue_t.type` 비트필드를 `uint8_t` → `uint16_t`로 넓혀 `MIXER_PROFILE_VALUE` 섹션 플래그를 추가하거나 PG 오프셋을 VTOL 프로파일 인덱스(`0` 또는 `1`)로 분기합니다.
   - `diff all` / `dump all` 실행 시:
     - 상단 `# master` 섹션에는 공통 설정(`resource`, `feature`, `serial`, `aux`, `adjrange`, 공통 `set` 등)만 1회 출력됩니다.
     - `# profile 0` 섹션 진입 시 `profile 0` 명령 바로 아래에 **트리콥터의 `mixer`, `mmix`, `servo`, `smix` 및 트리콥터 PID 설정**이 출력됩니다.
     - `# profile 1` 섹션 진입 시 `profile 1` 명령 바로 아래에 **비행기의 `mixer`, `mmix`, `servo`, `smix` 및 비행기 PID 설정**이 출력됩니다.
     - `# profile 2` 섹션에는 고정익 레스큐 튜닝용 PID 값들이 출력됩니다.
   - 따라서 출력된 `diff all` 텍스트를 공식 컨피규레이터 CLI 탭에 그대로 붙여넣고 `save`하면 **표준 베타플라이트 명령어만으로 두 기체의 믹서·모터·서보·PID가 한 번에 100% 복원**됩니다.

---

### 3.4 전이(Transition) 1차 구현: 즉시 변환 + 서보 딜레이/슬루레이트

`todolist.txt` 4항 및 참고사항("지금은 즉시변환 + 서보딜레이 정도만 간단하게 구현", "3번 모터 즉시 정지, 1·2번 모터 서보 전환")에 맞춰 과도한 복잡성 없이 직관적이고 안전한 CLI 파라미터를 추가합니다.

- **동작 흐름 (`changePidProfile()` 내에서 VTOL 모드가 `0 ↔ 1`로 바뀔 때)**:
  1. **모터/PID 즉시 전환**:
     - 새 모드의 모터 믹서와 PID 프로파일을 즉시 활성화하고, 전환 순간 자세 튐 방지를 위해 `pidResetIterm()`으로 누적 I-term을 초기화합니다.
     - 트리콥터 → 비행기 전환 시 **3번 꼬리 모터는 즉시 정지(`disarmMotorOutput`)** 합니다.
  2. **틸트 서보(`Servo 1, 2`) 딜레이 및 이동 속도 제어 (`servos.c`)**:
     - 전환 직전의 `servo[0]`, `servo[1]` 실제 출력 PWM 값을 캡처한 뒤:
       - `vtol_trans_delay_ms` (기본값 `0`, 범위 `0~2000` ms): 모드 전환 후 틸트 서보가 움직이기 시작할 때까지의 대기 시간(딜레이)
       - `vtol_tilt_time_ms` (기본값 `0`, 범위 `0~3000` ms): 이전 각도에서 새 모드 목표 각도까지 선형 보간(Slew)으로 부드럽게 이동하는 시간 (`0`이면 즉시 이동)
     - 필요 시 `MC → FW`와 `FW → MC` 시간을 각각 분리(`vtol_mc2fw_delay_ms`, `vtol_fw2mc_delay_ms`, `vtol_mc2fw_tilt_ms`, `vtol_fw2mc_tilt_ms`)하여 CLI `set vtol_*`으로 현장에서 즉시 튜닝할 수 있게 구성합니다.

---

### 3.5 듀얼 GPS 레스큐 분리 및 고정익 경유 비행 코드 제거

1. **파일 분리 구조 (`src/main/flight/`)**:
   - `gps_rescue_mc.c`: `master`(`origin/4.5-maintenance`)의 공식 멀티콥터 GPS 레스큐 이식 (내부 심볼 `gpsRescueMc*` 네임스페이스화).
   - `gps_rescue_fw.c`: `autopilot`의 고정익 GPS 레스큐 기반 경량화 (내부 심볼 `gpsRescueFw*` 네임스페이스화).
   - `gps_rescue.c` / `gps_rescue.h`: 현재 활성 VTOL 프로파일에 따라 트리콥터일 때는 `gpsRescueMc*`, 비행기일 때는 `gpsRescueFw*`로 라우팅하는 통합 디스패처.
2. **모드 변환 시 레스큐 초기화**:
   - 비행 중(또는 레스큐 작동 중) VTOL 모드가 전환되면, 기존 모드의 레스큐를 즉시 `Stop()` 및 상태 리셋하고 `gpsRescueAngle`을 초기화합니다.
   - 만약 `GPS_RESCUE_MODE` 스위치가 켜진 채로 모드가 전환되면, 새로 진입한 모드의 레스큐가 **`RESCUE_IDLE → RESCUE_INITIALIZE` 초기화 단계부터 즉시 새로 시작**됩니다.
3. **비행기 레스큐 경유 비행(Waypoint & 이륙방향 A포인트 경유) 완전 삭제**:
   - **Waypoint 미션 삭제**: `mission.c`, `mission.h`, `pg/mission.c`, `pg/mission.h`, CLI `wp` 명령, `RESCUE_MISSION_FLY_WP` 단계, AUX `1400~1600` 미션 분기, OSD `WP1>500m` 경고를 모두 깔끔하게 제거합니다.
   - **이륙 벡터 A포인트 경유 삭제**: 수직 이륙하는 VTOL 특성상 활주로 이륙 벡터 캡처(`descentAlt` 짝수 모드 `takeoffVectorCaptured` → 이륙 방향 `rescuePointA` 선행 경유)는 불필요하고 위험하므로 삭제하고, **`FLY_HOME` 단계에서는 항상 홈포인트(`GPS_home`)로 곧장 직행**하도록 단일화합니다.
   - **홈 근처 A-B 셔틀 왕복 유지**: 홈포인트 반경 `descentDistanceM`에 도달했을 때 홈 인근에서 A-B 포인트를 생성해 고도를 처리하는 **홈 근처 AB 셔틀 왕복 비행(`RESCUE_SHUTTLE` → `RESCUE_SHUTTLE_DESCENT` → `RESCUE_DESCENT` → `RESCUE_LANDING`)** 은 그대로 유지합니다.
4. **OSD 비행기 기준 통일**:
   - 기존 `autopilot`의 `osd_elements.c` 인터페이스를 그대로 유지합니다. 비행기 모드에서는 기존 고정익 레스큐 정보(타겟 거리/방향/고도/셔틀 횟수/페이즈)가 그대로 표시되며, 트리콥터 모드에서는 멀티콥터 레스큐의 기본값(홈 거리/방향/목표 고도/페이즈 매핑)을 반환하도록 연결합니다.

---

## 4. 단계별 작업 계획 (Work Breakdown)

1. **Step 1 — 프로젝트 기반 구축 (`autopilot` 복제 및 F405 빌드 검증)**
   - `/home/betaflight/y3vtol` 워크스페이스 내에 펌웨어 소스 트리 구성(`autopilot` 기반 복사, 불필요한 대용량 `.bbl` 로그 및 미사용 문서 제외) 및 F405 타겟 클린 빌드 확인.
   - `msp_protocol.h`의 `API_VERSION_MINOR`를 `46`으로 복원하고 `msp_box.c` 박스 테이블을 고정하여 공식 컨피규레이터 연결 호환성 확보.

2. **Step 2 — Waypoint(`mission`) 제거 및 고정익/멀티콥터 GPS 레스큐 분리**
   - `mission.c/h`, `pg/mission.c/h` 및 CLI/OSD 내 Waypoint 관련 코드 제거.
   - 고정익 레스큐를 `gps_rescue_fw.c`로 분리하고 이륙 벡터 경유(`takeoffVectorCaptured`) 코드를 삭제하여 홈 직행 + 홈 근처 AB 셔틀만 유지.
   - `origin/4.5-maintenance`의 멀티콥터 레스큐를 `gps_rescue_mc.c`로 추가하고, `gps_rescue.c` 디스패처에서 모드별 실행 및 모드 전환 시 `RESCUE_INITIALIZE` 재시작 로직 구현.

3. **Step 3 — PID 프로파일 연동 듀얼 믹서/모터/서보 프로파일 구현**
   - `vtol_profile` 모듈(또는 `mixer_profile`) 추가: `mixerConfigs[2]`, `customMotorMixers[2]`, `servoParams[2]`, `customServoMixers[2]` 2세트 PG 등록.
   - `changePidProfile()` 및 `tryArm()` 연동:
     - 디스암 시 `{1,4,5,6} → Tricopter(0)`, `{2,3} → Airplane(1)` 매핑.
     - 아밍 시 및 비행 중 `{1,4,5,6} → PID Profile 1 강제`, `{2,3} → PID Profile 2 강제`.
   - `MSP_MIXER_CONFIG`가 현재 활성 프로파일의 실제 `mixerMode`를 반환하도록 복원.

4. **Step 4 — Y3 하드웨어 출력 매핑(3모터 + 2틸트 서보 Yaw + 비행기 서보) 및 전이 딜레이 구현**
   - 부팅 시 `motorDevInit()` 3모터 고정 초기화 + 비행기 모드 시 3번 모터 `disarmMotorOutput` 즉시 정지 보장.
   - 트리콥터 모드 `Servo 1, 2` 듀얼 Yaw 기본 믹서 및 `Servo 1~8` 1:1 물리 핀 출력 통일.
   - 모드 전환 시 `pidResetIterm()` 및 CLI 전이 옵션(`vtol_mc2fw_delay_ms`, `vtol_fw2mc_delay_ms`, `vtol_mc2fw_tilt_ms`, `vtol_fw2mc_tilt_ms`) 서보 딜레이/슬루레이트 구현.

5. **Step 5 — CLI `profile` 연동 및 `diff all` / `dump all` 완벽 지원**
   - `cli.c`에서 현재 선택된 프로파일(`profile 0` vs `profile 1`)에 따라 해당 기체의 `mixer`, `mmix`, `servo`, `smix`가 조회/편집/출력되도록 구현.
   - `diff all` / `dump all` 백업 및 붙여넣기 복원 검증.

6. **Step 6 — F405 펌웨어 빌드 및 시나리오별 정합성 검증**
   - F405 타겟 빌드(`.hex` 생성), 플래시/RAM/EEPROM 용량 검증, 아밍 강제 프로파일 전환·모터3 정지·서보 딜레이·듀얼 레스큐 전환 코드 레벨 전수 검증.

---

## 5. 확정된 사용자 설계 결정 사항

1. **PID 프로파일 매핑**: **PID Profile 1, 2, 3 = 비행기** (아밍/비행 시 Profile 1 강제, 디스암 시 Profile 3에서 Wing Rescue 게인 튜닝), **PID Profile 4, 5, 6 = 트리콥터** (아밍/비행 시 Profile 4 강제).
2. **모터 1·2·3 물리 순서**: **`M1 = 전방 우측`, `M2 = 전방 좌측`, `M3 = 후방 꼬리 모터`** 를 기본 `MIXER_TRI` 및 차동추력 `MIXER_AIRPLANE` 테이블에 내장 (비행기 모드 전환 시 `M3` 즉시 완전 정지).
3. **고정익 레스큐 단순화**: Waypoint 미션(`mission`), 이륙 벡터 A포인트 경유(`takeoffVectorCaptured`), 단독 무한 셔틀(`AUX < 1400`, `SHUTTLE_INFINITE`)을 **모두 제거**하고, **홈포인트 직행(`FLY_HOME`) → 홈 근처 AB 셔틀 왕복(`SHUTTLE` / `SHUTTLE_DESCENT`) → 하강 및 착륙**만 유지.
4. **GPS 레스큐 파라미터 분리**: 공식 컨피규레이터 호환을 위해 `wing_rescue` 별도 파라미터 대신 **공식 `gps_rescue_*` (`PG_GPS_RESCUE`)를 비행기/트리콥터 2세트로 내부 분리**하여 컨피규레이터 Failsafe 탭에서 모드별로 그대로 세팅 가능하게 구현.
