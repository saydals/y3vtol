# Y3 VTOL 커스텀 베타플라이트 펌웨어 사전 조사 및 구현 계획서 (`process.md`)

---

## 

---

---

## 3. 세부 아키텍처 및 구현 방법

### 3.1 PID 프로파일 연동 듀얼 믹서 프로파일 (핵심 설계)

#### 1) PID 프로파일 ↔ 기체 모드 매핑 규칙 (최종 확정)

| 선택된 PID 프로파일 (1-기준) | 내부 인덱스 (0-기준) | 매핑되는 VTOL 기체 프로파일  | 비고 (디스암 / 컨피규레이터 상태)                           | **아밍(Arming) 및 비행 중 강제 적용 PID** |
|:----------------------------:|:--------------------:|:----------------------------:|:----------------------------------------------------------- |:-----------------------------------------:|
| **Profile 1**                | `0`                  | **VTOL Profile 0: 비행기**   | 비행기 주 비행용 PID + 비행기 세팅 편집                     | **Profile 1 (`index 0`) 유지**            |
| **Profile 2**                | `1`                  | **VTOL Profile 0: 비행기**   | 비행기 세팅 조회/편집                                       | **Profile 1 (`index 0`)로 강제 전환**     |
| **Profile 3**                | `2`                  | **VTOL Profile 0: 비행기**   | **비행기 Wing Rescue 파라미터 튜닝용** (기체는 비행기 유지) | **Profile 1 (`index 0`)로 강제 전환**     |
| **Profile 4, 5, 6**          | `3, 4, 5`            | **VTOL Profile 1: 트리콥터** | 트리콥터 주 비행용 PID(4번) + 트리콥터 세팅 조회/편집       | **Profile 4 (`index 3`)로 강제 고정**     |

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
