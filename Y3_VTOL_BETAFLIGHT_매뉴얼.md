# Y3 VTOL 커스텀 베타플라이트(Betaflight 4.5.4) FC 세팅 완벽 매뉴얼

> **기반 펌웨어**: Betaflight 4.5.4 커스텀 (`obj/betaflight_4.5.4_STM32F405_FLYINGRC_F4WING.hex`)  
> **호환 컨피규레이터**: **공식 Betaflight Configurator** (MSP API `1.46`)  
> **대상 기체**: Y3 틸트로터 VTOL (전방 틸트 모터 2개 + 후방 꼬리 모터 1개 / 틸트 서보 2개 + 에일러론 2개 + 엘리베이터 1개 + 선택 러더/플랩)

---

## 목차

1. [Y3 VTOL 커스텀 베타플라이트 작동 원리](#01-y3-vtol-커스텀-베타플라이트-작동-원리)
2. [하드웨어 조건, 배선 및 출력(Motor / Servo) 매핑](#02-하드웨어-조건-배선-및-출력motor--servo-매핑)
3. [STEP 0 · 펌웨어 플래싱 및 기본 초기화](#03-step-0--펌웨어-플래싱-및-기본-초기화)
4. [STEP 1 · Profile 1 (고정익 · 차동추력 비행기) 세팅](#04-step-1--profile-1-고정익--차동추력-비행기-세팅)
5. [STEP 2 · Profile 4 (멀티콥터 · 트리콥터) 세팅](#05-step-2--profile-4-멀티콥터--트리콥터-세팅)
6. [STEP 3 · 조종기 전환 스위치(Adjustments) & Modes 탭 설정](#06-step-3--조종기-전환-스위치adjustments--modes-탭-설정)
7. [STEP 4 · 틸트 서보 기구적 세팅 (수직 90° ↔ 전방 0°)](#07-step-4--틸트-서보-기구적-세팅-수직-90--전방-0)
8. [STEP 5 · 전이(Transition) 딜레이 & 슬루레이트 튜닝](#08-step-5--전이transition-딜레이--슬루레이트-튜닝)
9. [STEP 6 · 듀얼 GPS Rescue (비행기 / 트리콥터) 및 Profile 3 튜닝](#09-step-6--듀얼-gps-rescue-비행기--트리콥터-및-profile-3-튜닝)
10. [STEP 7 · CLI 백업/복원 (`diff all` / `dump all`) 가이드](#10-step-7--cli-백업복원-diff-all--dump-all-가이드)
11. [벤치 테스트(무프롭), 첫 비행 순서 & 트러블슈팅](#11-벤치-테스트무프롭-첫-비행-순서--트러블슈팅)

---

## 01. Y3 VTOL 커스텀 베타플라이트 작동 원리

INAV의 `Dual Mixer Profile` 개념을 베타플라이트에 이식하여, **PID Profile 전환만으로 두 대의 기체 설정(기체 타입, 모터 믹서, 서보 믹서/범위/중립, PID, GPS 레스큐)을 하나의 FC 안에서 즉시 전환**합니다.

### 핵심 매핑 규칙 (필독!)

| 선택된 PID 프로파일 | CLI 인덱스 | 활성 기체 모드 | 디스암 / 컨피규레이터 역할 | **아밍 및 비행 중 강제 적용** |
| :---: | :---: | :--- | :--- | :---: |
| **Profile 1** | `profile 0` | **비행기 (Airplane)** | 비행기 주 비행용 PID + 믹서/서보/레스큐 편집 | **Profile 1 유지** |
| **Profile 2** | `profile 1` | **비행기 (Airplane)** | 비행기 세팅 조회/편집 (보조 슬롯) | **Profile 1로 강제 전환** |
| **Profile 3** | `profile 2` | **비행기 (Airplane)** | **고정익 Wing Rescue 게인 전용 튜닝 테이블** | **Profile 1로 강제 전환** |
| **Profile 4** | `profile 3` | **트리콥터 (Tricopter)** | 트리콥터 주 비행용 PID + 믹서/서보/레스큐 편집 | **Profile 4 유지** |
| **Profile 5, 6** | `profile 4, 5` | **트리콥터 (Tricopter)** | 트리콥터 세팅 조회/편집 (보조 슬롯) | **Profile 4로 강제 전환** |

> [!TIP]
> **공식 컨피규레이터 사용 팁 (리부트 불필요)**  
> `PID Tuning` 탭이나 조종기 단축키/AUX 스위치로 **Profile 1~3(비행기) ↔ Profile 4~6(트리콥터)** 을 전환한 뒤, `Setup` / `Motors` / `Servos` / `Failsafe` **탭 페이지를 이동하기만 하면** 컨피규레이터가 새 모드의 3D 모델·모터·서보·레스큐 설정을 자동으로 다시 읽어옵니다.

### 두 모드의 비행 특성 비교

| 비행 항목 | **비행기 모드 (`Profile 1~3`)** | **트리콥터 모드 (`Profile 4~6`)** |
| :--- | :--- | :--- |
| **기본 기체 믹서** | `MIXER_AIRPLANE` (차동추력) | `MIXER_TRI` (Y3 틸트로터) |
| **M1 · M2 (전방 틸트 모터)** | 전진 추진 + Yaw 차동추력 (`±0.3`) | 수직 양력 + Roll / Pitch 제어 |
| **M3 (후방 꼬리 모터)** | **즉시 완전 정지 (`disarmMotorOutput`)** | 수직 양력 + Pitch 제어 |
| **Servo 1 · Servo 2 (틸트 서보)** | **전방 0° 고정 (`middle` 값 유지)** | **수직 90° 중립 + Yaw 벡터 제어** |
| **Servo 3 · Servo 4 (에일러론)** | Roll 주 조종면 | 중립 유지 (`middle`) |
| **Servo 5 (엘리베이터)** | Pitch 주 조종면 | 중립 유지 (`middle`) |
| **Servo 6~8 (선택 확장)** | 러더/플랩 등 자유 할당 | 중립 유지 (`middle`) |
| **GPS Rescue 동작** | **고정익 레스큐** (홈 직행 → 홈 근처 A-B 셔틀 → 하강/착륙) | **멀티콥터 레스큐** (공식 BF 4.5 상승/회전/귀환/착륙) |

---

## 02. 하드웨어 조건, 배선 및 출력(Motor / Servo) 매핑

### 필수 하드웨어 체크포인트
1. **FC 용량**: STM32F405 이상 (1MB 플래시, 본 펌웨어는 `FLASH1` 50.7% 사용으로 여유 충분)
2. **서보 전원 (BEC)**: 틸트 서보 2개는 추력과 진동을 직접 버티므로 **별도 5V~6V 5A 이상 서보 전용 BEC**와 **디지털 메탈기어 서보**를 강력히 권장합니다.
3. **ESC 프로토콜**: `DSHOT300` 권장 (캘리브레이션 불필요, 타이머 충돌 시 ONESHOT/PWM 사용).
4. **GPS + 나침반**:
   - 고정익 모드만 쓸 때는 GPS만 있어도 귀환 가능하지만, **트리콥터 호버/레스큐를 쓰려면 외장 나침반(Compass) 장착 및 보정을 권장**합니다.
5. **프로펠러 회전 방향**:
   - 전방 2모터(`M1`, `M2`)는 반드시 **서로 반대 방향**으로 회전시켜 토크를 상쇄합니다. (INAV 공식 권장: 프로펠러 상단 날개가 동체 안쪽/후방으로 모이는 방향)

### 표준 출력 배선표 (3 Motors + 5~8 Servos)

```mermaid
flowchart LR
    subgraph FC["F405 Wing FC"]
        M1["MOTOR 1 (mmix 0)"]
        M2["MOTOR 2 (mmix 1)"]
        M3["MOTOR 3 (mmix 2)"]
        S1["SERVO 1 (servo 0)"]
        S2["SERVO 2 (servo 1)"]
        S3["SERVO 3 (servo 2)"]
        S4["SERVO 4 (servo 3)"]
        S5["SERVO 5 (servo 4)"]
        S6["SERVO 6~8 (servo 5~7)"]
    end
    M1 --> P1["전방 우측 틸트 모터 (FRONT_R)"]
    M2 --> P2["전방 좌측 틸트 모터 (FRONT_L)"]
    M3 --> P3["후방 꼬리 리프트 모터 (REAR)"]
    S1 --> P4["우측 틸트 서보 (Tilt R)"]
    S2 --> P5["좌측 틸트 서보 (Tilt L)"]
    S3 --> P6["에일러론 1 (Aileron L)"]
    S4 --> P7["에일러론 2 (Aileron R)"]
    S5 --> P8["엘리베이터 (Elevator)"]
    S6 --> P9["러더 / 플랩 등 (선택)"]
```

| FC 핀 | 컨피규레이터 | CLI 인덱스 | **비행기 모드 (`Profile 1`)** | **트리콥터 모드 (`Profile 4`)** |
| :---: | :---: | :---: | :--- | :--- |
| `MOTOR 1` | Motor 1 | `mmix 0` | 전방 우측 추진 + Yaw 차동추력 | 전방 우측 양력 (Roll/Pitch) |
| `MOTOR 2` | Motor 2 | `mmix 1` | 전방 좌측 추진 + Yaw 차동추력 | 전방 좌측 양력 (Roll/Pitch) |
| `MOTOR 3` | Motor 3 | `mmix 2` | **완전 정지** | 후방 꼬리 양력 (Pitch) |
| `SERVO 1` | Servo 1 | `servo 0` | 틸트 R — 전방 고정 (`middle`) | 틸트 R — 수직 + **Yaw 제어** |
| `SERVO 2` | Servo 2 | `servo 1` | 틸트 L — 전방 고정 (`middle`) | 틸트 L — 수직 + **Yaw 제어** |
| `SERVO 3` | Servo 3 | `servo 2` | 에일러론 1 (Roll) | 중립 유지 |
| `SERVO 4` | Servo 4 | `servo 3` | 에일러론 2 (Roll) | 중립 유지 |
| `SERVO 5` | Servo 5 | `servo 4` | 엘리베이터 (Pitch) | 중립 유지 |
| `SERVO 6` | Servo 6 | `servo 5` | 러더 (Yaw, 선택) | 중립 유지 |

> [!NOTE]
> **배선 순서 주의**: 순정 베타플라이트 트리콥터는 `M1=후방`이지만, **본 커스텀 펌웨어는 `M1=전방R, M2=전방L, M3=후방 꼬리` 순서가 기본값**으로 내장되어 있습니다. 또한 `SERVO 1~8` 물리 핀과 컨피규레이터 `Servo 1~8`(`servo 0~7`)이 **양쪽 모드 모두 1:1 동일 순서**로 출력됩니다.

---

## 03. STEP 0 · 펌웨어 플래싱 및 기본 초기화

1. 공식 Betaflight Configurator의 **Firmware Flasher** → **Load Firmware [Local]** 에서 아래 파일을 선택하고 플래싱합니다.
   - `obj/betaflight_4.5.4_STM32F405_FLYINGRC_F4WING.hex`
2. 이 펌웨어는 PG(설정) 구조체가 변경되었으므로, 최초 연결 후 CLI 탭에서 **반드시 1회 초기화**합니다.
   ```text
   defaults
   ```
3. 재부팅 후 **공통 설정(1세트 공유)** 을 먼저 완료합니다.
   - `Ports`: 수신기(ELRS/CRSF), GPS, VTX/OSD UART 설정
   - `Receiver`: 채널 맵, 수신기 프로토콜
   - `Configuration`: 보드 정렬, GPS 활성화, 가속도계 보정(`Setup` 탭)
   - `Motors`: ESC 프로토콜(`DSHOT300`), 모터 방향 확인
   - `CLI` 공통 서보/전이 기본값 입력:
   ```text
   # 디지털 서보 전용 (아날로그 서보가 1개라도 있으면 50으로 설정!)
   set servo_pwm_rate = 160
   set servo_lowpass_hz = 30

   # 디스암 상태에서도 틸트 서보(Servo 1,2)가 움직이게 하여 벤치 세팅 편의 확보
   set tri_unarmed_servo = ON

   # 아밍 준비 완료 시 고정익 조종면 흔들림 알림 (0=끔, 1~6=Hz)
   set ready_to_arm_wiggle_hz = 4

   # 전이(Transition) 서보 딜레이 / 이동 시간 (ms) — 0이면 즉시 변환
   set vtol_mc2fw_delay_ms = 0
   set vtol_mc2fw_tilt_ms  = 250
   set vtol_fw2mc_delay_ms = 0
   set vtol_fw2mc_tilt_ms  = 250

   save
   ```

> [!WARNING]
> **아날로그 서보 주의**: 저가 아날로그 서보(SG90 등)가 하나라도 포함되어 있다면 `set servo_pwm_rate = 50`을 사용하세요. `160` 이상에서는 과열·소손될 수 있습니다.

---

## 04. STEP 1 · Profile 1 (고정익 · 차동추력 비행기) 세팅

1. 컨피규레이터 **PID Tuning** 탭에서 **Profile 1**을 선택합니다. (또는 CLI에서 `profile 0`)
2. **Motors** 탭으로 이동하면 기체가 **Airplane**으로 표시됩니다.
3. CLI에서 비행기 모드의 모터/서보 믹서를 확인하거나 필요 시 미세 조정합니다.
   ```text
   profile 0
   mixer AIRPLANE

   # 기본 내장 차동추력 모터 믹서 (M1=전방R, M2=전방L, M3=완전 정지)
   mmix reset
   mmix 0  1.000  0.000  0.000 -0.300
   mmix 1  1.000  0.000  0.000  0.300

   # 기본 내장 비행기 서보 믹서
   # (Servo 1,2는 틸트 전방 고정용으로 믹싱 규칙 없음 -> middle 값으로 고정)
   smix reset
   smix 0 2 0  100 0 0 100 0    # Servo 3 (servo 2) = 에일러론 1 (Roll)
   smix 1 3 0  100 0 0 100 0    # Servo 4 (servo 3) = 에일러론 2 (Roll)
   smix 2 4 1  100 0 0 100 0    # Servo 5 (servo 4) = 엘리베이터 (Pitch)
   smix 3 5 2  100 0 0 100 0    # Servo 6 (servo 5) = 러더 (Yaw, 없으면 생략)

   save
   ```
   - 에일러론/엘리베이터 움직임 방향이 반대이면 **Servos** 탭에서 해당 서보의 **Rate** 부호를 `+100%` ↔ `-100%`로 바꾸거나 `smix`의 rate 부호를 반전합니다.
   - `Servo 1`, `Servo 2`의 `middle` 값은 **STEP 4**에서 전방 0° 수평 추진 각도에 맞게 설정합니다.

---

## 05. STEP 2 · Profile 4 (멀티콥터 · 트리콥터) 세팅

1. 컨피규레이터 **PID Tuning** 탭에서 **Profile 4**를 선택합니다. (또는 CLI에서 `profile 3`)
2. **Motors** 탭으로 이동하면 기체가 **Tricopter**로 바뀌어 표시됩니다.
3. CLI에서 트리콥터 모드의 모터/서보 믹서를 확인하거나 기체 암 길이 비율에 맞게 조정합니다.
   ```text
   profile 3
   mixer TRI

   # 기본 내장 Y3 트리콥터 모터 믹서 (M1=전방R, M2=전방L, M3=후방 꼬리)
   mmix reset
   mmix 0  1.000 -1.000 -0.667  0.000
   mmix 1  1.000  1.000 -0.667  0.000
   mmix 2  1.000  0.000  1.333  0.000

   # 기본 내장 트리콥터 2서보 Yaw 믹서 (Servo 1, Servo 2가 Yaw 전담)
   smix reset
   smix 0 0 2  100 0 0 100 0    # Servo 1 (servo 0) = 우측 틸트 서보 (Yaw)
   smix 1 1 2 -100 0 0 100 0    # Servo 2 (servo 1) = 좌측 틸트 서보 (Yaw)

   save
   ```
   - **`mmix` 부호 확인**: 우측 기울임(Roll Right) 시 `M2(좌)`가 빨라지고 `M1(우)`이 느려져야 합니다. 기수 숙임(Pitch Down) 시 `M3(후방)`가 빨라지고 `M1, M2(전방)`가 느려져야 합니다.
   - **틸트 서보 Yaw 방향 확인**: 우측 Yaw(시계 방향) 스틱을 밀 때 **기수가 오른쪽으로 돌도록** 좌/우 틸트 모터가 서로 반대 방향으로 기울어야 합니다. (반대라면 `Servos` 탭에서 해당 서보 Rate를 `-100%`로 반전)
   - `Servo 1`, `Servo 2`의 `middle` 값은 **STEP 4**에서 수직 90° 각도에 맞게 설정합니다.

---

## 06. STEP 3 · 조종기 전환 스위치(Adjustments) & Modes 탭 설정

### ① 프로파일(=기체 모드) 전환 방법 3가지
1. **조종기 스틱 단축키 (디스암 상태)**
   | 스틱 조합 (Throttle 최저 + Yaw 좌) | 전환되는 프로파일 |
   | :--- | :--- |
   | `ROLL 좌` | **Profile 1 (비행기)** |
   | `PITCH 상` | Profile 2 (비행기) |
   | `ROLL 우` | Profile 3 (비행기 Wing Rescue 튜닝) |
   | `PITCH 상/하 + ROLL 좌` | **Profile 4 (트리콥터)** |

2. **조종기 AUX 스위치 (비행 중 실시간 전환 — 추천!)**
   - `ADJUSTMENT_PID_PROFILE` (디스패치 번호 `31`, 6포지션)가 내장되어 있습니다.
   - CLI에서 원하는 AUX 채널(예: `AUX2`, 인덱스 `1`)에 매핑합니다.
   ```text
   # adjrange <슬롯> 0 <조건채널> <시작> <끝> <기능번호=31> <선택채널>
   # 아래 예시: AUX2(1) LOW(900~1500) -> Profile 1(비행기), HIGH(1500~2100) -> Profile 4(트리콥터)
   adjrange 0 0 1 900 2100 31 1
   save
   ```
   - 2단 스위치를 `1000`(LOW) ↔ `2000`(HIGH)으로 움직이면:
     - **LOW (`1000`)** → `Profile 1 (비행기)`
     - **HIGH (`2000`)** → `Profile 6` 선택 → 아밍/비행 시 자동으로 **`Profile 4 (트리콥터)`** 로 정규화됩니다!
   - 3단 스위치를 `1000` / `1500` / `2000`으로 쓰면 `1000`=비행기, `1500`=비행기(또는 트리콥터), `2000`=트리콥터로 전환됩니다. (정확한 경계: `900~1499` = Profile 1~3 **비행기**, `1500~2099` = Profile 4~6 **트리콥터**)

3. **공식 컨피규레이터 PID Tuning 탭 드롭다운**
   - 디스암 상태에서 `Profile 1`~`Profile 6`을 선택하고 다른 탭으로 이동하면 즉시 반영됩니다.

### ② Modes 탭 권장 설정 (공통 공유)
- `ARM`: 2단 스위치
- `ANGLE`: 트리콥터 첫 호버링 및 비행기 수평 복귀용 스위치
- `GPS RESCUE`: 비상 귀환 스위치 (현재 비행 중인 모드에 따라 고정익/멀티콥터 레스큐 자동 선택)
- `PASSTHRU`: 비행기 모드에서 PID 없이 직접 조종 테스트용 (트리콥터 모드에서는 무시됨)
- `SERVO TRIM` (구 HEADFREE): 비행기 조종면 중립 실시간 트림용

---

## 07. STEP 4 · 틸트 서보 기구적 세팅 (수직 90° ↔ 전방 0°)

`Servo 1`(우측 틸트)과 `Servo 2`(좌측 틸트)는 **비행기 모드(`Profile 1`)와 트리콥터 모드(`Profile 4`)가 서로 독립된 `min / middle / max` 값**을 가집니다.

1. **모터 전원 차단 또는 프로펠러 완전 제거** 후 FC와 서보 BEC에만 전원을 인가합니다.
2. **비행기 모드 (`Profile 1`) → Servos 탭**
   - Live mode를 켜고 `Servo 1`, `Servo 2`의 **`middle`** 값을 조정하여 전방 모터 샤프트가 **정면 수평(0°)** 을 정확히 바라보도록 맞춥니다.
   - `min` / `max`는 서보가 기구적으로 간섭하지 않도록 적당히 좁히거나 `middle` 부근으로 설정해 둡니다. → **Save**
3. **트리콥터 모드 (`Profile 4`) → Servos 탭**
   - Live mode를 켜고 `Servo 1`, `Servo 2`의 **`middle`** 값을 조정하여 전방 모터 샤프트가 **수직 상방(90°)** 을 정확히 바라보도록 맞춥니다.
   - `min` / `max`를 Yaw 틸팅 시 모터/배선이 프레임에 닿지 않는 범위(보통 `middle ± 250~350`)로 제한합니다. → **Save**
4. **전환 반복 테스트**:
   - 조종기 전환 스위치를 여러 번 오가며 틸트 서보가 **정면 0° ↔ 수직 90°** 에 정확히 멈추고, 떨림(바인딩)이 없는지 확인합니다.

---

## 08. STEP 5 · 전이(Transition) 딜레이 & 슬루레이트 튜닝

현재 버전은 **즉시 전환 + 틸트 서보 딜레이/슬루레이트** 방식을 사용합니다. (전환 즉시 M3 꼬리 모터는 정지하고 PID I-term이 리셋됩니다.)

| CLI 파라미터 | 범위 | 기본값 | 설명 |
| :--- | :---: | :---: | :--- |
| `vtol_mc2fw_delay_ms` | 0 ~ 2000 ms | `0` | 트리콥터 → 비행기 전환 후 틸트 서보가 움직이기 전 대기 시간 |
| `vtol_mc2fw_tilt_ms` | 0 ~ 3000 ms | `250` | 트리콥터 → 비행기 전환 시 90° → 0°로 이동하는 선형 보간 시간 |
| `vtol_fw2mc_delay_ms` | 0 ~ 2000 ms | `0` | 비행기 → 트리콥터 전환 후 틸트 서보가 움직이기 전 대기 시간 |
| `vtol_fw2mc_tilt_ms` | 0 ~ 3000 ms | `250` | 비행기 → 트리콥터 전환 시 0° → 90°로 이동하는 선형 보간 시간 |

- `tilt_ms = 0`이고 `delay_ms = 0`이면 전환 즉시 목표 각도로 이동합니다.
- 권장 초기값: `mc2fw_tilt_ms = 200~400` (기수 급락 방지 및 빠른 전진 가속), `fw2mc_tilt_ms = 200~300` (급정지 시 모터 부하 완화).

---

## 09. STEP 6 · 듀얼 GPS Rescue (비행기 / 트리콥터) 및 Profile 3 튜닝

`gps_rescue_*` 설정은 **비행기 모드(`Profile 1~3`)와 트리콥터 모드(`Profile 4~6`)가 서로 독립적으로 저장**됩니다.

### ① Failsafe 탭에서 모드별 독립 세팅
- **Profile 1(비행기) 선택 → Failsafe 탭**:
  - `ground_speed`: 순항 속도 (예: `1500` cm/s = 15 m/s)
  - `descent_dist`: 홈 근처 A-B 셔틀 진입 반경 (예: `100` m)
  - `throttle_hover`: 비행기 순항 스로틀 (예: `1350`)
  - `return_alt`: 비행기 귀환 고도 (예: `50` m)
- **Profile 4(트리콥터) 선택 → Failsafe 탭**:
  - `ground_speed`: 트리콥터 귀환 속도 (예: `750` cm/s = 7.5 m/s)
  - `descent_dist`: 하강 시작 거리 (예: `20` m)
  - `throttle_hover`: 트리콥터 호버링 스로틀 (예: `1275`)
  - `return_alt`: 트리콥터 귀환 고도 (예: `30` m)

### ② 고정익 Wing Rescue 동작 (단순화 버전)
- 본 펌웨어는 **Waypoint 미션, 이륙 방향 A포인트 경유, 단독 무한 셔틀을 모두 제거**했습니다.
- 발동 시 동작:
  1. 목표 고도 확보 (`ATTAIN_ALT`)
  2. **홈포인트로 곧장 직행 (`FLY_HOME`)**
  3. 홈 반경 `descent_dist` 도달 시 현재 지점을 A로 하여 홈 방향 B포인트 생성 → **홈 근처 A-B 셔틀 왕복 (`SHUTTLE` → `SHUTTLE_DESCENT`)** (`ShuttleCount = 0`이면 즉시 하강)
  4. 최종 하강(`DESCENT`) 및 착륙(`LANDING`) → 충격 감지 시 자동 디스암
- 모드 전환 시 `GPS_RESCUE_MODE`가 켜져 있다면 **새 모드의 `INITIALIZE` 단계부터 즉시 재시작**됩니다.

### ③ 고정익 Wing Rescue 전용 게인 (`Profile 3` PID 테이블)
**Profile 3**을 선택하고 `PID Tuning` 탭에서 고정익 레스큐 세부 게인을 설정합니다. (아밍 시 자동으로 Profile 1로 전환되므로 안전합니다.)

| 축 | P | I | D (D Max) | d_min | F (Feedforward) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **ROLL** | BankGain (`30`) | BankPitchGain (`30`) | BankYawGain (`30`) | ShuttleCount (`1`) | ShuttleDistance (`80` m) |
| **PITCH** | AscendPitch (`100`) | MidPitch (`100`) | LandingPitch (`100`) | LandingSpeed (`4` m/s) | AltHoldGain (`25`) |
| **YAW** | S-BankGain (`15`) | SBankPitchGain (`15`) | DescentAlt (`30` m) | LandingAlt (`2` m) | HeadingYawGain (`30`) |

> 피치 값 공식: `실제 피치각 = 100 - 입력값` (`100` = 수평 0°, `110` = 기수 상향 -10°, `90` = 기수 하향 +10°)

---

## 10. STEP 7 · CLI 백업/복원 (`diff all` / `dump all`) 가이드

CLI 탭에서 `diff all` 또는 `dump all`을 실행하면 다음과 같이 깔끔하게 분리 출력됩니다.
- `# master` 섹션: 공통 하드웨어/통신/스위치/`vtol_*` 설정 (1회 출력)
- `profile 0` 섹션: **비행기 모드**의 `mixer`, `mmix`, `servo`, `smix`, `gps_rescue_*`, PID
- `profile 2` 섹션: **고정익 Wing Rescue 게인** (`Profile 3`)
- `profile 3` 섹션: **트리콥터 모드**의 `mixer`, `mmix`, `servo`, `smix`, `gps_rescue_*`, PID

백업 텍스트를 CLI 탭에 그대로 붙여넣고 `save` 하면 **표준 베타플라이트 명령어만으로 두 기체 설정이 한 번에 복원**됩니다.

---

## 11. 벤치 테스트(무프롭), 첫 비행 순서 & 트러블슈팅

### 무프롭 벤치 테스트 체크리스트
1. **프로펠러를 반드시 제거**하고 테스트합니다.
2. 트리콥터 모드(`Profile 4`):
   - `Motors` 탭 테스트: M1(전방R), M2(전방L), M3(후방) 위치 및 회전 방향 일치 확인
   - 아밍 후 기체를 손으로 기울여 Roll/Pitch 보정 방향 및 Yaw 스틱 시 **Servo 1, 2 틸트 방향** 확인
3. 비행기 모드(`Profile 1`):
   - 스로틀 상승 시 **M1, M2만 회전하고 M3가 완전히 정지**하는지 확인
   - **Servo 1, 2가 정면 0°에 고정**되고 움직이지 않는지 확인
   - Roll/Pitch 스틱 및 기체 기울임 시 에일러론/엘리베이터 보정 방향 확인
4. 전환 테스트:
   - 아밍 상태에서 스위치로 `Profile 4 ↔ Profile 1` 전환 시 **M3 즉시 정지/재기동** 및 틸트 서보 `mc2fw` / `fw2mc` 딜레이·이동 시간 정상 동작 확인

### 권장 첫 비행 순서
1. **트리콥터 모드 단독 비행 (`Profile 4`)**: 수직 이착륙·호버링 안정성 및 Yaw 틸트 응답(PID) 확인
2. **비행기 모드 단독 비행 (`Profile 1`)**: 손투척 또는 활주로 이륙 후 에일러론/엘리베이터 트림 및 차동추력 Yaw 확인
3. **고도 확보 후 첫 공중 전이**: 충분한 고도(30m+)에서 정풍을 향해 수직 호버 → 스로틀 70% 이상 확보하며 비행기 모드(`Profile 1`) 전환
4. **역전이 테스트**: 비행기 순항 중 감속 후 트리콥터 모드(`Profile 4`) 전환 → 수직 호버링 복귀 확인

### 자주 묻는 트러블슈팅

| 증상 | 원인 및 해결 방법 |
| :--- | :--- |
| **컨피규레이터가 기체를 계속 이전 모드로 표시함** | 프로파일 전환 후 다른 탭(`Setup`/`Motors`/`Servos`)으로 **페이지 이동**하면 새 모드로 갱신됩니다. |
| **비행기 모드로 전환했는데 M3 모터가 돈다** | `profile 0`의 `mmix`에 3번 모터(`mmix 2`)가 등록되어 있는지 확인하고 `mmix reset` 후 M1/M2만 남기세요. |
| **트리콥터 전환 시 Yaw가 반대 방향으로 회전한다** | `profile 3` → `Servos` 탭에서 `Servo 1`, `Servo 2`의 Rate 부호를 반전(`+100%` ↔ `-100%`)하세요. |
| **디스암 상태에서 틸트 서보가 반응하지 않는다** | CLI에서 `set tri_unarmed_servo = ON` 및 `save`를 실행하세요. |
| **공식 컨피규레이터에서 GPS Rescue 패킷 경고가 난다** | 본 펌웨어는 `API 1.46` 기준이므로 Betaflight 4.5 호환 공식 컨피규레이터를 사용하세요. |
