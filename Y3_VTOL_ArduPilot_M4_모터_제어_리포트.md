# ArduPilot Y3 VTOL — M4 모터 제어 리포트

> **대상**: ArduPilot ArduPlane QuadPlane 기반 Y3 VTOL (`Q_FRAME_CLASS = 7`, Tri 프레임)  
> **핵심 구성**: 전방 `M1 · M2` + 전방 틸트 서보 2개 / **`M3` 없음** / 후방 **`M4` 고정형(서보 없음) 수평 유지 전용 모터**  
> **작성 기준**: ArduPilot `master` 소스(`AP_MotorsTri.cpp`, `AP_MotorsMulticopter.cpp`, `ArduPlane/quadplane.cpp`, `ArduPlane/tiltrotor.cpp`, `SRV_Channel.h`)  
> **표기 구분**: `[순정]` = ArduPilot 기본 동작(소스 확인) · `[설계/구현안]` = Y3 VTOL 수평 유지 위해 추가·수정이 필요한 알고리즘

---

## 0. 결론 요약

| 항목 | 결론 |
| :--- | :--- |
| **왜 M3가 없고 M4인가?** | ArduPilot Tri 프레임은 `CH_7`을 꼬리 Yaw 서보(`k_motor7`)에 예약해두어 **모터 인덱스를 `MOT_1, MOT_2, MOT_4`로 건너뛰어 사용**합니다. `AP_MotorsTri::init()`이 `add_motor_num(AP_MOTORS_MOT_1/2/4)`만 호출하며 `motor_enabled[2](M3)`은 `false`입니다. `[순정]` |
| **M4의 순정 역할** | Tri의 후방 모터로, `pitch_thrust × (-0.5)` 항을 받아 **피치 자세를 안정화**합니다. 꼬리 Yaw 서보가 없으면 `_pivot_angle = 0`이 되어 M4는 **기계적으로 고정된 수직 추력원**이 됩니다. `[순정]` |
| **순정 Tri를 그대로 쓰면 안 되는 이유** | 순정 Tri는 호버 시 M1·M2·M4에 **동일한 기본 스로틀**을 배분합니다(CG가 앞/뒤 1:2 지점 가정). Y3 VTOL처럼 **CG가 전방 모터축 바로 뒤**에 있는 기체는 M4 추력이 3~5배 과다 → 기수가 숙여지고 Pitch I-term이 포화합니다. `[설계/구현안]` |
| **필수 알고리즘** | **쓰로틀 비례 피드포워드(`K_ff · T`) + 목표각 `0°` 고정 Pitch PID + 지상 게이트 + 최소 아이들 + 양방향 Anti-windup + M1/M2와의 정규화 분리**가 M4 전용으로 들어가야 합니다. 전후 이동은 M4가 아니라 **전방 틸트 서보 2개**가 담당해야 합니다. |
| **부호 주의** | ArduPilot은 `pitch_thrust > 0 = 기수 들림(꼬리 처짐)`이며 **이때 M4 출력은 감소**합니다. Betaflight Y3 설계서의 `pidPitch > 0 → 후방 모터 가속`과 **부호가 반대**입니다. |

---

## 1. 출력 번호 체계 및 기체 구성

### 1.1 물리 배치

```text
                       [기수 / 전방]
   M2 (전방 좌) ◀─ S2(틸트L)     S1(틸트R) ─▶ M1 (전방 우)
        ╲                                       ╱
         ╲__________ 주익 (에일러론 / 비행기) ___╱
                        │  ▲ d1 (전방 모터축 ~ CG)
                        ●  CG  (앞 모터축 뒤쪽, 꼬리 무거움)
                        │  ▼ d3 (CG ~ M4)
                  ── 꼬리날개 (엘리베이터) ──
                        M4 (후방, 90° 수직 고정, 서보 없음)
                       [꼬리 / 후방]
```

### 1.2 ArduPilot 출력·함수 매핑 `[순정]`

`Q_FRAME_CLASS = 7 (Tri)` 선택 시 `ArduPlane/quadplane.cpp`가 기본 `SERVOx_FUNCTION`을 아래와 같이 배정하고, `AP_MotorsTri::init()`이 **M1·M2·M4만 활성화**합니다.

| 물리 출력 | 기본 `SERVOx_FUNCTION` | 내부 모터 인덱스 | 콥터 모드 역할 | 비행기 모드 역할 |
| :--- | :--- | :---: | :--- | :--- |
| `SERVO5` (CH5) | `33 = k_motor1` | `0` (M1) | 전방 우 양력 + Roll(−) + 틸트 서보 `k_tiltMotorRight(76)` | 전진 추진 + 차동 Yaw |
| `SERVO6` (CH6) | `34 = k_motor2` | `1` (M2) | 전방 좌 양력 + Roll(+) + 틸트 서보 `k_tiltMotorLeft(75)` | 전진 추진 + 차동 Yaw |
| **없음 / 미할당** | `35 = k_motor3` | `2` (M3) | **사용 안 함** (`motor_enabled[2] = false`) | **사용 안 함** |
| `SERVO8` (CH8) | `36 = k_motor4` | `3` (M4) | **후방 고정 수직 모터 · 피치 수평 유지 전담** | **정지** (`SHUT_DOWN` → `Q_M_PWM_MIN`) |
| `SERVO11`(CH11) | `39 = k_motor7` | — | 순정 Tri의 꼬리 Yaw 서보 슬롯 (**본 기체는 미장착 → `_have_tail_servo = false`**) | 미사용 |
| 별도 출력 | `41 = k_motor_tilt` / `75,76 = k_tiltMotorLeft/Right` | — | 전방 2축 틸트 서보 (`Q_TILT_TYPE=2` Vectored Yaw) | `0°` 전방 고정 |

> **소스 근거**
> - `ArduPlane/quadplane.cpp` `QuadPlane::setup()`: `MOTOR_FRAME_TRI` → `CH_5=k_motor1, CH_6=k_motor2, CH_8=k_motor4, CH_11=k_motor7`
> - `AP_MotorsTri.cpp::init()`: `add_motor_num(AP_MOTORS_MOT_1); add_motor_num(AP_MOTORS_MOT_2); add_motor_num(AP_MOTORS_MOT_4);` / `motor_enabled[MOT_1/MOT_2/MOT_4] = true`
> - `AP_MotorsTri.cpp::arming_checks()`: ArduPlane 빌드(`APM_BUILD_ArduPlane`)에서는 `_have_tail_servo == false`여도 **아밍 체크를 통과**합니다. (Copter 빌드에서는 `Motor7` 서보가 필수)

### 1.3 틸트/요우 설정 `[순정]`

| 파라미터 | 권장값 | 의미 |
| :--- | :---: | :--- |
| `Q_ENABLE` | `1` | QuadPlane 활성 (VTOL 모터는 기본 CH5~ 시작) |
| `Q_FRAME_CLASS` | `7` | Tri → `AP_MotorsTri`, **M1/M2/M4 구성 확정** |
| `Q_FRAME_TYPE` | `0` (Plus) | `PLUSREV`는 피치 부호 반전이므로 사용 금지 |
| `Q_TILT_ENABLE` | `1` | 틸트로터 기능 ON |
| `Q_TILT_MASK` | `3` (`0b0011`) | **M1(bit0) + M2(bit1)만 틸트**. M4(bit3)는 마스크에 없음 → 고정 모터 |
| `Q_TILT_TYPE` | `2` | Vectored Yaw: 전방 2서보의 차동 틸트로 Yaw 제어, `motors->disable_yaw_torque()` 자동 호출 |
| `Q_TILT_YAW_ANGLE` | `10~30` | 수직 중립 기준의 Yaw 차동 여유각 (`SERVO*_MIN/MAX`로 `60°~120°` 물리 한계 설정) |
| `Q_TILT_MAX` | `20~30` | VTOL~전이 구간 최대 전방 틸트각 |
| `Q_TILT_RATE_UP / DN` | `40~90` | 틸트 서보 슬루 속도(deg/s) |

> `Q_TILT_MASK = 3`이므로 `Tiltrotor::setup()`에서 M4는 **비틸트 VTOL 모터**(`_have_vtol_motor = true`)로 인식됩니다. 즉 M4는 전방 로터가 기울어도 **각도는 변하지 않고 고정 수직 추력만 낸다**는 사용자 조건과 정확히 일치합니다.

---

## 2. M4 제어 데이터 흐름 `[순정]`

```mermaid
flowchart TD
    RC["RC / QHOVER·QLOITER·QLAND"] --> AC["AC_AttitudeControl_TS\nangle/rate PID → _pitch_in, _roll_in, _yaw_in"]
    BARO["Baro/Rangefinder → get_throttle()"] --> MOT
    AC --> MOT["QuadPlane::motors_output()\n→ attitude_control->rate_controller_run()\n→ motors->output()  [AP_MotorsMulticopter::output()]"]
    MOT --> F1["update_throttle_filter()"]
    F1 --> F2["thr_lin.update_lift_max_from_batt_voltage()\n(전압·공기밀도 보상 compensation_gain)"]
    F2 --> F3["output_logic()\nSHUT_DOWN / GROUND_IDLE / SPOOLING_UP /\nTHROTTLE_UNLIMITED / SPOOLING_DOWN"]
    F3 --> F4["AP_MotorsTri::output_armed_stabilizing()\n_thrust_rear 계산 + 공통 정규화"]
    F4 --> F5["AP_MotorsTri::thrust_compensation()\n→ Tiltrotor::tilt_compensate()\n비틸트(M4) *= cos(current_tilt × 90°)"]
    F5 --> F6["AP_MotorsTri::output_to_motors()\nset_actuator_with_slew()\nthr_lin.thrust_to_actuator(_thrust_rear)"]
    F6 --> F7["rc_write(AP_MOTORS_MOT_4,\noutput_to_pwm(_actuator[3]))"]
```

### 2.1 스풀 상태별 M4 출력 `[순정]`

| `_spool_state` | `AP_MotorsTri::output_to_motors()`의 M4 처리 |
| :--- | :--- |
| `SHUT_DOWN` | `_actuator[MOT_4] = 0` → `Q_M_PWM_MIN` (또는 `Q_M_SAFE_DISARM=1`이면 PWM 0). **비행기 모드의 M4 정지 경로** |
| `GROUND_IDLE` | `_actuator[MOT_4] = _spin_up_ratio × spin_min` (아밍 후 아이들 회전, 아직 자세 제어 없음) |
| `SPOOLING_UP / THROTTLE_UNLIMITED / SPOOLING_DOWN` | `thrust_to_actuator(_thrust_rear)` → `Q_M_SLEW_UP/DN_TIME` 적용 → PWM 변환 |

* `Q_M_SPIN_ARM < Q_M_SPIN_MIN` 아밍 체크, `Q_M_SPIN_MIN ≤ 0.3` 제한이 M4에도 동일 적용됩니다.
* M4는 `motor_enabled[3] = true`이므로 ESC 캘리브레이션(`Q_ESC_CAL`), 모터 테스트(`motor test` 2번 = back motor), Failsafe/Emergency Stop 대상에 **자동 포함**됩니다.

### 2.2 틸트에 따른 M4 자동 감쇠 `[순정]`

`Tiltrotor::tilt_compensate()`는 `current_tilt`에 따라 M4에 다음 계수를 곱합니다.

```cpp
// VTOL 모드(전방 로터가 올라오는 방향): non_tilted_mul = cosf(radians(current_tilt * 90))
// 순수 FW 모드:                         non_tilted_mul = 1
thrust[MOT_4] *= non_tilted_mul;   // M4는 is_motor_tilting(3) == false
```

* `current_tilt = 0`(수직 호버) → 계수 `1.0`
* `current_tilt = 0.5`(45° 전경) → 계수 `≈ 0.707`
* `current_tilt ≈ 1`(전방 수평) → 계수 `≈ 0` → **전방 로터를 forward로 기울이면 M4가 자연스럽게 페이드아웃**됩니다.

---

## 3. 순정 `AP_MotorsTri`의 M4 믹싱 수식 `[순정]`

### 3.1 부호 규약 (가장 중요한 부분)

| 기호 | ArduPilot 부호 | 물리 의미 |
| :--- | :---: | :--- |
| `θ` (pitch angle) | `+` | **기수 들림 / 꼬리 처짐** |
| `pitch_thrust = (_pitch_in + _pitch_in_ff) × compensation_gain` | `+` | **기수 들림 토크 요구** (전방 모터 ↑, 후방 M4 ↓) |
| `roll_thrust` | `+` | 우측 롤 (M1 ↓, M2 ↑) |
| `yaw_thrust` | `+` | 우회전 |

> **Betaflight Y3 설계서와 반대입니다.** Betaflight에서는 `pidPitch > 0`이 "기수 내림 = 후방 모터 가속"이지만, ArduPilot에서는 **`pitch_thrust > 0`이 M4를 감속**시킵니다. `AP_MotorsMatrix`의 QUAD PLUS 기준 전방 모터 `pitch_factor = +0.5`, 후방 `-0.5`와 동일한 규약입니다.

### 3.2 `AP_MotorsTri::output_armed_stabilizing()` 발췌 수식

```text
compensation_gain = thr_lin.get_compensation_gain()      // 전압·고도 보상
roll_thrust    = (_roll_in   + _roll_in_ff)   * compensation_gain
pitch_thrust   = (_pitch_in  + _pitch_in_ff)  * compensation_gain
yaw_thrust     = (_yaw_in    + _yaw_in_ff)    * compensation_gain * sin(Q_M_YAW_SV_ANGLE)
throttle_thrust= get_throttle()               * compensation_gain

// 꼬리 Yaw 서보 미장착 → _have_tail_servo == false → _pivot_angle = 0
// (장착 시: _pivot_angle = asin(yaw_thrust), _thrust_rear /= cos(_pivot_angle))

R = roll_thrust,  P = pitch_thrust
_thrust_right = -0.5 * R + 0.5 * P        // M1 (전방 우)
_thrust_left  = +0.5 * R + 0.5 * P        // M2 (전방 좌)
_thrust_rear  =       -0.5 * P            // M4 (후방 고정)

rpy_low  = MIN(_thrust_right, _thrust_left, _thrust_rear)
rpy_high = MAX(_thrust_right, _thrust_left, _thrust_rear)   // pivot_thrust_max = cos(0) = 1

throttle_thrust_best_rpy = MIN(0.5 - (rpy_low + rpy_high)/2, throttle_avg_max)
rpy_scale = (rpy_low == 0) ? 1 : constrain(-throttle_thrust_best_rpy / rpy_low, 0, 1)
thr_adj   = constrain(throttle_thrust - throttle_thrust_best_rpy,
                      -(throttle_thrust_best_rpy + rpy_low),
                       1.0 - (throttle_thrust_best_rpy + rpy_high))

T_base = throttle_thrust_best_rpy + thr_adj

M1 = constrain(T_base + rpy_scale * (-0.5R + 0.5P), 0, 1)
M2 = constrain(T_base + rpy_scale * (+0.5R + 0.5P), 0, 1)
M4 = constrain(T_base + rpy_scale * (-0.5P),         0, 1)   // ← /cos(_pivot_angle) = /1
```

### 3.3 이 수식이 의미하는 것

1. **M4는 피치 PID의 전담 출력이 아니라 "3모터 공통 피치 분담"의 한 축**입니다. 기수 들림 요구(`P > 0`)가 오면 M1·M2는 `+0.5P`, M4는 `-0.5P`만큼 움직여 **전방/후방 차동으로 피치 토크**를 만듭니다.
2. **호버 시 기본 추력은 M1 = M2 = M4 = `T_base`**입니다. 즉 순정 Tri는 "앞 2개 : 뒤 1개 = 2 : 1"의 추력 비율, 곧 **CG가 앞 축에서 전체 축간의 1/3 지점**에 있다고 가정합니다.
3. `yaw_thrust`는 M4에 **들어가지 않습니다**(`_pivot_angle = 0`). Yaw는 `Q_TILT_TYPE = 2`일 때 `Tiltrotor::vectoring()`이 `k_tiltMotorLeft/Right` 차동 틸트로 처리합니다.
4. `rpy_scale`과 `thr_adj`는 **M1·M2·M4 전부에 공통 적용**됩니다. → M4가 포화(0 또는 1)하면 `rpy_scale`이 줄어 **M1·M2의 Roll 권한까지 잡아먹는 결합**이 발생합니다.

---

## 4. Y3 VTOL에서 순정 M4 믹싱의 한계 `[설계/구현안]`

### 4.1 정적 모멘트 평형 (핵심 문제)

```text
        (T1 + T2)·d1  =  T4·d3      ⟹   T4 / (T1 + T2) = d1 / d3
   d1 : 전방 모터축 ~ CG,   d3 : CG ~ M4,   L = d1 + d3
```

| 예시 치수 | 순정 Tri 가정 | Y3 VTOL 실제 |
| :--- | :---: | :---: |
| `d1`, `d3` | `d3 = 2·d1` | `d1 = 50 mm`, `d3 = 350 mm` (`L = 400 mm`) |
| 필요 추력비 `T4 / (T1+T2)` | `0.50` | **`0.143`** |
| `M4` 기본 스로틀 (M1·M2 대비) | `1.00` | **`≈ 0.20 ~ 0.30`**(모터/프롭 추력비 `r` 반영) |

* 순정 Tri처럼 M4에 `T_base(1.0)`를 그대로 주면 M4가 **약 3.5배(추력 기준) 과다**하여 꼬리를 들어 올리고 기수를 숙입니다.
* 반대로 순정 피치 PID만으로 이를 상쇄하려면 `P`가 상시 음수(기수 내림 요구)로 치우쳐 **Pitch I-term이 포화**하고, 쓰로틀을 올릴 때마다 꼬리가 출렁입니다.

### 4.2 순정 구조의 4가지 리스크

| # | 문제 | 결과 |
| :---: | :--- | :--- |
| 1 | **정적 하중 FF 부재** | CG 뒤쪽 하중을 쓰로틀과 동시에 받쳐주지 못해 상승/하강 시 피치 흔들림 |
| 2 | **공통 정규화 결합** | M4 포화가 `rpy_scale`을 통과해 M1/M2 롤·스로틀 권한을 축소 |
| 3 | **목표각과 전후 이동의 결합** | `QLOITER/QLAND`의 위치 제어기가 전진 가속을 위해 **동체를 숙이는 pitch 명령**을 냄 → "동체 수평 + 틸트 서보로 전후 이동" 설계와 충돌 |
| 4 | **지상 게이트 / Anti-windup 부재** | 착지 시 꼬리 처짐 각도 때문에 아밍 직후 M4가 치솟거나, `spin_min` 이하로 내려가 ESC 재기동 지연 발생 |

---

## 5. M4 수평 유지 알고리즘 설계 `[설계/구현안]`

### 5.1 제어 원칙: 「2 + 1」 분리

| 축 / 기능 | 담당 액추에이터 |
| :--- | :--- |
| 동체 **피치 수평 (`0°` 고정)** | **M4 단독** (쓰로틀 FF + 0° Angle/Rate PID) |
| 전후 수평 이동 | **전방 틸트 서보 S1·S2 동상 틸트** (`δx`) |
| 좌우 이동 / Roll | **M1·M2 차동 추력** (동체 Roll 기울임) |
| Yaw | **S1·S2 차동 틸트** (`δψ`, Vectored Yaw) + `M4` 반토크 FF 보상 |

### 5.2 M4 수평 유지 제어식 (ArduPilot 부호 기준)

`θ` = ArduPilot pitch 각도(`+` = 기수 들림 = 꼬리 처짐), `θ_t = Q_TRIM_PITCH(≈0°)`라 할 때:

```text
e_θ  = θ − θ_t                         // + 이면 꼬리가 처짐 → M4를 올려야 함
L    = PID_0°(e_θ)                     // Angle P → Rate P/I/D, + = 꼬리 올림 요구
T    = get_throttle() / compensation_gain

M4_cmd = clamp( K_ff · T
                + G_air(T) · L
                − K_h · δx              // (선택) 틸트 피벗~CG 높이차 모멘트 보상
                , M4_idle , M4_max )

// ArduPilot 모터 믹서로 되돌릴 때:
_pitch_in  = −L / compensation_gain     // pitch_thrust>0 → _thrust_rear 감소 규약 유지
_thrust_rear = M4_cmd                   // 공통 정규화(rpy_scale, thr_adj)에서 M4 제외
```

| 항 | 역할 | 튜닝 기준 |
| :--- | :--- | :--- |
| `K_ff · T` | 뒤쪽 CG 상시 하중을 **쓰로틀과 동시에** 즉시 보상 | $K_{ff} \approx \dfrac{2\,d_1}{d_3\,r}$ (`r` = 동일 명령 시 M4 추력 / 전방 모터 1개 추력). 무풍 호버 로그에서 **Pitch I-term 평균 ≈ 0**이 되도록 미세 조정 |
| `PID_0°(e_θ)` | 각도 P + 각속도 P/I/D로 `0°` 수평 복원 | `Q_A_ANGLE_MAX`, `ATC_RAT_PIT_P/I/D` 계열. `I`는 상시 하중의 잔차만 흡수 |
| `G_air(T)` | **지상 게이트**: 저스로틀 시 `0`, 이륙 구간 `0→1` 램프, 비행 중 `1` | `$T < 0.05$` → `0`, `$T \in [0.05,0.20]$` → 선형 증가. `G_air=0`일 때 `L`의 I-term을 `0`으로 리셋 |
| `M4_idle` | 완전 정지 금지(ESC 재기동 지연 방지) | `5 ~ 8 %` (또는 `Q_M_SPIN_MIN` 이상) |
| `M4_max` | M4 상한 | `80 ~ 100 %` (추력 여유 2.5배 이상 권장) |
| `−K_h·δx` | 전방 로터 틸트 시 피벗 높이차로 생기는 부수 피치 모멘트 선제 상쇄 | 초기값 `0`, 벤치에서 방향 확인 후 소량 조정 |
| `K_τ·M4` | M4 프롭 반토크 → Yaw 서보(`δψ`) 선제 보상 | `δψ = clamp(K_y·yaw_out + K_τ·M4, ±Q_TILT_YAW_ANGLE)` |

### 5.3 반드시 함께 넣어야 할 보호 로직

1. **정규화 분리**: `rpy_scale` · `thr_adj` · Airmode 스로틀 보정은 **M1·M2 두 개만** 계산하고, M4는 위 수식으로 독립 계산 후 `[M4_idle, M4_max]` 단독 클램프. → M4 포화가 Roll 권한을 침해하지 않음.
2. **양방향 Anti-windup**: `M4 == M4_idle`이면 음방향(`L < 0`) I 적분 정지, `M4 == M4_max`이면 양방향(`L > 0`) I 적분 정지.
3. **Pitch 목표각 고정**: `QHOVER/QLOITER/QLAND`에서 위치 제어기가 만드는 forward pitch 수요를 **M4 수평 루프에 넣지 않고** 틸트 서보로 우회시킵니다.
   * 순정 연동: `Q_FWD_THR_USE = 2`(모든 Q 모드), `Q_FWD_THR_GAIN ≈ (전방 로터가 들어 올리는 중량 기준)`, `Q_FWD_PIT_LIM = 0~3°` → 전진 가속은 틸트로, 동체 피치는 거의 `0°` 유지.
   * `Q_TRIM_PITCH`로 AHRS 수평 기준 미세 보정.
4. **전이 시 M4 Hold + Fade**: `MC → FW` 전환 직후 꼬리날개 엘리베이터가 제어력을 가질 때까지 `Q_M_*` Hold 시간(예 `1000~1500 ms`) 동안 M4 수평 유지 `100%`, 이후 `smoothstep`으로 `0`까지 감쇠（`Tiltrotor::tilt_compensate`의 `cos(tilt·90°)` 감쇠와 자연스럽게 겹치도록 타이밍 조정）.

---

## 6. 구현 경로 비교

| 방식 | 구현 내용 | 장점 | 한계 |
| :--- | :--- | :--- | :--- |
| **A. Lua Scripting Matrix** `[수정 없음]` | `Q_FRAME_CLASS = 15 (Scripting Matrix)` + `set_throttle_factor(3, K_ff)`로 M4 기본 추력만 축소, `Q_FWD_THR_USE=2` + `Q_TRIM_PITCH`로 수평 유지 | **펌웨어 재컴파일 불필요**, 순정 전압보상·스풀·Failsafe 전부 유지 | `M4_idle`, 지상 게이트, 양방향 Anti-windup, M4 정규화 분리는 Lua만으로 완전 제어 어려움 |
| **B. `AP_MotorsTri` 커스텀 수정** `[권장]` | `AP_MotorsTri::output_armed_stabilizing()`에 `Q_M_TAIL_FF / TAIL_IDLE / TAIL_MAX / TAIL_GAIN` 파라미터 추가, M4를 `rpy_scale` 루프에서 분리, `output_to_motors()` 직전 게이트·클램프 삽입 | 모든 보호 로직 구현 가능, `Q_FRAME_CLASS=7`·기존 `SERVOx_FUNCTION` 호환 | 펌웨어 빌드/유지보수 필요 |
| **C. 전용 모터 클래스 신규** | `AP_MotorsY3VTOL` 별도 추가 | 구조 가장 명확 | 아밍 체크·MSP·파라미터·전이 로직 연결 범위가 가장 큼 |

### 6.1 B안 기준 코드 삽입 지점

| 파일 / 함수 | 수정 포인트 |
| :--- | :--- |
| `libraries/AP_Motors/AP_MotorsTri.h` | `AP_Float _tail_ff, _tail_idle, _tail_max, _ground_gate_thr;` 및 `_have_tail_servo == false` 전용 플래그 |
| `AP_MotorsTri.cpp::output_armed_stabilizing()` | `T_base`를 **M1·M2에만** 더하고, `M4 = constrain(_tail_ff*T_base/comp + gate*(-0.5f*P) ... , idle, max)`로 분리 |
| `AP_MotorsTri.cpp::output_to_motors()` | `GROUND_IDLE`에서 M4를 `max(spin_up..., _tail_idle)`로 유지, `SHUT_DOWN`은 그대로 `0` |
| `AP_MotorsTri.cpp::thrust_compensation()` | `Tiltrotor::tilt_compensate` 호출 **이후** M4_idle 하한 재적용(tilt 감쇠가 idle 아래로 떨어뜨리지 않게) |
| `ArduPlane/quadplane.cpp` | `Q_FWD_THR_USE` 기본값 및 `Q_TILT_*` 기본값, `mc2fw_motor_hold_ms / fade_ms` 신규 파라미터 |
| `ArduPlane/tiltrotor.cpp::vectoring()` | `δψ`에 `K_τ · M4` 반토크 FF 합산 (M4 회전 방향에 따라 부호 결정) |

---

## 7. 파라미터 요약

### 7.1 순정 ArduPilot 파라미터 `[순정]`

| 파라미터 | 권장값 | M4 관련 역할 |
| :--- | :---: | :--- |
| `Q_ENABLE` / `Q_FRAME_CLASS` / `Q_FRAME_TYPE` | `1 / 7 / 0` | Tri(M1·M2·M4) 활성 |
| `Q_TILT_ENABLE` / `Q_TILT_MASK` / `Q_TILT_TYPE` | `1 / 3 / 2` | M1·M2만 틸트, M4 고정, Vectored Yaw |
| `Q_TILT_YAW_ANGLE` / `Q_TILT_MAX` | `10~30 / 20~30` | 전방 서보 Yaw / 전진 틸트 한계 |
| `Q_FWD_THR_USE` / `Q_FWD_THR_GAIN` / `Q_FWD_PIT_LIM` | `2 / 실측 / 0~3` | 전후 이동을 틸트로 분리, 동체 피치 수평 유지 |
| `Q_TRIM_PITCH` | `0` 시작 | 수평 기준각 오프셋 |
| `Q_M_PWM_MIN` / `Q_M_PWM_MAX` | ESC 캘리브레이션값 | M4 포함 3모터 PWM 범위 |
| `Q_M_SPIN_ARM` / `Q_M_SPIN_MIN` | `0.08 / 0.12` | M4 아밍·최소회전 (Idle 하한보다 낮게) |
| `Q_M_SLEW_UP_TIME` / `Q_M_SLEW_DN_TIME` | `0` 또는 소량 | M4 급변 제한 |
| `Q_M_BAT_VOLT_MAX` / `MIN` / `THST_EXPO` | 배터리 사양 | M4 전압 보상·추력 선형화 |
| `Q_ASSIST_SPEED` / `Q_ASSIST_ANGLE` | 비행 속도 기준 | FW 비행 중 M4 QAssist 개입 임계 |

### 7.2 M4 수평 알고리즘 신규 파라미터 제안 `[설계/구현안]`

| 제안 파라미터 | 초기값 | 설명 |
| :--- | :---: | :--- |
| `Q_M_TAIL_FF` | `0.20~0.30` | 쓰로틀 비례 M4 피드포워드 `K_ff` |
| `Q_M_TAIL_IDLE` | `0.06` | M4 최소 아이들 비율 |
| `Q_M_TAIL_MAX` | `1.00` | M4 최대 출력 상한 |
| `Q_M_TAIL_GATE` | `0.05 ~ 0.20` | 지상 게이트 쓰로틀 임계/램프 구간 |
| `Q_M_TAIL_ANTI_WU` | `1` | 양방향 I-term Anti-windup ON |
| `Q_M_TAIL_TILT_FF` | `0` | 전후 틸트각 $\delta_x$ → M4 피치 모멘트 보상 `K_h` |
| `Q_M_TAIL_TORQUE_FF` | `0` | M4 반토크 → Yaw 서보 보상 `K_τ` |
| `Q_MC2FW_TAIL_HOLD_MS` / `FADE_MS` | `1200 / 800` | 전환 시 M4 유지 후 부드러운 정지 |

---

## 8. 모드·천이별 M4 거동 정리

| 상황 | M4 상태 `[순정/설계]` |
| :--- | :--- |
| 디스암 | `_actuator[3] = 0` → `Q_M_PWM_MIN` (또는 PWM 차단) `[순정]` |
| 아밍 · 지상 저스로틀 | `GROUND_IDLE` → `spin_arm` 회전. `[설계]` 지상 게이트로 `M4 = M4_idle`, `I = 0` 고정 |
| `QSTABILIZE` / `QHOVER` | Pitch PID + `K_ff·T`로 `0°` 수평 유지 `[설계]` |
| `QLOITER` / `QRTL` / `QLAND` | 위치 오차 → **전방 틸트 서보**로 전후 이동, M4는 `0°` 수평 유지 `[설계]` (`Q_FWD_THR_USE=2`) |
| QAssist (FW 비행 중 보조) | `motors->output()` 경로로 M4 포함 활성, `Q_ASSIST_ANGLE/SPEED/ALT` 만족 시 개입 `[순정]` |
| `MC → FW` 전이 | `Tiltrotor::tilt_compensate`가 M4에 `cos(tilt·90°)` 곱해 페이드 `[순정]` + Hold/Fade 타이밍 보강 `[설계]` |
| 순수 FW (`DONE` / `MANUAL`) | `set_desired_spool_state(SHUT_DOWN); motors->output()` → M4 완전 정지 `[순정]` |
| FW 주행용 전방 모터 사용 | `motors->output_motor_mask(throttle, Q_TILT_MASK=3, rudder_dt)` → **M1·M2만** 출력, M4는 마스크에서 제외 `[순정]` |

---

## 9. 검증 및 튜닝 절차

1. **STEP 0 — 출력 매핑 확인 (무프롭)**  
   MAVLink `SERVO_OUTPUT_RAW` / `MOTOR_TEST`로 `SERVO5=M1`, `SERVO6=M2`, `SERVO8=M4`, `M3 미할당` 확인. `Q_TILT_MASK=3`일 때 M4는 틸트 서보와 무관하게 고정인지 확인.
2. **STEP 1 — 부호 검증 (무프롭, 손으로 기울이기)**  
   * **꼬리를 아래로 내림(기수 들림, `θ > 0`)** → M4 **감속** (ArduPilot 부호). 수평 알고리즘 목표는 반대로 **M4 가속**이어야 하므로, 커스텀 구현 시 `_pitch_in = −L` 부호를 반드시 확인.
   * **기수를 아래로 내림(`θ < 0`)** → M4 **가속**(순정) / `M4_idle`까지 감속(수평 알고리즘에서 꼬리 자연 하강 유도).
   * **우측 날개 아래** → M1 가속, M2 감속.
3. **STEP 2 — 기하·추력 실측 → `K_ff` 산출**  
   `d1`, `d3`, 전방 모터 1개 추력 대비 M4 추력비 `r` 측정 후 `K_ff = 2·d1/(d3·r)` 초기 입력. M4 최대 추력은 호버 필요분의 **2.5배 이상** 여유 권장.
4. **STEP 3 — 테더 저고도 부양 & 지상 게이트 확인**  
   아밍 직후 스로틀을 천천히 올릴 때 M4가 치솟지 않는지, `I-term`이 0에서 시작하는지 확인.
5. **STEP 4 — 호버 로그로 `K_ff` 정밀 튜닝**  
   `QControl` / `RATE` / `MOTB` 로그에서 **Pitch I-term 평균 ≈ 0**이 되도록 `K_ff` 조정(`I > 0` → `K_ff` 증가, `I < 0` → 감소). 그 다음 `ATC_RAT_PIT_P/D` 감쇠 튜닝.
6. **STEP 5 — 틸트·Yaw 권한 확인**  
   전진 최대 틸트(`Q_TILT_MAX`)에서도 `S1/S2`의 Yaw 차동 여유(`Q_TILT_YAW_ANGLE`)가 남는지, `δx` 변화 시 M4가 Pitch 흔들림 없이 따라오는지 확인.
7. **STEP 6 — `MC → FW` / `FW → MC` 전이**  
   충분한 고도에서 M4 Hold+Fade 타이밍과 꼬리 처짐 여부 확인. `Q_OPTIONS`의 `DISARMED_TILT(bit10/21)`은 지면 접촉 방지 목적으로만 사용.

---

## 10. 부록: 소스 근거 및 용어 매핑

### 10.1 확인한 ArduPilot 소스 위치

| 파일 | 함수 / 심볼 | 내용 |
| :--- | :--- | :--- |
| `ArduPlane/quadplane.cpp` | `Q_FRAME_CLASS` var_info, `QuadPlane::setup()` | `7:Tri`, `CH5=M1, CH6=M2, CH8=M4, CH11=M7` 기본 함수, `AP_MotorsTri` 생성 |
| `libraries/AP_Motors/AP_MotorsTri.cpp` | `init()`, `output_to_motors()`, `output_armed_stabilizing()`, `thrust_compensation()`, `arming_checks()` | M1/M2/M4만 활성, `_thrust_rear = -0.5*P`, `_pivot_angle=0`, ArduPlane에서 tail servo 미필수 |
| `libraries/AP_Motors/AP_MotorsTri.h` | `AP_MOTORS_CH_TRI_YAW = CH_7` | 꼬리 Yaw 서보 채널 예약 → M3 부재의 구조적 이유 |
| `libraries/AP_Motors/AP_MotorsMulticopter.cpp` | `output()`, `output_logic()`, `output_to_pwm()`, `arming_checks()` | 스풀 상태 머신, 전압·추력 선형화, PWM 변환, 모터 함수 할당 검사 |
| `ArduPlane/tiltrotor.cpp` | `setup()`, `tilt_compensate()`, `vectoring()`, `continuous_update()` | `Q_TILT_MASK`, `disable_yaw_torque()`, M4 `cos(tilt·90°)` 감쇠, Vectored Yaw |
| `libraries/SRV_Channel/SRV_Channel.h` | `k_motor1=33 … k_motor4=36`, `k_tiltMotorLeft=75`, `k_tiltMotorRight=76` | `SERVOx_FUNCTION` 번호 |

### 10.2 Betaflight Y3 설계서 ↔ ArduPilot Y3 용어 대조

| 개념 | Betaflight `y3vtol` (본 저장소) | ArduPilot Y3 VTOL |
| :--- | :--- | :--- |
| 후방 수평 모터 번호 | `Motor 3` (`mmix 2`) | **`Motor 4`** (`k_motor4 = 36`, 인덱스 3) — M3 없음 |
| 콥터 믹서 | `MIXER_TRI` 커스텀 (`2+1` 분리) | `Q_FRAME_CLASS = 7` (`AP_MotorsTri`) |
| 전방 틸트 서보 | `Servo 1, 2` (`smix`) | `k_tiltMotorRight(76)` / `k_tiltMotorLeft(75)`, `Q_TILT_TYPE = 2` |
| Pitch 부호 | `pidPitch > 0` → 후방 모터 **가속** | `pitch_thrust > 0` → M4 **감속** (반대!) |
| 수평 FF 파라미터(제안) | `vtol_tail_ff` | `Q_M_TAIL_FF` (제안) |
| 전환 지연 | `vtol_mc2fw_motor_delay_ms` / `fade_ms` | `Tiltrotor::tilt_compensate` cos 감쇠 + `Q_MC2FW_TAIL_HOLD/FADE_MS`(제안) |
