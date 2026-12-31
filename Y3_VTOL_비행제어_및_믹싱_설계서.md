# Y3 VTOL 비행제어 아키텍처 및 믹싱(Mixing) 통합 상세 설계서

> **대상 코드베이스**: 펌웨어 (`/home/betaflight/y3vtol`) · 설정기 (`/home/betaflight/configurator`)  
> **검토 반영 문서**: `y3vtol_design.md`, `y3vtol-mixing-plan.md` 비교·검증 통합본  
> **문서 목적**: 기체 물리 특성(전방 모터 축 뒤쪽 CG + 전방 2축 틸트 서보 + 후방 수평 유지 전용 모터)에 맞춘 **비행기 / 트리콥터 모드 제어 법칙 정립**, **모터 1·2·3 및 서보 1·2 최적 믹싱 수식·보호 로직 확정**, **실기 시험 절차** 및 **Configurator 수정 계획** 정의

---

## 1. 핵심 질문 결론 및 외부 설계안 2종 검토 요약

### 1.1 핵심 고민에 대한 최종 결론

| 핵심 질문 | 최종 결론 | 핵심 근거 |
| :--- | :--- | :--- |
| **모터 3을 단순 `Gyro Pitch`만으로 제어해도 충분한가?** | **불충분함** | `Gyro`는 회전 속도($\text{deg/s}$)만 측정하므로 기울어진 채 정지하면 수평을 복원하지 못하며, 쓰로틀 증감 시마다 꼬리가 출렁임. **`쓰로틀 비례 피드포워드(K_ff · T)` + `0° 고정 Angle Pitch PID (각도 P + 각속도 P/I/D)`** 조합이 필수임. |
| **바이콥터 믹서(`MIXER_BICOPTER`)로 바꾸고 모터 3을 추가하면 되는가?** | **불가 (`MIXER_TRI` 프로파일 유지 + 내부 `2+1` 분리 믹싱 적용)** | 내장 `MIXER_BICOPTER`는 2모터 고정이며 커스텀 `mmix/smix`를 읽지 않고 피치 PID를 서보에 섞음. 현재 `y3vtol`에 이미 구축된 듀얼 프로파일(`Profile 1~3 = MIXER_AIRPLANE`, `Profile 4~6 = MIXER_TRI`)을 유지하되 트리콥터 내부 제어식을 **`전방 바이콥터(M1·M2)` + `독립 수평 모터(M3)`** 로 분리하는 것이 최적임. |
| **피치 축은 어떻게 다루어야 하는가?** | **자세와 이동을 완전 분리 (Decoupling)** | • **동체 피치 수평(`0°` 고정)** → **`Motor 3` 단독 담당**<br>• **전진 / 후진 수평 이동** → **`Servo 1, 2` 동상 틸트(`60°~120°`) 단독 담당** |

---

### 1.2 `y3vtol_design.md` · `y3vtol-mixing-plan.md` 아이디어 검토 결과

두 문서는 물리 모델링과 예외 보호 설계 수준이 매우 높습니다. 다만 두 문서 모두 **순정 Betaflight(`master` / `2025.12`)를 기준으로 작성**되어, 현재 `/home/betaflight/y3vtol`과 `/home/betaflight/configurator`에 이미 구현된 기능들과 차이가 있으므로 아래 기준으로 선별·통합했습니다.

#### 적극 채택하여 설계서에 보강한 우수 아이디어 (8건)
1. **레버암 힘의 균형에 기반한 쓰로틀 비례 피드포워드 (`K_ff · Throttle`)**: 고정 상수 오프셋 대신 주 쓰로틀에 비례해 `M3` 기준 추력을 깔아주어 상승·하강 가감속 시 피치 흔들림을 원천 제거하고, 블랙박스에서 **`Pitch I-term 평균 ≈ 0`이 되도록 `K_ff`를 확정**하는 정량적 튜닝 기준 도입.
2. **M3의 공통 믹서 정규화 / Airmode 완전 분리**: `M3`가 하한(`Idle`)이나 상한(`100%`)에 닿았을 때 베타플라이트 기본 믹서가 `M1, M2`의 전체 스로틀을 밀거나 Roll 권한을 축소시키는 현상을 막기 위해, 공통 정규화는 `M1, M2`만 수행하고 **`M3`는 별도 클램프(`M3_idle ~ M3_max`)** 처리.
3. **지상 게이트(Ground Gate) + `M3` 최소 아이들(`5~8%`) 유지 + 양방향 Anti-windup**: 착륙 자세에서 꼬리가 기울어져 있어도 이륙 전 저스로틀에서는 `M3 = Idle` 및 `I = 0`으로 묶어 지상 급회전을 방지하고, 스로틀 상승 시 PID 권한을 `0 → 100%`로 부드럽게 인가. 비행 중에는 재기동 지연을 막기 위해 완전 정지(`0%`) 대신 `M3_idle(5~8%)`을 유지.
4. **틸트 서보 `±30°`(`60°~120°`) 가동 범위 권한 배분 (전후 `±20°` + Yaw `±10°`)**: 전진 최대치(`60°`)에서 서보가 물리 한계에 닿아 Yaw 제어가 먹통이 되는 현상(Yaw Lockout)을 막기 위해 전후 이동 한계와 Yaw 차동 한계를 분리 클램핑.
5. **천이 시 M3 정지 지연을 `Hold(유지) + Smooth Fade(서서히 감속)` 2단계로 고도화**: 현재 `vtol.c`의 지연 시간 종료 즉시 차단 방식을 `hold_ms` 유지 후 `fade_ms`(`0.5~1.0초`) 동안 `smoothstep`으로 부드럽게 줄이는 방식으로 개선해 전환 말기 피치 충격 제거.
6. **기하학적 보정 계수 3종 반영**: ① PosHold 전후 가속 보정비 $k_x = \frac{L}{L - d_1}$, ② `M3` 반토크 → Yaw 서보 선제 보상($K_\tau \cdot M_3$), ③ 틸트 피벗-CG 높이차 피치 모멘트 보상($-K_h \cdot \delta_x$).
7. **`Horizon` 수평 트림 모드의 저속 연속 적분 방식 (`0.5~1.0°/s`) + 디스암 자동 저장**: 호버링 중 스틱을 끝까지 칠 필요 없이 데드밴드 너머 스틱 편향량에 비례해 부드럽게 트림이 누적되도록 개선.
8. **자력계(Mag) 필수 조건 명시 및 단계별 실기 안전 시험 절차(무프롭 → 추력비 실측 → 테더 → 호버 트림 → PosHold)** 통합.

#### 기존 `y3vtol` 코드베이스와 충돌하여 기각·보정한 항목 (4건)
1. **신규 `MIXER_Y3VTOL` enum 신설 및 서보 `4, 5`번 슬롯 이동 제안 → 기각**: 현재 `y3vtol`은 이미 예약 짐벌 서보를 제거하여 `Servo 1~8` 물리 핀 1:1 매핑과 `PID Profile 1~3(MIXER_AIRPLANE) ↔ 4~6(MIXER_TRI)` 듀얼 프로파일 및 전용 Configurator(`Y3ModeSwitchBar`, `y3vtol.glb`) 연동을 완료했음. 기존 `MIXER_TRI` ID와 `Servo 1, 2`(틸트) 배선을 그대로 유지해야 호환성이 보존됨.
2. **좌우 모터 번호 정의 불일치 → 현행 펌웨어 표준으로 통일**: 두 문서는 `M1=좌, M2=우`로 표기했으나, 현재 `y3vtol`(`mixer_init.c`)과 Configurator는 베타플라이트 표준인 **`M1 = 전방 우측(FRONT_R, Roll -1)`, `M2 = 전방 좌측(FRONT_L, Roll +1)`, `M3 = 후방 꼬리(REAR)`** 로 구현되어 있음. 부호 전복 사고 방지를 위해 본 설계서는 **현행 펌웨어 표준(`M1=우, M2=좌`)** 으로 모든 수식 부호를 통일함.
3. **"PosHold가 AltHold를 요구하므로 해제해야 한다"는 지적 → 이미 해결 확인**: 현재 `y3vtol`에 이식된 `position_hold.c` / `autopilot.c`는 이미 `AltHold` 의존성 없이 쓰로틀 직접 고도 제어로 동작 중임. `BOXPOSHOLD` 스위치 없이 트리콥터 기본 활성 조건과 전후 출력 분리(`autopilotAngle[FD_PITCH] → Tilt`)만 연결하면 됨.
4. **비행기 모드 틸트 고정용 `FIXED` 서보 소스 신설 제안 → 불필요**: 이미 `servoProfiles[2]`가 비행기/트리콥터의 서보 `min/mid/max`를 각각 독립 저장하므로, 비행기 모드에서 `Servo 1, 2`에 `smix` 규칙을 비워두면 비행기용 `middle`(전방 `0°`)로 자동 고정되며 전환 슬루 보간(`vtol.c`)도 그대로 작동함.

---

## 2. 기체 기하 구조 및 액추에이터 역할 정의

### 2.1 기체 기하 및 힘의 평형 모델

```text
                     [기수 / 전방 (0°)]
     M2 (전방 좌, Roll+) ◀─ S2      S1 ─▶ M1 (전방 우, Roll-)   [60°~120° 전후 틸트]
               ╲                        ╱
                ╲___ 주익 (S3, S4 에일러론) ___╱
                            │   ▲ d1 (전방 모터축 ~ CG 거리)
                            ● CG (앞 모터 축보다 뒤쪽 = 꼬리가 무거움)
                            │   ▼ d3 (CG ~ 후방 M3 거리, 총 축간거리 L = d1 + d3)
                     ── 꼬리날개 (S5 엘리베이터) ──
                           M3 (후방 꼬리, 90° 수직 고정, 위로만 추력)
                     [꼬리 / 후방]
```

* **정적 호버링 모멘트 평형식**:
  $$(T_1 + T_2) \cdot d_1 = T_3 \cdot d_3 \quad \Longrightarrow \quad \frac{T_3}{T_1 + T_2} = \frac{d_1}{d_3} = \frac{d_1}{L - d_1}$$
  * 예: 총 중량 $W = 1000\text{ g}$, $d_1 = 50\text{ mm}$, $d_3 = 350\text{ mm}$ ($L = 400\text{ mm}$)일 때 → 전방 모터 합산 추력 $T_1 + T_2 = 875\text{ g}$, 꼬리 모터 추력 $T_3 = 125\text{ g}$.
  * `M1, M2`의 쓰로틀 계수가 `1.0`일 때 동일 모터/프롭 기준 `M3`의 이론 쓰로틀 비례 계수는 $K_{\text{ff}} \approx \frac{2 d_1}{d_3 \cdot r}$ ($r$: 동일 명령에서 `M3` 추력 / 앞 모터 1개 추력 비율).
* **전방 모터 회전 방향**: `M1`과 `M2`는 반드시 **서로 반대 방향(CW / CCW)** 으로 회전하여 주 추력의 반토크를 자체 상쇄해야 합니다.

### 2.2 모드별 모터·서보 역할 매트릭스 (현행 펌웨어 핀 표준)

> [!CAUTION]
> **모터 좌우 번호 주의 (`M1 = 우측`, `M2 = 좌측`)**  
> 현재 `/home/betaflight/y3vtol` 펌웨어(`mixer_init.c`)는 **`Motor 1 = 전방 우측(FRONT_R)`**, **`Motor 2 = 전방 좌측(FRONT_L)`**, **`Motor 3 = 후방 꼬리(REAR)`** 순서입니다. 배선과 서보 번호(`Servo 1 = M1 우측 틸트`, `Servo 2 = M2 좌측 틸트`)를 반드시 일치시켜야 합니다.

| 구분 | 물리 핀 (`CLI`) | **비행기 모드 (`PID Profile 1~3`)** | **트리콥터 모드 (`PID Profile 4~6`)** |
| :--- | :---: | :--- | :--- |
| **전방 우측 모터** | `Motor 1` (`mmix 0`) | 전진 추진(`Thr 1.0`) + 차동추력(`Yaw -0.3`) | 주 수직 양력(`Thr 1.0`) + 우측 롤(`Roll -1.0`) |
| **전방 좌측 모터** | `Motor 2` (`mmix 1`) | 전진 추진(`Thr 1.0`) + 차동추력(`Yaw +0.3`) | 주 수직 양력(`Thr 1.0`) + 좌측 롤(`Roll +1.0`) |
| **후방 꼬리 모터** | `Motor 3` (`mmix 2`) | **완전 정지** *(단, MC→FW 전환 직후 `hold + fade` 구간만 수평 보조)* | **`90°` 고정 · 동체 피치 `0°` 수평 유지 전담** (`K_ff·T + 0° Pitch PID`) |
| **우측 틸트 서보** | `Servo 1` (`servo 0`) | **`0°` 전방 고정** (비행기 `middle` 값 유지) | **`90°` 중립 (`60°~120°`)**: 전후진(동상) + `Yaw`(역상) |
| **좌측 틸트 서보** | `Servo 2` (`servo 1`) | **`0°` 전방 고정** (비행기 `middle` 값 유지) | **`90°` 중립 (`60°~120°`)**: 전후진(동상) + `Yaw`(역상) |
| **주익 에일러론** | `Servo 3, 4` *(또는 `3, 5`)* | 비행기 `Roll` 제어 | 중립 유지 (`middle`) |
| **꼬리 엘리베이터** | `Servo 5` *(또는 `4`)* | 비행기 `Pitch` 제어 | 중립 유지 (`middle`) |

---

## 3. 비행 모드별 제어 설계 명세

### 3.1 비행기 모드 (`PID Profile 1~3`)
* **자세 모드**: `Manual (Passthru / Acro)`, `Angle`, `Horizon` 모두 베타플라이트 고정익 원래 의미 그대로 작동.
* **조종 역할**: 에일러론(`Roll`), 엘리베이터(`Pitch`), 양 날개 모터 차동추력(`Yaw`), 틸트 서보 `0°` 전방 고정, `Motor 3` 정지.
* **트리콥터 → 비행기 전환 시 `Motor 3` 지연 정지 (`Hold + Smooth Fade-out`)**:
  * 전환 직후 비행기 속도가 붙어 꼬리날개 엘리베이터의 피치 제어력이 확보될 때까지 후방 중량으로 꼬리가 주저앉는 현상을 막기 위해 2단계로 정지합니다.
  * **1단계 (`mc2fw_motor_delay_ms`, Hold 구간)**: 설정 시간(예: `1000~1500 ms`) 동안 `M3`의 동체 피치 수평 유지 제어를 `100%` 유지.
  * **2단계 (`mc2fw_motor_fade_ms`, Fade 구간)**: 이후 설정 시간(예: `500~1000 ms`) 동안 `smoothstep` 곡선으로 출력을 서서히 감쇠시킨 뒤 `disarmMotorOutput`으로 완전 정지 (급정지 시 발생하는 피치 덜컥거림 방지):
    $$M_{3,\text{trans}}(t) = M_{3,\text{hover}} \cdot \big(1 - (3s^2 - 2s^3)\big), \quad s = \text{constrain}\!\left(\frac{t - t_{\text{hold}}}{t_{\text{fade}}},\; 0,\; 1\right)$$

### 3.2 트리콥터 모드 (`PID Profile 4~6`) 비행 모드 규칙

| 조종기 모드 스위치 | 실제 적용 제어 모드 | Roll 스틱 | Pitch 스틱 | Yaw 스틱 | Throttle 스틱 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`Manual` 또는 `Angle`** *(GPS 정상)* | **`Angle` + `GPS Position Hold` (상시 자동)** | 좌우 위치 이동 *(중립 시 좌표 고정)* | 전후 위치 이동 *(서보 틸트, 중립 시 좌표 고정)* | 기수 회전 (`Yaw`) | 고도 직접 제어 |
| **`Manual` 또는 `Angle`** *(GPS 미수신 / 상실)* | **순수 `Angle` 폴백** *(OSD 경고 표시)* | 동체 `Roll` 목표각 | `Servo 1·2` 직접 전후 틸트 | 기수 회전 (`Yaw`) | 고도 직접 제어 |
| **`Horizon`** *(테스트 비행 수평 트림 전용)* | **순수 `Angle` (`GPS 강제 OFF`)** | **동체 `Roll` 수평 트림 적분** *(이동 차단)* | **`Servo 1·2` 수직 중립 트림 적분** *(이동 차단)* | 헤딩 유지 *(또는 선택적 Yaw 트림)* | 고도 직접 제어 |

> [!IMPORTANT]
> **트리콥터 GPS Position Hold 필수 센서 조건 (자력계 Mag 권장)**  
> 수직 이륙 직후 호버링 상태에서는 전진 대지속도가 `0`이므로 GPS 이동 궤적만으로 기수 방향(Heading)을 알 수 없습니다. 호버 상태에서 즉시 정확한 전후/좌우 지구좌표→기체좌표 변환을 수행하려면 **자력계(Compass/Mag) 장착 및 캘리브레이션**을 강력히 권장합니다.

---

## 4. 트리콥터 세부 믹싱 수식 및 보호 로직

```mermaid
flowchart LR
    subgraph Inputs["입력 계층 (스틱 / GPS / 센서)"]
        THR["Throttle 스틱 (T)"]
        R_CMD["Roll 스틱 / GPS Roll"]
        P_CMD["Pitch 스틱 / GPS Pitch"]
        Y_CMD["Yaw 스틱"]
        IMU["IMU (Pitch θ, Gyro ω)"]
    end

    subgraph Decoupled["2+1 분리 제어 계층"]
        ROLL_PID["Roll Angle + Gyro PID\n(M1·M2 정규화 전용)"]
        DX_GEN["전후 틸트 생성기 (δx)\n클램프: ±20°"]
        YAW_PID["Yaw Gyro PID + M3 토크 FF (δψ)\n클램프: ±10°"]
        M3_CTRL["M3 전용 0° 수평 제어기\nK_ff·T + Gate·PID(0°) - K_h·δx\n독립 클램프: [M3_idle, M3_max]"]
    end

    subgraph Outputs["출력 액추에이터"]
        M1["Motor 1 (전방 우)\nT / cos(δx) - Roll"]
        M2["Motor 2 (전방 좌)\nT / cos(δx) + Roll"]
        M3["Motor 3 (후방 꼬리)\n독립 출력 (정규화 제외)"]
        S1["Servo 1 (우 틸트)\n90° - δx + δψ (60~120°)"]
        S2["Servo 2 (좌 틸트)\n90° - δx - δψ (60~120°)"]
    end

    THR --> M1 & M2 & M3_CTRL
    R_CMD --> ROLL_PID --> M1 & M2
    P_CMD --> DX_GEN --> S1 & S2
    DX_GEN --> M3_CTRL
    Y_CMD --> YAW_PID --> S1 & S2
    IMU --> M3_CTRL --> M3
    M3_CTRL -. "K_τ · M3 반토크 FF" .-> YAW_PID
```

### 4.1 `Motor 1, 2` (전방 주익 모터 — 바이콥터 정규화 그룹)
* 공통 믹서 정규화(`motorMixRange` 및 Airmode 스로틀 보정)는 **`Motor 1, Motor 2` 두 개 모터만 대상으로 계산**합니다.
  * `Motor 1 (우측, mmix 0)`: `Throttle = 1.0`, `Roll = -1.0`, `Pitch = 0.0`, `Yaw = 0.0`
  * `Motor 2 (좌측, mmix 1)`: `Throttle = 1.0`, `Roll = +1.0`, `Pitch = 0.0`, `Yaw = 0.0`
* **(선택) 틸트 양력 손실 보상**: 전후 틸트각 $\delta_x$가 커질 때 수직 양력 성분 $\cos(\delta_x)$ 감소를 보정하기 위해 `M1, M2` 스로틀에 $1 / \cos(\delta_x)$ (최대 `+15%` 캡)를 곱할 수 있습니다 (`cos(20°) ≈ 0.94`, `cos(30°) ≈ 0.866`).

### 4.2 `Motor 3` (후방 꼬리 모터 — 독립 `0°` 수평 제어기 & 3대 보호 로직)

#### 1) 제어 수식
조종기 Pitch 스틱과 GPS 전후 목표각을 완전히 배제하고, **동체 수평 목표각을 항상 `0°` (`+ y3_level_pitch` 보정치)** 로 고정합니다 (베타플라이트 부호 규약: 기수가 들리고 꼬리가 처질 때 `pidPitch > 0` → `M3` 가속):

$$M_3 = \text{constrain}\Big(K_{\text{ff}} \cdot T + G_{\text{air}}(T) \cdot \text{PID}_{\text{pitch}}(0^\circ) - K_h \cdot \delta_x,\; M_{3,\text{idle}},\; M_{3,\text{max}}\Big)$$

* **$K_{\text{ff}} \cdot T$ (쓰로틀 비례 피드포워드)**: 후방 무게중심 상시 하중($\approx \frac{2 d_1}{d_3 \cdot r}$)을 쓰로틀 변화와 동시에 즉시 받쳐주며, 기수가 숙여졌을 때(`PID < 0`) `M3`가 줄어들 수 있는 기준 출력 여유를 만듭니다.
  * **실기 튜닝 기준**: 무풍 호버링 블랙박스 로그에서 **`pidPitch`의 `I-term` 평균이 `0` 근처가 되도록 `K_ff`를 조정**합니다 (`I > 0`이면 `K_ff` 증가, `I < 0`이면 `K_ff` 감소).
* **$\text{PID}_{\text{pitch}}(0^\circ)$**: 목표각 `0°` 기준 `Angle 오차 P` → 목표 각속도 → `Gyro Pitch P + I + D`.
  * 꼬리가 처지면(`PID > 0`) 속도를 높여 꼬리를 들어 올리고, 기수가 내려가면(`PID < 0`) 출력을 최저 속도($M_{3,\text{idle}}$)까지 낮춰 뒤쪽 무게중심으로 자연 복원되기를 기다립니다.
* **$-K_h \cdot \delta_x$ (선택 피드포워드, 초기값 `0`)**: 전방 모터 틸트 피벗이 CG보다 수직으로 높거나 낮을 때 전후 틸트($\delta_x$)가 유발하는 부수적 피치 모멘트를 선제 상쇄합니다.

#### 2) 필수 보호 로직 3가지
1. **지상 게이트 (`G_air(T)` — 이륙 전 급가속 방지)**:
   * 착륙 상태에서 기체 꼬리가 내려앉아 있으면 수평 오차 때문에 아밍 즉시 `M3`가 최대로 치솟을 수 있습니다.
   * 쓰로틀이 하단 임계치 이하(`!throttleRaised` 또는 $T < 0.05$)일 때는 $G_{\text{air}} = 0$, `Pitch I-term = 0`, $M_3 = M_{3,\text{idle}}$로 고정하고, 이륙 스로틀 구간($T \in [0.05, 0.20]$)에서 $G_{\text{air}}$를 `0.0 → 1.0`으로 선형 램프업합니다.
2. **최소 아이들 유지 ($M_{3,\text{idle}} \approx 5\% \sim 8\%$ )**:
   * 호버 중 기수가 숙여졌을 때도 `M3`를 완전 정지(`0%`)시키지 않고 최저 회전($M_{3,\text{idle}}$)을 유지하여, 다시 꼬리를 받쳐야 할 때 ESC 재기동 지연(Desync/Lag) 없이 즉각 추력이 올라오게 합니다.
3. **양방향 Anti-windup 및 포화 분리**:
   * `M3` 출력이 $M_{3,\text{idle}}$에 닿아 있는 동안에는 음(`-`)의 방향 `I-term` 적분을 멈추고, $M_{3,\text{max}}$에 닿아 있는 동안에는 양(`+`)의 방향 `I-term` 적분을 멈춥니다.
   * `M3`는 `M1, M2`의 `motorMixRange` 정규화 계산에서 완전히 제외하여 `M3` 포화가 전방 모터 스로틀/롤 제어를 간섭하지 않게 합니다.

---

### 4.3 `Servo 1, 2` (전방 틸트 서보 — 권한 배분 및 전후/Yaw 믹싱)

#### 1) 각도 정의 및 권한 배분 (Yaw Lockout 방지)
* 물리 가동 범위: **`60° ~ 120°`** (`90°` = 수직 호버링, `60°` = 전방 최대 `30°` 숙임, `120°` = 후방 최대 `30°` 젖힘).
* 최대 전진/후진 중에도 Yaw 차동 여유가 항상 남도록 `±30°` 전체 가동 폭을 다음과 같이 분리 클램핑합니다:
  * **공통 전후 틸트 명령 ($\delta_x$, 전진 `+`)**: **`±20°`** 제한 (`y3_tilt_fb_limit`, 기본 `20°`)
  * **차동 Yaw 틸트 명령 ($\delta_\psi$, 우회전 `+`)**: **`±10°`** 제한 (`y3_tilt_yaw_limit`, 기본 `10°`)

#### 2) 상태별 전후 명령 $\delta_x$ 및 차동 명령 $\delta_\psi$ 생성식
* **전후 이동 명령 ($\delta_x$)**:
  * **`Horizon` (수평 트림 모드)**: $\delta_x = \text{trim}_x$ (이동 명령 차단, 현재 트림 중립만 출력)
  * **`GPS Position Hold` 호버링 (스틱 중립)**:
    $$\delta_x = \text{constrain}\big(k_x \cdot (-\text{autopilotAngle}[\text{FD\_PITCH}]) + \text{trim}_x,\; -20^\circ,\; +20^\circ\big)$$
    *(※ 초기 스케일 $k_x \approx \frac{L}{L - d_1}$: 수평 전후 가속은 전체 중량 $W$ 중 전방 모터 분담 양력만 기울어 만드므로 롤 대비 약 `1.1~1.25배` 크게 주어야 전후/좌우 위치 고정 응답이 대칭이 됨. 부호는 벤치에서 전방 이탈 시 목표 위치로 복귀하는 방향인지 반드시 확인!)*
  * **수동 스틱 이동 중 또는 GPS 미수신 `Angle` 모드**:
    $$\delta_x = \text{constrain}\big(k_s \cdot \text{rcDeflection}[\text{PITCH}] + \text{trim}_x,\; -20^\circ,\; +20^\circ\big)$$
* **Yaw 차동 명령 ($\delta_\psi$, 우회전 `+`)**:
  $$\delta_\psi = \text{constrain}\big(K_y \cdot \text{PID}_{\text{yaw}} + K_\tau \cdot M_3,\; -10^\circ,\; +10^\circ\big)$$
  * **우회전(`Yaw +`)을 만들려면**: **좌측 모터(`M2, S2`)는 앞으로(`90° - δψ`)**, **우측 모터(`M1, S1`)는 뒤로(`90° + δψ`)** 기울어야 합니다.
  * **$K_\tau \cdot M_3$ (`M3` 반토크 피드포워드)**: `M3` 프롭 회전 반작용 토크를 선제 상쇄하며(회전 방향에 따라 부호 결정, 초기값 `0`), 잔여 오차는 `Gyro Yaw`의 `I-term`이 자동 흡수합니다.

#### 3) 최종 서보 목표 물리 각도 (`S1 = 우측`, `S2 = 좌측`)
$$\theta_{S1\text{ (우)}} = \text{constrain}\big(90^\circ - \delta_x + \delta_\psi + \Delta\theta_1,\; 60^\circ,\; 120^\circ\big)$$
$$\theta_{S2\text{ (좌)}} = \text{constrain}\big(90^\circ - \delta_x - \delta_\psi + \Delta\theta_2,\; 60^\circ,\; 120^\circ\big)$$

* **PWM 변환 시 미러 장착 주의**: 양 날개 서보 혼이 좌우 거울 대칭으로 장착되면 동일한 물리 각도 변화(`-δx`, 전방 틸트)를 만들 때 좌·우 서보의 PWM 증감 부호는 서로 반대이고, 반대로 Yaw(`±δψ`)의 PWM 증감 부호는 서로 같아집니다. `Servos` 탭(또는 `smix`)에서 **물리 각도 기준으로 계산 후 서보별 방향(Rate `±`)** 으로 맞춥니다.

---

### 4.4 트리콥터 `Horizon` = 실시간 수평 트림 모드 상세 설계

호버링 중 기체를 움직이지 않고 제자리 수평과 드리프트 영점을 정밀하게 잡기 위한 캘리브레이션 모드입니다.

1. **진입 시 제어 상태**:
   * `POS_HOLD_MODE` 강제 비활성화 (GPS 미개입, 무풍 환경에서 실시 권장).
   * 자세 제어는 순수 `ANGLE_MODE` 고정 (`Roll`과 `M3 Pitch` 모두 수평 유지).
   * 스틱의 기체 이동 명령은 `0`으로 분리하고, 데드밴드(`±5%`)를 넘는 스틱 편향량에 비례하여 **저속 연속 적분(`y3_trim_rate`, 기본 최대 `0.5 ~ 1.0 °/s`)** 으로 트림을 누적합니다 (스틱을 놓으면 해당 값 즉시 유지, 변화 중 짧은 비프음 피드백):
     $$\text{trim} \leftarrow \text{constrain}\big(\text{trim} + \text{stickDeflection} \cdot r_{\text{trim}} \cdot \Delta t,\; -\text{limit},\; +\text{limit}\big)$$
2. **축별 트림 역할 분리**:
   * **좌 / 우 (`Roll`) 스틱 → `trim_roll` (동체 롤 목표각 오프셋, 한계 `±8°`)**: 좌우 수평 표류(흐름) 제거.
   * **전 / 후 (`Pitch`) 스틱 → `trim_x` (`Servo 1, 2` 공통 수직 중립 각도 오프셋, 한계 `±8°`)**:
     * 전후 표류는 `(동체 피치 수평각 + 서보 90° 장착 중립각)`의 합으로 발생합니다. 동체 자체의 수평 기준(`y3_level_pitch` / 가속도계 수평 캘리브레이션)은 지상에서 맞추고, 비행 중 `Horizon` 모드에서의 전후 미세 흐름은 반응이 즉각적이고 역학적 손실이 없는 **틸트 서보 공통 중립각(`trim_x`)** 으로 잡는 것이 가장 직관적입니다.
3. **저장 및 리셋**:
   * 착륙 후 **디스암(Disarm) 시 변경된 트림이 있으면 자동으로 Flash(EEPROM)에 영구 저장** (또는 Configurator에서 확인/저장/0 리셋 가능).
   * 디스암 상태에서 조종기 스틱 단축키(예: 트림 리셋 커맨드) 또는 Configurator 버튼으로 언제든 `0` 초기화 가능.

---

## 5. 펌웨어 (`/home/betaflight/y3vtol`) 구현 항목 및 파라미터 요약

### 5.1 파일별 수정 범위
1. **`src/main/flight/vtol.h` & `vtol.c`**:
   * `vtolConfig_t`에 Y3 호버/천이 파라미터 추가 (`mc2fw_motor_fade_ms`, `tail_ff`, `tail_idle`, `tail_max`, `tilt_fb_limit`, `tilt_yaw_limit`, `tail_torque_ff`, `tilt_pitch_ff`, `poshold_tilt_gain`, `level_pitch`, `trim_roll`, `trim_x`, `trim_rate`).
   * `mc2fw_motor_delay_ms`(Hold) 종료 후 `mc2fw_motor_fade_ms`(Smoothstep Fade) 게인(`0.0 ~ 1.0`) 반환 함수 추가.
2. **`src/main/fc/core.c` & `rc.c`**:
   * 트리콥터 모드(`!isFixedWing()`)에서 `BOXHORIZON` 비활성 시 항상 `ANGLE_MODE` 강제 + GPS/센서 정상 및 `throttleRaised` 시 `BOXPOSHOLD` 스위치 없이도 `POS_HOLD_MODE` 자동 활성.
   * 트리콥터 + `BOXHORIZON` 활성 시 `POS_HOLD_MODE` 강제 해제, 스틱 이동 입력 차단 및 연속 적분 트림(`trim_roll`, `trim_x`) 갱신 + 디스암 시 EEPROM 저장 예약.
3. **`src/main/flight/pid.c` & `mixer.c`**:
   * 트리콥터 모드에서 `pidLevel(FD_PITCH)`의 목표각을 스틱/`autopilotAngle[FD_PITCH]`와 무관하게 `level_pitch`(`0°`)로 고정.
   * `mixTable()`에서 트리콥터일 때 공통 정규화(`motorMixRange`)를 `M1, M2`(`Roll ±1.0, Pitch 0`) 2개 모터로 한정하고, `M3`는 `K_ff·T + Gate·pidPitch - K_h·δx` 수식으로 계산 후 `[M3_idle, M3_max]` 단독 클램프 및 양방향 `I-term` Anti-windup 적용.
4. **`src/main/flight/servos.h` & `servos.c`**:
   * `INPUT_RESERVED_14` 슬롯을 `INPUT_VTOL_TILT_PITCH`(`δx`)로 활성화하여 GPS PosHold 시 `-k_x · autopilotAngle[FD_PITCH] + trim_x`, 수동 시 `stickPitch + trim_x`, Horizon 시 `trim_x`를 공급하고 `±y3_tilt_fb_limit`으로 클램프.
   * 트리콥터 `Yaw` 입력(`δψ`)에 `+ K_τ · M3` 반토크 보상을 합산하고 `±y3_tilt_yaw_limit`으로 클램프.

### 5.2 신규 / 확장 CLI 파라미터 명세 (제안)

| CLI 파라미터명 | 기본값 (단위) | 역할 설명 |
| :--- | :---: | :--- |
| `vtol_tail_ff` | `20` (`%`, `0.20`) | 쓰로틀 대비 `M3` 피드포워드 비율 $K_{\text{ff}}$ (`Pitch I-term ≈ 0` 기준 튜닝) |
| `vtol_tail_idle` | `6` (`%`) | 호버 중 `M3` 최소 아이들 유지 출력 ($M_{3,\text{idle}}$, 재기동 지연 방지) |
| `vtol_tail_max` | `100` (`%`) | `M3` 최대 출력 상한 ($M_{3,\text{max}}$) |
| `vtol_tilt_fb_limit` | `20` (`deg`) | 전후 이동 공통 틸트 최대 각도 ($\delta_x$ 한계, `90° ± 20°`) |
| `vtol_tilt_yaw_limit` | `10` (`deg`) | Yaw 차동 틸트 최대 각도 ($\delta_\psi$ 한계, 전진 중 Yaw 권한 보장) |
| `vtol_tail_torque_ff` | `0` (`%`) | `M3` 출력 비례 Yaw 서보 반토크 선제 보상 계수 ($K_\tau$) |
| `vtol_tilt_pitch_ff` | `0` (`%`) | 전후 틸트 $\delta_x$에 따른 `M3` 피치 모멘트 보상 계수 ($K_h$) |
| `vtol_poshold_tilt_gain` | `115` (`%`, `1.15`) | GPS PosHold 전후 가속 스케일 $k_x \approx L / (L - d_1)$ |
| `vtol_level_pitch` | `0` (`0.1 deg`) | 트리콥터 동체 목표 피치 수평 기준각 오프셋 |
| `vtol_trim_roll` / `vtol_trim_tilt` | `0` (`0.1 deg`) | `Horizon` 수평 트림 모드에서 저장되는 롤 / 전후 틸트 영점 오프셋 |
| `vtol_mc2fw_motor_delay_ms` | `1200` (`ms`) | *(기존)* 비행기 전환 후 `M3` 수평 제어를 100% 유지하는 Hold 시간 |
| `vtol_mc2fw_motor_fade_ms` | `800` (`ms`) | *(신규)* Hold 종료 후 `M3` 출력을 부드럽게 `0`으로 줄이는 Fade-out 시간 |

---

## 6. 단계별 실기 검증 및 안전 시험 순서

1. **STEP 1 — 무프롭(Props Off) 벤치 방향·각도 검증**
   * 모터 번호(`M1=전방 우`, `M2=전방 좌`, `M3=꼬리`) 및 `M1/M2` 역회전(반토크 상쇄) 확인.
   * 각도기로 `Servo 1, 2`의 비행기 `0°`, 호버 중립 `90°`, 전진 `60°`, 후진 `120°` 물리 각도와 좌우 대칭 부호 확인.
   * 기체를 손으로 기울여 응답 부호 검증:
     * 꼬리를 아래로 내림 → **`M3` 가속** / 기수를 아래로 내림 → **`M3` 최저(`Idle`)로 감속**
     * 우측 날개를 아래로 기울임 → **`M1(우)` 가속, `M2(좌)` 감속**
     * 기수를 우측(시계 방향)으로 돌림 → 좌회전 복원을 위해 **`S1(우)` 전방, `S2(좌)` 후방** 틸트
2. **STEP 2 — 기하 치수(`W, d1, d3`) 및 추력비 실측 → 초기 `vtol_tail_ff` 산출**
   * 앞 모터 축~CG 거리($d_1$), CG~꼬리 모터 거리($d_3$) 실측 후 $K_{\text{ff}} \approx \frac{2 d_1}{d_3 \cdot r}$ 초기값 입력 (`M3` 최대 추력은 필요 호버 추력의 **2.5배 이상 여유** 권장).
3. **STEP 3 — 테더(줄 고정) 저고도 부양 & `M3` 피치 루프 튜닝**
   * 지상 저스로틀에서 `M3`가 치솟지 않는지(Ground Gate) 먼저 확인 후 부양.
   * 블랙박스 로그를 확인하여 호버 중 **`Pitch I-term` 평균이 `0` 근처가 되도록 `vtol_tail_ff` 미세 보정** 후 `PID Profile 4`의 Pitch P/D 감쇠 튜닝.
4. **STEP 4 — `Horizon` 수평 트림 모드로 무풍 제자리 영점 확정**
   * 무풍 상태에서 `Horizon` 모드로 호버링하며 좌우 흐름은 `Roll` 스틱으로, 전후 흐름은 `Pitch` 스틱으로 잡아 완전 정지 상태를 만든 뒤 착륙·디스암하여 트림 저장.
5. **STEP 5 — `GPS Position Hold` 진입 검증**
   * 자력계(Mag) 헤딩과 GPS Fix 확인 후 호버링에서 스틱 중립 위치 고정 확인 (이상 거동 시 즉시 `Horizon` 스위치로 전환해 GPS 개입을 끊을 수 있도록 대기).
   * 특히 전후 위치 보정 방향(`autopilotAngle[PITCH]` 부호)이 반대로 되어 이탈하지 않는지 첫 진입 시 즉시 확인.
6. **STEP 6 — 비행기 모드 단독 비행 및 `Hold / Fade` 타이밍 확인**
   * 충분한 안전 고도에서 트리콥터 → 비행기 전환 시 꼬리 처짐 없이 가속되는 `mc2fw_motor_delay_ms`(Hold)와 `mc2fw_motor_fade_ms`(Fade) 값을 확정.

---

## 7. 설정기 (`/home/betaflight/configurator`) 수정·삭제·추가 작업 계획

### 7.1 수정해야 할 항목 (Modify)
1. **`ServosTab.vue` & `useCliPassthrough.js` — 전후 틸트 서보 소스 활성화 및 기본 `smix` 반영**
   * `ServosTab.vue`의 `INPUT_SOURCES`에서 미사용 `14: "Bird Flap"`을 **`14: "VTOL Tilt Pitch (전후 이동)"`** 으로 변경.
   * `useCliPassthrough.js`의 `getBuiltinServoMixerRules(MIXER_TRI, true)` 기본 규칙을 `Servo 1, 2`의 **`VTOL Tilt Pitch` + `Stab Yaw` 4규칙**으로 업데이트.
2. **`MotorMixerPanel.vue` & `useCliPassthrough.js` — `M1/M2` 바이콥터화 및 `M3` 독립 루프 표시**
   * 트리콥터 기본 `mmix`를 `M1(1.0, -1.0, 0, 0)`, `M2(1.0, +1.0, 0, 0)`으로 갱신.
   * `Motor 3` 행에는 일반 `mmix` 편집 대신 **"독립 0° 수평 제어 (`vtol_tail_ff` + Pitch PID, 정규화 분리)"** 상태 배지를 표시해 사용자가 잘못된 `mmix` 값을 넣어 정규화가 섞이는 실수를 방지.
3. **`AuxiliaryTab.vue` (Modes 탭) — 트리콥터 전용 모드 의미 안내**
   * 트리콥터 프로파일 활성 시 `ANGLE` 박스에 **"상시 자동 활성 (+ GPS PosHold 자동 연동)"**, `HORIZON` 박스에 **"트리콥터 전용: 실시간 수평 트림 모드 (GPS OFF)"** 배지/툴팁 표시.
4. **`VirtualFC.js` — 가상 FC 테스트 프로파일 동기화**
   * 신규 `vtol_*` CLI 파라미터 및 트리콥터 기본 `mmix`/`smix`를 가상 디바이스에 반영.

### 7.2 없애거나 숨겨야 할 항목 (Remove / Hide)
1. **`MotorsTab.vue` — Y3 VTOL 연결 시 타 기체 믹서 오선택 차단 및 `3D` 박스 숨김**
   * Y3 펌웨어(`isY3Vtol`) 연결 시 기체 드롭다운에서 `Bicopter`, `Quad X` 등 타 기체 변경을 잠그고 현재 프로파일 기체(`Airplane` / `Tricopter`)만 표시.
   * 사용하지 않는 **`3D` 모드 설정 박스** 숨김.
2. **`ServosTab.vue` — 레거시 `"Bird Flap"` 라벨 제거** (`VTOL Tilt Pitch`로 대체).
3. **`AuxiliaryTab.vue` — 불필요 멀티콥터 특수 모드 숨김**
   * Y3 기체에서 쓸 수 없는 `FLIP OVER AFTER CRASH (터틀모드)`, `ACRO TRAINER`, `LAUNCH CONTROL` 행을 숨기고, 트리콥터에서 자동 작동하는 `POS HOLD` 중복 할당 혼선을 줄이는 안내 표시.

### 7.3 새로 추가해야 할 항목 (Add)
1. **Y3 트리콥터 호버 튜닝 카드 추가** (`TransitionTuningTab.vue` 확장 또는 별도 섹션)
   * **`M3` 꼬리 수평 제어 그룹**: `M3 쓰로틀 피드포워드 (vtol_tail_ff %)`, `M3 최소 아이들 (vtol_tail_idle %)`, `M3 최대 출력 (vtol_tail_max %)`, `동체 목표 수평각 (vtol_level_pitch)`
   * **틸트 권한 및 보상 그룹**: `전후 최대 틸트각 (vtol_tilt_fb_limit °)`, `Yaw 최대 차동각 (vtol_tilt_yaw_limit °)`, `PosHold 전후 스케일 (vtol_poshold_tilt_gain %)`, `M3 반토크 Yaw 보상 (vtol_tail_torque_ff %)`
2. **`TransitionTuningTab.vue` — `M3` 감쇠(`Fade-out`) 시간 입력 추가**
   * 기존 `mc2fw_motor_delay_ms`(M3 유지 시간) 바로 아래에 **`mc2fw_motor_fade_ms` (M3 서서히 감속 시간, `0~3000 ms`)** 입력 필드를 추가.
3. **`Horizon` 수평 트림 현황 및 리셋/저장 위젯 (`SetupTab.vue` 또는 `ServosTab.vue`)**
   * 비행 중 `Horizon` 모드로 누적된 **`vtol_trim_roll` (롤 수평 트림)** 과 **`vtol_trim_tilt` (전후 틸트 중립 트림)** 현재 수치를 표시하고, 원클릭 `0 초기화` 및 `저장` 버튼 제공.
