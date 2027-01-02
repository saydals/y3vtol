# Y3 VTOL 포지션 홀드 블랙박스 · 디버그(`POS_HOLD`) 레퍼런스

> 기준 커밋: `ff71f2e` (`feat(blackbox): add POS_HOLD debug mode and extend default Y3 VTOL blackbox fields`)  
> 목적: 블랙박스 로그를 바탕으로 오프라인 **2D 칼만필터(INS+GPS 융합)**, **도플러 속도 융합**, **LPF(PT1/PT2/Biquad) 위상 지연·노이즈 분석**을 수행하기 위한 필드 정의 및 좌표계 기준 문서.

---

## 1. CLI 설정

```text
set debug_mode = POS_HOLD
save
```

> 기본 블랙박스 확장 필드(`attitude`, `servo[0..7]`, `GPS_hAcc/sAcc`, VTOL 모터 수 고정)는 `debug_mode`와 무관하게 **항상 자동 기록**됩니다.

---

## 2. `POS_HOLD` 디버그 채널 (`debug[0..7]`)

| 채널 | 이름 | 단위 | 부호 / 좌표계 기준 | 갱신 위치 · 주기 |
|---|---|---|---|---|
| `debug[0]` | `distEast` | `cm` | `target - current` (+East, ENU) | [autopilot.c](file:///home/betaflight/y3vtol/src/main/flight/autopilot.c) (GPS 갱신 시 계산, 100Hz 기록) |
| `debug[1]` | `distNorth` | `cm` | `target - current` (+North, ENU) | [autopilot.c](file:///home/betaflight/y3vtol/src/main/flight/autopilot.c) (GPS 갱신 시 계산, 100Hz 기록) |
| `debug[2]` | `velFiltEast` | `cm/s` | 기체 이동 속도 (+East, ENU) | [autopilot.c](file:///home/betaflight/y3vtol/src/main/flight/autopilot.c) (위치 미분 + PT1 필터, `-velocityFiltered`) |
| `debug[3]` | `velFiltNorth` | `cm/s` | 기체 이동 속도 (+North, ENU) | [autopilot.c](file:///home/betaflight/y3vtol/src/main/flight/autopilot.c) (위치 미분 + PT1 필터, `-velocityFiltered`) |
| `debug[4]` | `accEarthEast` | `cm/s²` | `rMat` 회전 + 중력 제거 선형가속도 (+East, ENU) | [imu.c](file:///home/betaflight/y3vtol/src/main/flight/imu.c) (IMU 갱신 주기 상시 기록) |
| `debug[5]` | `accEarthNorth` | `cm/s²` | `rMat` 회전 + 중력 제거 선형가속도 (+North, ENU) | [imu.c](file:///home/betaflight/y3vtol/src/main/flight/imu.c) (IMU 갱신 주기 상시 기록) |
| `debug[6]` | `cmdRoll` | `0.1°` | 최종 롤 목표각 (`autopilotAngle[AI_ROLL] × 10`) | [autopilot.c](file:///home/betaflight/y3vtol/src/main/flight/autopilot.c) (100Hz PT3 업샘플링 출력) |
| `debug[7]` | `cmdPitch` | `0.1°` | 최종 전후 목표각 (`autopilotAngle[AI_PITCH] × 10`) | [autopilot.c](file:///home/betaflight/y3vtol/src/main/flight/autopilot.c) (100Hz PT3 업샘플링 출력) |

### 주의사항 (부호 및 범위)
- **속도/가속도 부호 통일**: `debug[2..3]`, `debug[4..5]`는 모두 기체 이동 기준 **ENU (`+East`, `+North`)** 입니다.
  - 블랙박스 `GPS_velned[1]`(East, `cm/s`) ↔ `debug[2]` ↔ `∫ debug[4] dt` 직접 비교 가능
  - 블랙박스 `GPS_velned[0]`(North, `cm/s`) ↔ `debug[3]` ↔ `∫ debug[5] dt` 직접 비교 가능
- **위치 오차 부호**: `debug[0..1]`은 `GPS_distance2d(current, target)` 결과이므로 `target - current` 방향입니다. (기체가 목표점보다 동쪽에 있으면 `debug[0] < 0`)
- **클램프 범위**:
  - `debug[0..5]`: `[-32000, +32000]` (`int16_t`)
  - `debug[6..7]`: `[-1800, +1800]` (`±180.0°`)
- **비활성 시 0 초기화**: `autopilotZeroAngle()` 호출 시 `debug[0..3]`, `debug[6..7]`은 `0`으로 리셋되며, 지구좌표 가속도 `debug[4..5]`는 `POS_HOLD` 비활성 구간에도 IMU가 살아 있으면 계속 기록됩니다.

---

## 3. 지구좌표 선형가속도 계산식 (`imu.c`)

Betaflight의 `rMat`은 Body Frame(`X=Forward, Y=Left, Z=Up`)을 Earth Frame NWU(`X=North, Y=West, Z=Up`)로 회전합니다. 정지 상태에서 임의의 기울기 자세일 때 비력(specific force) 벡터 `rMat * accADC = (0, 0, +acc_1G)`이므로, 수평(X/Y) 성분은 중력이 자동 상쇄됩니다.

```c
const float accScaleCmSS = 980.665f * acc.dev.acc_1G_rec;
const float accNorthCmSS = (rMat[0][0] * ax + rMat[0][1] * ay + rMat[0][2] * az) * accScaleCmSS;
const float accEastCmSS  = -(rMat[1][0] * ax + rMat[1][1] * ay + rMat[1][2] * az) * accScaleCmSS;
```

- `acc_1G`: [blackbox.c](file:///home/betaflight/y3vtol/src/main/blackbox/blackbox.c) 헤더 `H acc_1G:...`에 기록됨
- `accEastCmSS`는 NWU의 West 성분에 `-1`을 곱해 ENU `+East`로 변환됨

---

## 4. 기본 블랙박스 확장 필드 (`blackbox.c` / `blackbox_fielddefs.h`)

### A. 메인 프레임 (`I` / `P` 프레임)
| 필드 | 단위 | 조건 | 설명 |
|---|---|---|---|
| `attitude[0]` | `0.1°` | `ACC` | 실제 기체 롤 각도 (`attitude.raw[0]`) |
| `attitude[1]` | `0.1°` | `ACC` | 실제 기체 피치 각도 (`attitude.raw[1]`) |
| `attitude[2]` | `0.1°` | `ACC` | 실제 기체 헤딩/요 각도 (`attitude.raw[2]`, `0..3599`) |
| `servo[0..7]` | `µs` | `SERVOS` | 전체 서보 출력 상시 기록 (`S1/S2` 틸트 서보 + 비행기 조종면) |
| `motor[0..N-1]` | DShot/PWM | `MOTOR` | 로그 시작 시점 `getVtolHardwareMotorCount()`(기본 3모터)로 고정 캐싱 |

- **수정된 기존 문제**: 기존에는 `getMotorCount()`를 매 프레임 호출해 트리콥터(3모터)↔비행기(2모터) 전환 시 블랙박스 프레임 길이가 어긋나거나 `motor[2]`(M3)가 누락되는 문제가 있었음.

### B. GPS 프레임 (`G` 프레임)
| 필드 | 단위 | 설명 |
|---|---|---|
| `GPS_coord[0..1]` | `deg × 1e-7` | 위도/경도 (Home 기준 차분) |
| `GPS_velned[0..2]` | `cm/s` | 도플러 속도 (`velN`, `velE`, `velD`) |
| `GPS_time` | `ms` | GPS 시각 (msToW) |
| `GPS_hAcc` | `mm` | U-blox NAV-PVT 수평 위치 정확도 추정치 |
| `GPS_sAcc` | `mm/s` | U-blox NAV-PVT 속도 정확도 추정치 |

- **수정된 기존 문제**: 기존에는 `lat`/`lon`/`numSat`가 바뀔 때만 `G` 프레임을 써서 정지 호버링 중 도플러 속도만 바뀐 10Hz 패킷이 누락되었음. `gpsSol.time != gpsHistory.GPS_time` 조건을 추가해 모든 GPS 패킷이 누락 없이 기록되도록 수정함.

---

## 5. 오프라인 필터 설계 시 활용 체크리스트

1. **가속도계 바이어스 · 진동 노이즈 측정**
   - 정지 및 제자리 호버링 구간의 `debug[4]`, `debug[5]` 평균(바이어스)과 표준편차(`Q` / 프로세스 노이즈 공분산 기준) 계산
   - FFT로 기체 진동 대역과 제어 대역(0.5~5Hz) 분리 확인
2. **GPS 위치/속도 노이즈 공분산 (`R`) 산출**
   - 정지 상태에서 `GPS_coord` 분산 및 `GPS_hAcc` 분포 비교 (`σ_pos ≈ GPS_hAcc / 10 [cm]`)
   - `GPS_velned[0..1]` 분산 및 `GPS_sAcc` 분포 비교 (`σ_vel ≈ GPS_sAcc / 10 [cm/s]`)
3. **현행 필터 vs 도플러 속도 vs 칼만필터 지연 비교**
   - 현행 `debug[2..3]`(위치 미분 + PT1)와 `GPS_velned[1,0]`(도플러) 사이의 위상 지연(ms) 및 노이즈 RMS 비교
   - 입력 `u = [accEast, accNorth]`, 관측 `z = [posEast, posNorth, velEast, velNorth]`로 4상태(`p, v`) 또는 6상태(`p, v, a_bias`) 2D 칼만필터를 오프라인 시뮬레이션
4. **제어 루프 응답 · 틸트 서보 지연 확인**
   - `debug[6..7]`(명령 각도) → `attitude[0..1]`(실제 기체 각도) 및 `servo[0..1]`(S1/S2 틸트 서보) 추종 지연 측정

---

## 6. 관련 소스 파일

- [src/main/build/debug.h](file:///home/betaflight/y3vtol/src/main/build/debug.h)
- [src/main/build/debug.c](file:///home/betaflight/y3vtol/src/main/build/debug.c)
- [src/main/flight/autopilot.c](file:///home/betaflight/y3vtol/src/main/flight/autopilot.c)
- [src/main/flight/imu.c](file:///home/betaflight/y3vtol/src/main/flight/imu.c)
- [src/main/blackbox/blackbox.c](file:///home/betaflight/y3vtol/src/main/blackbox/blackbox.c)
- [src/main/blackbox/blackbox_fielddefs.h](file:///home/betaflight/y3vtol/src/main/blackbox/blackbox_fielddefs.h)
