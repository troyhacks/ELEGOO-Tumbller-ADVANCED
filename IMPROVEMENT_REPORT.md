# Tumbller V1.1 Balancing Robot Control Architecture Improvements Report

## 1. 개요 (Overview)
본 문서는 ELEGOO Tumbller V1.1 2륜 자이로 밸런싱 로봇의 시스템 식별(System Identification), 물리 시뮬레이션 구축, 제어 파라미터 통합 관리, 펌웨어 알고리즘 리팩토링 및 튜닝 결과를 종합 정리한 최종 보고서입니다.

제조사의 기존 코드베이스에서 발견된 구조적 결함(40ms 속도 루프 서브샘플링으로 인한 인코더 데이터 87.5% 유실, 위상 지연, 하드코딩 매직 넘버, 동적 오프셋 발산 버그 등)을 근본적으로 보정하였으며, 모터 응답 특성을 실험 데이터 기반으로 투명하게 정량화하여 200Hz 고속 동기 제어 파이프라인으로 리팩토링하였습니다.

---

## 2. 주요 하드웨어 제약사항 및 시스템 발견점 (Hardware Discoveries)

1. **1채널 단방향 인코더 한계 및 방향 추정**:
   * 모터 인코더 커넥터는 6핀 배열이나, MCU(ATmega328P) 핀 자원 제약으로 인해 B상 인코더 신호가 연결되어 있지 않습니다(NC).
   * 이에 따라 인코더 펄스는 부호 없는 순수 카운트만 전달하므로, 펌웨어 제어 루프에서 이전 주기의 모터 PWM 출력 부호를 기준으로 인코더 펄스의 물리적 이동 방향을 역추정하여 반영해야 합니다.
2. **Timer & MCU 자원 한계와 제어 주기 최적화**:
   * ATmega328P 8비트 MCU 자원 한계 속에서 IMU(MPU6050) 읽기, Complementary Filter 연산, PID 제어, 인코더 ISR 처리가 5ms(200Hz) 이내에 정확히 완수되도록 지터(Jitter)를 최소화했습니다.

---

## 3. 제조사 원본 코드 대비 주요 수정 및 개선 사항 (Key Fixes vs Stock Code)

| 구분 | 제조사 기존 코드 (Stock Code) | 개선된 펌웨어 (Refactored Firmware) | 개선 효과 및 상세 설명 |
| :--- | :--- | :--- | :--- |
| **파라미터 관리** | C++ 파일 전반에 매직 넘버 하드코딩 | **`robot_params.json` 단일 진실 공급원 (SSOT)** | 파라미터 일원화 및 `sync_params.py`를 통해 C++ `constexpr` 헤더 자동 생성 |
| **속도 제어 주기** | 25Hz (40ms 서브샘플링) | **200Hz (5ms) 동기 수집 + 25Hz 처리** | 40ms 위상 지연(Phase Lag) 전면 제거, 5ms마다 펄스 전수 수집으로 앨리어싱 차단 |
| **인코더 수집률** | 40ms 중 마지막 5ms 펄스만 사용 (87.5% 유실) | **매 5ms 틱 100% 전수 누적 수집** | 이동평균 필터(`SPEED_EMA_ALPHA = 0.30`)와 조합하여 노이즈 없는 정밀 피드백 달성 |
| **속도 적분기** | 고정 적분기 (Low-freq Drift / 쏠림 유발) | **반비례 감쇠 게이트 (Continuous Inverse Proportional Gate)** | 속도 오차 크기에 반비례하여 누산 감쇠율을 제어. 평지 정치 시에는 1.0(순수 적분)에 수렴해 직립 유지력을 높이고, 외력 밀림이나 공중 부양으로 오차가 커질 땐 누산 메모리를 즉각 소멸시켜 쏠림 및 모터 윈드업 현상을 차단 |
| **평형점 데드존** | 불연속 하드 데드존 또는 미적용 (Micro-chatter) | **소프트 데드존 + Gyro Dynamic Bypass** | 평형점 근처 미세 진동 차단 및 외력 충격 시(`GYRO_BYPASS_DPS = 60.0`) 100% 토크 즉시 해제 |
| **부팅 킥업 LED** | 부팅 시 로봇이 누워있을 경우 무색 LED 노출 버그 | **`MODE_STANDBY` 초기화 및 Safety FSM 개선** | 부팅 즉시 센서 상태 감지 후 빨간색 LED 경고 점등 및 1.5초 후 안전 자동 킥업 |
| **모듈화 구조** | 단일 스케치 파일에 모든 로직 혼재 | **모듈별 독립 클래스 분리** | PID, ADRC, IMU, Motor, Sensors, RobotController 분리로 유지보수성 극대화 |

---

## 4. 시스템 식별(SysId) 및 물리 시뮬레이션 툴체인 (SysId & Simulation Toolchain)

### 4.1 모터 시스템 식별 (Motor SysId)
* **스윕 테스트 펌웨어 (`MODE_SYSID`)**: 키보드 `m` 명령어를 통해 3초간 1.5주기 사인파 스윕($0 \rightarrow 255 \rightarrow 0 \rightarrow -255 \rightarrow 0 \rightarrow 255 \rightarrow 0$) 오픈루프 구동 수행 (`safetyCheck` 인터럽트 우회).
* **데이터 분석기 (`sysid_analyzer.py`)**: 4상한(양/음 방향 Breakaway & Stop PWM) 데드존 분리 추출 및 과도 응답 트리밍 분석.
* **실측 파라미터**:
  - 정상 상태 이득 ($K_e$): **$11.82 \text{ Ticks/sec per PWM}$** (약 250 RPM)
  - 기계적 무부하 데드존: **$\pm 4 \text{ PWM}$**
  - 위상 지연: MCU 제어 주기(5ms) 대비 모터 응답 속도가 충분히 높아 0ms로 도출.

### 4.2 물리 시뮬레이터 & 옵티마이저 (`simulator.py` & `optimizer.py`)
* **`simulator.py`**: 식별된 $K_e$ (11.82), 역기전력 계수(`MOTOR_BACK_EMF`), 섀시 무게중심 높이(34.7mm), 바퀴 반지름(33.8mm)을 반영한 비선형 2륜 역팬듈럼 물리 엔진 구축.
* **`optimizer.py`**: Differential Evolution 알고리즘 기반으로 배터리 전압 변화(6.5V ~ 8.4V), 경사면(-3° ~ +3°), 오프셋 오차, 자이로 노이즈 및 PWM high-frequency jitter(발진 페널티)를 합성하여 파라미터 강건성을 수학적으로 검증.

### 4.3 불연속 데드존 피드포워드 연구 및 제거 교훈
* **연구 시도**: 식별된 데드존 $\pm 4 \text{ PWM}$을 제어기 출력 부근에서 직렬 가산하는 Bang-Bang 피드포워드를 실험 적용.
* **실험 결과**: 0점 교차 시 $8 \text{ PWM}$의 불연속 단계 점프가 발생하여, 200Hz 각속도 D항 및 속도 적분기와 결합하면서 고주파 진동(Limit Cycle) 및 속도 적분 폭주(Drift/전복)를 유발함을 확인.
* **최종 결론**: 비선형 강제 주입을 완전히 제거하고 연속형 순수 PID 병렬 구조로 복원하여 완벽한 미세 밸런싱 및 강한 제동력을 확보.

---

## 5. 시스템 아키텍처 및 파이프라인 (System Architecture)

```text
c:\Users\ms338\PROJECT\ELEGOO Tumbller V1.1
├── robot_params.json           // [SSOT] 전역 시스템 파라미터 정의 파일
├── README.md                   // 프로젝트 개요 및 빌드 가이드
├── firmware/                   # 펌웨어 관련 코드 모음
│   ├── platformio/             # PlatformIO 기반 메인 프로젝트
│   │   ├── src/
│   │   ├── include/
│   │   │   ├── RobotParams.h   // [AUTO-GENERATED] C++ 파라미터 헤더
│   │   │   ├── PIDController.h // 200Hz Cascade PID + 반비례 게이트
│   │   │   └── ...
│   │   └── platformio.ini
│   └── arduino_ide/            # Arduino IDE 스케치 폴더 (Tumbller_V1)
│
├── original_code/              # 제조사 순정 펌웨어 소스 (참조용)
│   └── Tumbller_Code_20240301/
│
├── tools/                      # 분석 및 파라미터 동기화 Python 유틸리티
│   ├── monitor.py              # 실시간 텔레메트리 모니터
│   ├── sync_params.py          # robot_params.json -> C++ 헤더 동기화기
│   ├── pio2ino.py              # PlatformIO -> Arduino IDE 변환 유틸
│   ├── sysid_analyzer.py       # 모터 시스템 식별 분석기
│   └── simulator.py            # 물리 시뮬레이터
│
├── docs/                       # 매뉴얼 및 하드웨어 명세서
│   ├── manuals/
│   └── hardware/
│       └── HARDWARE_SPECS_AND_PINMAP.md
│
└── telemetry/                  # 로그 데이터 및 시각화 결과물
    ├── logs/
    └── plots/
```

---

## 6. 최종 튜닝 파라미터 (Final Validated Parameters)

`robot_params.json`에 정의되고 실기기 테스트를 거쳐 확정된 최종 제어 파라미터입니다.

```json
{
  "physical": {
    "mass_kg": 0.35,
    "wheel_radius_m": 0.033,
    "center_of_mass_height_m": 0.06,
    "v_ref_volts": 7.4,
    "v_max_volts": 8.4,
    "v_min_volts": 6.0,
    "motor_deadzone_pwm": 4
  },
  "timing": {
    "control_loop_hz": 200,
    "speed_loop_divider": 8,
    "telemetry_rate_hz": 10,
    "boot_kickup_delay_ms": 1500
  },
  "balance_pid": {
    "kp_balance": 55.0,
    "ki_balance": 0.0,
    "kd_balance": 1.10,
    "target_angle_deg": -1.15,
    "dead_band_deg": 0.5,
    "gyro_bypass_dps": 60.0
  },
  "speed_pi": {
    "kp_speed": 10.0,
    "ki_speed": 0.26,
    "speed_scale": 1.0,
    "speed_deadband": 0.05,
    "speed_ema_alpha": 0.30,
    "integral_decay": 0.99,
    "integral_clamp": 3000.0,
    "speed_loop_enabled": true
  },
  "yaw_pd": {
    "kp_turn": 2.5,
    "kd_turn": 0.5
  },
  "safety": {
    "max_tilt_deg": 25.0,
    "max_pwm": 255
  }
}
```

---

## 7. 운용 및 유지보수 가이드라인 (Operating Guide)

1. **파라미터 수정 방법**:
   - 코드를 직접 수정하지 않고, 최상위 `robot_params.json` 파일에서 값을 변경합니다.
   - 파워쉘 터미널에서 `python tools/sync_params.py` 실행 시 PlatformIO와 Arduino IDE 헤더가 즉시 자동 업데이트됩니다.
2. **펌웨어 빌드 및 업로드**:
   - `python tools/sync_params.py ; cd firmware/platformio ; platformio run -t upload ; cd ../.. ; python tools/pio2ino.py` 명령으로 원스톱 동기화 및 펌웨어 플래싱이 가능합니다.
3. **평형 오프셋 재캘리브레이션**:
   - 시리얼 모니터(115200 baud) 연결 후 로봇을 수직으로 바르게 세운 상태에서 `c` 키를 누르면 직립 영점이 재계산되어 EEPROM에 안전하게 보관됩니다.
