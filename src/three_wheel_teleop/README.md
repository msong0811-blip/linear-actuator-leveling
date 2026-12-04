# 3륜 차량 WASD 주행 및 능동 서스펜션 제어 (Pico W + 200mm DC 리니어 액추에이터)

Dynamixel `XD540-T270-R` 4축(전륜 구동/조향 + 후륜 좌/우 구동) 주행과 **Raspberry Pi Pico W + Cytron MDD10A + AS5600 자기 엔코더 + EBIMU-9DOFV5** 기반 `200 mm` DC 리니어 액추에이터 능동 수평유지 제어를 통합한 Mac GUI + Jetson 워커 패키지입니다.

## 주요 아키텍처 및 최근 업데이트 (2026-12-04)

- **하드웨어 마이그레이션**: 기존 Arduino Uno + 70 mm 스텝모터 → **Raspberry Pi Pico W (MicroPython Raw REPL) + Cytron MDD10A + 200 mm DC 리니어 액추에이터 (`35.2 mm/s`, `7144.5125 counts/mm`) + AS5600 I2C(400 kHz) + EBIMU UART1 패스스루**
- **100 Hz IMU 동기화 외부 자세 제어 루프 (`run.py`, `controller.py`)**:
  - 기존 `50 Hz (20 ms)` 고정 주기 → EBIMU `100 Hz` 패킷 도착 즉시 제어(`5~15 ms`)로 단축
  - `save()`/`trace.flush()` I/O 지연을 제어 송신 뒤로 미루고 일시적 타이밍 지터 보호 추가
- **AS5600 기반 내부 속도 폐루프 (`pico_actuator.py`)**:
  - Pico 내부 `100 Hz (10 ms)` `FF + PI` 속도 제어기(`kp_vel=160.0`, `ki_vel=1800.0`, EMA `alpha=0.15`, 비대칭 적분 제한 `[-6000, +14000]`)로 상승/하강 하중 비대칭 보상 및 자석 1회전 왜곡 필터링
  - `AUTO_HOME` 하단 엔드스톱 접촉(`homing_stall_allowed`) 및 `estimated` 모드에서는 자동으로 `VELCL,0` 전환
  - `400 kHz` I2C 전환 + `mag >= 10` 및 프로브 구간 `i2c_delta` 판정으로 EMI 일시 오류 시 영구 폴백 방지
- **실기 3라운드 튜닝 완료 최적 게인 (`pid_config.json`)**:
  - `Kp = 28.0`, `Ki = 0.0`, `Kd = 1.8`, `Deadband = 0.12°`, `Gain Scheduling = ON` (`gs_k_ref=0.1734`, `gs_slope=0.000342`, `gs_pos_ref=3.83`)
  - 실측 성능 (`±0.6°` 미소각 / `±1.5°` 대각): 상승 `0.23~0.38 s`, 미소각 정착 `0.46~0.50 s`, 정착 후 흔들림 `0.01~0.05°`, 테스트 전 구간 `i2c_err=0`

## 디렉터리 구성

| 경로 | 설명 |
|---|---|
| `mac_gui/three_wheel_wasd.py` | Mac Tkinter 통합 주행 + 서스펜션 GUI (WASD 주행, 자동 캘리브레이션, 피드백 모드 선택, 실시간 기울기/PID 표시) |
| `mac_gui/suspension_pid_tuner.py` | Mac Tkinter 서스펜션 단독 PID 튜닝 GUI (실시간 그래프, 스텝 테스트, AI 자동 튜닝, 위치별 감도 `k'(x)` 스캔) |
| `jetson/jetson_worker.py` | Jetson 측 Dynamixel `GroupSyncWrite`/`GroupSyncRead`(`2000000 bps`) 주행 워커 및 서스펜션 브리지 |
| `jetson/suspension_pid_worker.py` | 서스펜션 단독 연결/점검(`--check`) 및 PID 튜닝 IPC 워커 |
| `jetson/three_wheel_calibration_20261127.json` | 4모터 ID(`1~4`), 방향, 조향 중심(`3074`), 앞/뒤 바퀴 직경비(`260 mm : 120 mm = 2.167x`) 캘리브레이션 |
| `jetson/suspension/pico_actuator.py` | Pico W MicroPython 펌웨어(`PICO_SUSP_SCRIPT`) 및 호스트 드라이버 (`VELCL` 내부 속도 PI, AS5600 `AUTO_FB`, UART1 IMU 패스스루) |
| `jetson/suspension/controller.py` | `200 mm` 행정, PID + Gain Scheduling, `0.8°` 고속/정밀 2단 제어기 (`50 Hz`/`100 Hz` 검증 포함) |
| `jetson/suspension/run.py` | 100 Hz IMU 동기화 메인 제어 루프, 3단계 자동 캘리브레이션(`AUTO_HOME`), 파일 기반 IPC 및 `trace.csv` 로깅 |
| `jetson/suspension/calibration.py` | `200 mm` 액추에이터 행정 경계 검증 |

## 오프라인 단위 검사

```sh
python3 src/three_wheel_teleop/jetson/suspension/controller.py
python3 src/three_wheel_teleop/jetson/suspension/calibration.py
```
