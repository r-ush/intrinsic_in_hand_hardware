# DYNAMIXEL XM430 × 4 손가락 굴리기 제어 정리

> 작성일 2026-11-12 · 프로젝트 폴더 `~/kotaiho/in_hand_project/`
> 2-DOF 손가락 2개(모터 4개)를 Python으로 제어하고, 손가락 굴리기 플래너(`workspaceV3.html`) 경로를 시뮬레이션과 실제 모터로 재생하기까지의 과정과 코드

---

## 0. 한눈에 보기

| 항목 | 내용 |
|---|---|
| 모터 | XM430 × 4 (ID1·ID3 = **W210**, ID2·ID4 = **W350**), RS-485, Protocol 2.0 |
| 통신 | U2D2 → U2D2 Power Hub → 모터, `/dev/ttyUSB0`, **57600 bps** |
| 전원 | 12.0 V (허브 DC 잭) |
| 환경 | Ubuntu, Python 3.10, `dynamixel-sdk` 4.1.0, matplotlib 3.9, Node.js 20 (테스트용) |
| 관절 매핑 | **ID1 = 왼손 θ₁, ID2 = 왼손 θ₂, ID3 = 오른손 θ₁, ID4 = 오른손 θ₂** |
| 각도 기준 | θ = 0 : 손가락을 편 자세, θ > 0 : 상대 손가락 쪽으로 굽힘 |
| 제어 모드 | Current-based Position (5) — 멀티턴 + 전류(힘) 제한 |
| 결과 | 플래너 경로 30초 재생, 계획 대비 **최대 오차 0.8 ~ 1.7°** |

### 진행 순서

1. 모터 4개 연결 → ID 중복 해결 → 4개 동시 구동
2. 모터별 각도·속도 지정 (`move_angles.py`)
3. 손가락 관절 단위 제어 (`finger_hw.py`, `finger_calibrate.py`, `finger_joint.py`)
4. 플래너 경로 저장 → 시뮬레이션 / 실제 모터 재생 (`workspaceV3.html`, `finger_roll.py`)
5. XM430 CAD 형상을 시뮬레이션 화면에 표시 (`motor_shape.py`)

---

## 1. 하드웨어 구성

```
PC ──USB── U2D2 ──4핀(RS-485)── U2D2 Power Hub ──4핀── 모터 (데이지체인 또는 허브 포트)
                                    └─ DC 12.0V
```

- XM430은 **4핀 RS-485** 포트 사용 (3핀 TTL 포트에 꽂으면 통신 안 됨)
- 케이블을 꽂고 뺄 때는 **반드시 허브 스위치 OFF**
- Wizard와 Python은 동시에 같은 포트를 쓸 수 없음. Python 스크립트도 **한 번에 하나만** 실행

### 손가락 구조 (모터 위치)

```
          손끝
           │  링크2 (l₂)
   ID2/ID4 ●  관절 2 (θ₂) — 모터 몸체는 링크1 끝에 고정, 혼이 링크2를 돌림
           │  링크1 (l₁)
   ID1/ID3 ●  관절 1 (θ₁) — 모터 몸체는 센서 위에 고정, 혼이 링크1을 돌림
       [ 센서 ]   왼손 = 센서 A / 오른손 = 센서 B
```

- 두 θ₁ 축 사이 거리 = d
- 링크 길이·두께는 **아직 미정** → 제어는 관절각만으로 하고, 화면 그림은 임시 치수(d 110, l₁ 112, l₂ 60, b 30 mm) 사용

### 현재 모터 설정값 (확인 완료)

| ID | 모델 | Baud | Operating Mode | Drive Mode | Homing Offset | Velocity Limit |
|---|---|---|---|---|---|---|
| 1 | XM430-W210 (1030) | 57600 | 3 | 0 (속도기반) | **-2100** | 330 |
| 2 | XM430-W350 (1020) | 57600 | 3 | 0 | 0 | 200 |
| 3 | XM430-W210 (1030) | 57600 | 3 | 0 | 0 | 330 |
| 4 | XM430-W350 (1020) | 57600 | 3 | 0 | 0 | 200 |

- Operating Mode는 평소 3, 손가락 스크립트 실행 중에만 5로 바꾸고 종료 시 3으로 복구
- ID1의 Homing Offset은 이전에 Wizard에서 설정된 값으로 보임. 바꾸지 않고 코드에서 처리 (아래 4-5 참고)

### 사용한 Control Table 주소 (XM430, Protocol 2.0)

| 주소 | 이름 | 크기 | 영역 | 비고 |
|---|---|---|---|---|
| 7 | ID | 1 | EEPROM | 토크 OFF에서만 변경 |
| 10 | Drive Mode | 1 | EEPROM | bit2 = 1 이면 시간기반 프로파일 |
| 11 | Operating Mode | 1 | EEPROM | 3 위치, 4 확장위치, 5 전류기반 위치 |
| 20 | Homing Offset | 4 | EEPROM | |
| 38 | Current Limit | 2 | EEPROM | Goal Current 상한 |
| 44 | Velocity Limit | 4 | EEPROM | Profile Velocity 상한 |
| 48 / 52 | Max / Min Position Limit | 4 | EEPROM | 모드 3에서만 적용 |
| 64 | Torque Enable | 1 | RAM | |
| 70 | Hardware Error Status | 1 | RAM | bit5 과부하, bit2 과열 등 |
| 102 | Goal Current | 2 | RAM | 1 = 2.69 mA |
| 108 | Profile Acceleration | 4 | RAM | |
| 112 | Profile Velocity | 4 | RAM | 1 = 0.229 rpm (속도기반일 때) |
| 116 | Goal Position | 4 | RAM | |
| 126 / 128 / 132 | Present Current / Velocity / Position | 2 / 4 / 4 | RAM | 126부터 10바이트 한 번에 Sync Read |
| 144 | Present Input Voltage | 2 | RAM | 0.1 V 단위 |

---

## 2. 파일 구성

| 파일 | 역할 |
|---|---|
| `scan_motors.py` | 연결된 모터 ID·Baud·모드·위치·전압·HW 에러 확인 |
| `set_id.py` | ID 변경 (모터 1개만 연결) |
| `test_4motors.py` | 4개 동시 ±300틱 이동 후 복귀 (Sync Write/Read 테스트) |
| `move_angles.py` | 모터별 각도(0~360°)·속도 지정, 대화형 |
| `finger_hw.py` | 손가락 제어 공통 모듈 (모드 5, 각도↔틱 변환, 가상 모터 `SimFingers`) |
| `finger_calibrate.py` | 관절 0점·방향 측정 → `finger_calib.json` |
| `finger_joint.py` | 관절각(θ₁, θ₂) 직접 제어, `--sim` 지원 |
| `finger_roll.py` | 플래너 경로 재생 (`--sim`, `--fake`, `--live`, 실제) + 시뮬레이션 화면 |
| `motor_shape.py` | XM430 STL → 2D 외곽선 (화면 표시용) |
| `workspaceV3.html` | 손가락 굴리기 플래너 + **경로 저장(JSON)** 버튼 |
| `finger_calib.json` | 캘리브레이션 결과 (현재는 조립 전 임시값) |
| `data/finger_traj_tip_example.json` | 예제 경로 (플래너 '추천값', tip 모드) |
| `data/finger_roll_*.csv` | 실제 재생 기록 (시간, 계획각, 실제각, 전류) |
| `XM430_motor/` | 모터 CAD (STEP, STL) + 계산된 외곽선 캐시 |

---

## 3. 모터 4개 연결과 기본 구동

### 3-1. 포트 권한

```bash
sudo chmod 666 /dev/ttyUSB0          # USB를 다시 꽂으면 풀림
sudo usermod -aG dialout $USER       # 영구 해결, 재로그인 후 적용
```

### 3-2. 스캔

```bash
python3 scan_motors.py
```

출력 예 (정상):

```
[57600 bps] 발견: ID [1, 2, 3, 4]
ID   1 | baud 57600 | model 1030 | mode 3 | torque 0 | pos 847 | limit 0~4095 | 12.0V | HW err 0
ID   2 | baud 57600 | model 1020 | mode 3 | torque 0 | pos 1926 | limit 0~4095 | 12.0V | HW err 0
...
```

### 3-3. ID 중복 해결 ⚠️

**증상**: 4개를 연결하니 ID 2만 보이고 전압·위치를 읽으면 `Incorrect status packet`
**원인**: 같은 ID의 모터가 여러 개 → 동시에 응답해서 패킷 충돌 (ID 1, 2 중복)
**해결**: 모터를 **하나씩만** 연결해서 ID 변경

```bash
# 허브 스위치 OFF → 모터 1개만 연결 → ON
python3 set_id.py 2
# OFF → 다음 모터만 연결 → ON
python3 set_id.py 3
python3 set_id.py 4
```

- ID는 EEPROM이라 전원을 꺼도 유지. 모터에 번호 스티커 붙여두기

### 3-4. 스캔이 "모터 없음"으로 나오던 문제

**원인**: `broadcastPing`(전체 호출)이 4개 응답을 제대로 못 받음
**해결**: ID를 하나씩 `ping` 하도록 변경 (`scan_motors.py`, `test_4motors.py`)

### 3-5. 4개 동시 구동

```bash
python3 test_4motors.py
```

- `GroupSyncWrite`로 4개 목표위치를 한 패킷에, `GroupSyncRead`로 현재위치를 한 번에 읽음
- 현재 위치에서 **중앙(2048) 방향**으로 300틱(약 26°) → Position Limit(0~4095) 넘지 않게

---

## 4. 모터별 각도·속도 제어 (`move_angles.py`)

### 사용법

```bash
python3 move_angles.py 90 180 45 270                    # 한 번 이동
python3 move_angles.py 90 180 45 270 --vel 30 80 30 80  # 속도도 지정
python3 move_angles.py                                  # 대화형
```

대화형 명령:

```
> 90 90 90 90        ID1~4 각도 (띄어쓰기, 쉼표, [ ] 모두 가능)
> 90                 4개 모두 90°
> 90 - - 270         '-' = 그 모터는 현재 위치 유지
> v 30 80 - 100      모터별 속도
> q                  종료 (토크 OFF)
```

- 각도: 0° = 0, 180° = 2048, 360° = 4095
- 속도: 1 = 0.229 rpm (50 ≈ 11.5 rpm), 0 = 최대 속도(사용 비추천). W210 최대 330, W350 최대 200

### 4-1. 속도가 모터마다 다르게 안 먹던 문제 ⚠️

**증상**: 속도 20과 100을 줘도 똑같이 빠르게 도착
**원인**: 4개 모두 **Drive Mode = 4 (시간기반 프로파일)** → Profile Velocity가 "이동 시간(ms)"으로 해석됨 (50 = 0.05초 안에 도착)
**해결**: Drive Mode = 0 (속도기반)으로 변경. 스크립트도 시작할 때마다 0으로 설정

### 4-2. ID4 과부하(Overload) 에러 ⚠️

**증상**: `RuntimeError: [ID:4] min limit: [RxPacketError] Hardware error occurred.`
**원인**: ID4가 355°→90° 이동 중 239°에서 기구에 걸림 → Hardware Error Status = 32 (bit5 과부하) → 모터가 스스로 토크 OFF, 이후 모든 응답에 에러 플래그
**해결**: 걸린 원인 제거 후 **재부팅**(`pkt.reboot`)으로 에러 해제. 스크립트 시작 시 에러를 확인해 원인 출력 + 재부팅 여부 질문하도록 추가

### 4-3. 같은 스크립트가 두 개 실행되던 문제

VS Code Run 버튼과 터미널에서 각각 실행 → 같은 포트를 동시에 사용해 충돌. **한 곳에서만 실행**하고 끝낼 때는 `q` 또는 `Ctrl+C`

---

## 5. 손가락 관절 제어

### 5-1. 설계

**관절각 ↔ 모터 틱 변환**

```
틱 = 0점_틱 + 방향(±1) × θ × (4096 / 360)
```

- 모터마다 0점(손가락 편 자세의 틱)과 방향(굽힐 때 틱이 +인지 -인지)이 다름 → 캘리브레이션으로 측정해서 `finger_calib.json`에 저장
- 링크 치수와 무관 → 기구가 정해지기 전에도 사용 가능

**Current-based Position 모드(5)를 쓰는 이유**

1. **멀티턴**: 모드 3은 0~4095 한 바퀴 안에서만 움직여서, 0점이 4000 근처면 +90°를 못 감. 모드 5는 경계 없음
2. **힘 제한**: Goal Current(기본 300 ≈ 0.8 A)까지만 힘을 써서, 물체나 기구에 걸려도 과부하 에러 대신 그 힘으로 버팀. 물체를 쥐는 동작에 필요

**0점 재정렬(anchor)**: 전원이나 모드가 바뀌면 멀티턴 회전수가 리셋되므로, 시작할 때 현재 위치 기준 ±180° 안에서 저장된 0점을 다시 찾음

```python
zero_eff = present - wrap(present - zero_saved)   # wrap: [-2048, 2048)
```

### 5-2. 캘리브레이션 (`finger_calibrate.py`)

```bash
python3 finger_calibrate.py          # 조립 후: 손으로 편 자세 → Enter → 관절 하나씩 굽혀서 방향 측정
python3 finger_calibrate.py --here   # 조립 전 임시: 지금 위치 = 0, 방향 모두 +
```

- 토크 OFF 상태라 손으로 움직일 수 있음
- 결과 확인: `python3 finger_roll.py --live` (손으로 움직이면 화면 점선이 따라 움직여야 함)

### 5-3. ID1이 30° 대신 145° 돌던 문제 ⚠️

**증상**: `--here`로 0점을 잡은 직후인데 ID1만 175.4°로 읽히고, 30° 명령에 약 145° 회전
**원인**: ID1에만 **Homing Offset = -2100** → 모드 3에서 읽은 위치(280)와 모드 5에서 읽은 위치(-1820)의 차이가 2100으로 한 바퀴(4096)의 배수가 아님. 0점은 모드 3에서 저장하고 제어는 모드 5에서 해서 어긋남
**해결**: 캘리브레이션과 `--live`도 **제어와 같은 모드 5에서 읽도록** 수정. 모터 설정은 그대로 둠
**결과**: 수정 후 4개 모두 0°에서 시작, 명령한 만큼만 회전 (오차 0.4° 이내)

### 5-4. 관절각 직접 제어 (`finger_joint.py`)

```bash
python3 finger_joint.py                 # 실제 모터 + 그래프 창
python3 finger_joint.py --sim           # 모터 없이 가상 손가락
python3 finger_joint.py --no-view       # 그래프 창 없이
python3 finger_joint.py 20 30 20 30 --vel 40    # 한 번 이동 후 종료
```

대화형 명령:

```
> 30 45 30 45     왼손θ₁ 왼손θ₂ 오른손θ₁ 오른손θ₂
> L 30 45         왼손만
> R 10 20         오른손만
> 30 - - 45       '-' = 유지
> 0               모두 편 자세로
> v 30 80 30 80   관절별 속도
> c 300           관절별 힘 제한 (Goal Current)
> p               현재 각도
> q               종료 (토크 OFF, 원래 모드로 복구)
```

- 소프트 관절 한계 `JOINT_LIMITS` (θ₁ -45~90°, θ₂ 0~150°) — 넘으면 경고 후 한계값으로 제한
- 여러 줄을 붙여넣으면 이전 이동이 도착한 뒤(최대 10초) 다음 줄 실행

![관절각 0](images/sim_zero.png)
![관절각 30, 60, 20, 90](images/sim_bent.png)

*색칠 = 목표 자세, 검은 점선 = 실제 모터 각도, 진회색 = XM430 모터 (몸체 고정, 혼이 링크를 돌림)*

---

## 6. 플래너 경로를 모터로 재생

### 6-1. 경로 만들기 (`workspaceV3.html`)

1. 브라우저로 `workspaceV3.html` 열기 (V2 복사본 + 버튼 추가)
2. 왼쪽에서 기구 치수·물체·관절 한계·동작 방식 입력 → **경로 계산**
3. **경로 저장 (JSON)** → `~/Downloads/finger_traj_<모드>.json`

JSON 형식:

```json
{
  "mode": "tip",
  "params": { "d": 110, "l1": 112, "l2": 60, "b": 30, "R": 22.5, "th1min": -45, "...": "..." },
  "stop": null,
  "frames": [
    { "th": [6.677, 15.591, -0.301, 17.938], "obj": [x, y, 회전°], "phase": 0, "slip": [0, 0] },
    "..."
  ]
}
```

- `th` = [왼손 θ₁, 왼손 θ₂, 오른손 θ₁, 오른손 θ₂] = ID1~4 그대로

### 6-2. 재생 (`finger_roll.py`)

```bash
python3 finger_roll.py 경로.json --sim              # 애니메이션만 (모터 X)
python3 finger_roll.py 경로.json --fake             # 실제 재생 순서를 가상 모터로
python3 finger_roll.py --live                       # 토크 OFF, 손으로 움직이는 자세 표시
python3 finger_roll.py 경로.json --duration 40      # 실제 모터
```

옵션: `--duration` 굴리기 시간(초, 기본 30) / `--open` 파지 전후 θ₁ 벌리는 각도(기본 15°) / `--vel` 준비 자세 이동 속도(기본 30)

실제 재생 순서 (각 단계에서 그래프 창 Space/Enter 또는 터미널 Enter):

1. 토크 ON → **준비 자세**(첫 프레임에서 θ₁을 15° 벌림)로 이동
2. 물체를 화면 회색 원 위치에 놓음 → 첫 프레임 자세로 **파지**
3. **굴리기**: 20 Hz로 프레임을 시간 보간해 Sync Write, 매 주기 실제 각도·전류 Sync Read
4. 손가락 벌려서 물체 놓고 토크 OFF, 원래 모드로 복구
5. 기록 → `data/finger_roll_YYYYmmdd_HHMMSS.csv`

안전 장치: 관절 한계 넘는 프레임은 잘라냄 / 계획 관절속도가 90°/s 넘으면 경고 / 스트리밍 중 Profile Velocity를 계획 속도의 2배로 제한 / `Ctrl+C`나 창 닫기 → 즉시 토크 OFF

![경로 시작](images/roll_0.png)
![경로 중간](images/roll_130.png)
![경로 끝](images/roll_260.png)

### 6-3. 실제 모터 재생 결과 (2026-11-12)

- 예제 경로(261 프레임)를 30초 동안 재생, 456개 기록
- **계획 대비 최대 오차: ID1 0.9°, ID2 1.7°, ID3 0.8°, ID4 1.7°**
- 종료 후 모드 3 복구, 토크 OFF, HW 에러 없음

![실제 추종](images/real_tracking.png)

---

## 7. 시뮬레이션 화면에 XM430 형상 넣기

- 입력: `XM430_motor/XM430_motor.stl` (원점 = 혼 회전축, +Z = 혼 방향, 28.5 × 46.5 mm, 축에서 위 11.25 / 아래 35.25 mm)
- 방법: 삼각형 87,790개를 Z방향으로 투영 → PIL로 0.1 mm 격자에 칠함 → contourpy로 외곽선 추출 → 0.3 mm 간격으로 줄여 426점. 혼 반지름 9.75 mm, 허브 4 mm
- 처음 한 번만 계산하고 `XM430_motor/XM430_outline.json`에 캐시
- 화면 배치는 `finger_roll.py`의 `MOTOR_MOUNT`:
  - `'parent'` (기본): **모터 몸체 고정, 혼이 링크를 돌림**. θ₁ 모터는 센서 위, θ₂ 모터는 링크1 끝
  - `'link'`: 몸체가 링크와 함께 회전 (HTML 플래너의 가정)
- θ₁ 몸체가 축 아래 35 mm까지 내려오므로 센서·브래킷 그림을 그 아래로 약 13 mm 내림 (그림만, 제어 무관)

![XM430](images/XM430_motor_preview.png)

---

## 8. 테스트 방법

| 대상 | 방법 |
|---|---|
| 플래너 경로 생성 | Node.js로 `workspaceV3.html`의 core 코드를 그대로 실행해 예제 JSON 생성 (261 프레임, 중단 없음) |
| 시뮬레이션 화면 | `MPLBACKEND=Agg` 로 PNG 렌더링 후 HTML과 형상 비교 |
| 재생 흐름 | 가짜 모터 클래스로 준비→파지→굴리기→놓기→복구→CSV 전 과정 실행 |
| 실제 모터 | 관절각 30/60/90° 왕복, 플래너 경로 30초 재생 |

---

## 9. 주의사항 정리

- 모터 관련 프로그램은 **한 번에 하나만** (Wizard, VS Code, 터미널 포함)
- 케이블 연결 변경은 **전원 OFF** 상태에서
- EEPROM 값(ID, 모드, Drive Mode, 리밋, Homing Offset)은 **토크 OFF**에서만 변경 가능
- 과부하 에러가 나면 원인(기구 간섭)부터 확인 후 재부팅
- 실물 조립 전 모터만 돌릴 때는 모터를 고정하고 케이블 감김 확인 (예제 경로는 θ₂가 약 174°까지 회전)
- `finger_calib.json`은 현재 **조립 전 임시값**

---

## 10. 남은 일

1. 링크 치수 확정 → HTML에 d, l₁, l₂, b 입력 후 경로 재계산. `finger_joint.py`의 `JOINT_LIMITS`, `VIEW_GEOMETRY` 수정
2. 조립 후 `python3 finger_calibrate.py`로 0점·방향 재측정 → `--live`로 확인
3. HTML 플래너를 "모터 몸체 고정 + 혼 구동" 구조로 수정 (현재는 몸체가 링크와 함께 도는 가정으로 간섭 계산)
4. 시뮬레이션에 손가락끼리·베이스 간섭 경고 추가
5. 센서 A/B (AFT200) 힘 데이터와 모터 기록 동기 저장

---

## 부록. 전체 코드

> 2026-11-12 기준 파일 내용 그대로

### A1. `finger_hw.py` — 손가락 제어 공통 모듈 (269줄)

```python
"""두 손가락(2-DOF × 2) DYNAMIXEL 공통 코드

관절 ↔ 모터 매핑 (플래너 x[0..3] 순서와 동일)
  ID1 = 왼손 θ₁, ID2 = 왼손 θ₂, ID3 = 오른손 θ₁, ID4 = 오른손 θ₂

각도 기준 (workspaceV3.html 과 동일)
  θ = 0  : 손가락을 똑바로 편 자세 (링크1 위쪽 수직, 링크2 는 링크1 과 일직선)
  θ > 0  : 상대 손가락 쪽으로 굽힘
  → 모터마다 0점 틱과 회전 방향(sign)을 finger_calibrate.py 로 측정해 finger_calib.json 에 저장

제어 모드: Current-based Position (5)
  - 멀티턴이라 0/4095 경계를 넘어가도 문제 없음
  - Goal Current 로 힘을 제한 → 물체/기구에 걸려도 과부하(Overload) 에러 대신 그 힘으로 버팀
"""
import json
import os
import time
from dynamixel_sdk import *

DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 57600
PROTOCOL_VERSION = 2.0

IDS = [1, 2, 3, 4]
JOINT_NAMES = {1: '왼손 θ₁', 2: '왼손 θ₂', 3: '오른손 θ₁', 4: '오른손 θ₂'}
CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'finger_calib.json')
TICK_PER_DEG = 4096 / 360

# 관절별 힘 제한 (Goal Current, 1 = 2.69 mA). 300 ≈ 0.8 A. 물체를 너무 세게 쥐면 낮추고, 못 움직이면 올림
GOAL_CURRENT = {1: 300, 2: 300, 3: 300, 4: 300}

ADDR_DRIVE_MODE = 10
ADDR_OPERATING_MODE = 11
ADDR_CURRENT_LIMIT = 38
ADDR_TORQUE_ENABLE = 64
ADDR_HW_ERROR = 70
ADDR_GOAL_CURRENT = 102
ADDR_PROFILE_ACCELERATION = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_CURRENT = 126
ADDR_PRESENT_POSITION = 132

MODE_CURRENT_BASED_POSITION = 5
HW_ERROR_NAMES = {0: '입력 전압 이상', 2: '과열', 3: '엔코더 이상', 4: '전기 충격', 5: '과부하(Overload)'}

# 기본 형상 (workspaceV3 '추천값' 과 같음). 경로 JSON 이 있으면 그 params 를 사용
DEFAULT_GEOMETRY = dict(d=110, l1=112, l2=60, b=30, R=22.5, mtop=11.25,
                        th1min=-45, th1max=90, th2min=0, th2max=180)


def to_signed32(v):
    return v - (1 << 32) if v > 0x7FFFFFFF else v


def wrap_tick(v):
    """틱 차이를 [-2048, 2048) 로"""
    return (v + 2048) % 4096 - 2048


def load_calib(path=CALIB_PATH):
    if not os.path.exists(path):
        raise SystemExit(f'캘리브레이션 파일이 없습니다: {path}\n먼저 python3 finger_calibrate.py 를 실행하세요.')
    with open(path) as f:
        c = json.load(f)
    return {'zero': {int(k): v for k, v in c['zero'].items()}, 'sign': {int(k): v for k, v in c['sign'].items()}}


class Fingers:
    def __init__(self, calib=None):
        self.calib = calib
        self.port = PortHandler(DEVICENAME)
        self.pkt = PacketHandler(PROTOCOL_VERSION)
        if not self.port.openPort():
            raise SystemExit(f'포트 열기 실패: {DEVICENAME} (다른 프로그램이 쓰는 중인지, 권한 확인)')
        if not self.port.setBaudRate(BAUDRATE):
            raise SystemExit('Baudrate 설정 실패')
        self.sync_write = GroupSyncWrite(self.port, self.pkt, ADDR_GOAL_POSITION, 4)
        self.sync_read = GroupSyncRead(self.port, self.pkt, ADDR_PRESENT_CURRENT, 10)  # 126 전류(2) + 128 속도(4) + 132 위치(4)
        for i in IDS:
            if not self.sync_read.addParam(i):
                raise RuntimeError(f'sync read 등록 실패 ID{i}')
        self.orig_mode = {}
        self.zero_eff = {}
        self.torque_is_on = False

    # ---------- 저수준 ----------
    def check(self, dxl_id, result, error, what):
        if result != COMM_SUCCESS:
            raise RuntimeError(f'[ID{dxl_id} {JOINT_NAMES[dxl_id]}] {what}: {self.pkt.getTxRxResult(result)}')
        if error & 0x7F:
            raise RuntimeError(f'[ID{dxl_id} {JOINT_NAMES[dxl_id]}] {what}: {self.pkt.getRxPacketError(error)}')

    def w1(self, i, addr, v, what):
        self.check(i, *self.pkt.write1ByteTxRx(self.port, i, addr, v), what)

    def w2(self, i, addr, v, what):
        self.check(i, *self.pkt.write2ByteTxRx(self.port, i, addr, v), what)

    def w4(self, i, addr, v, what):
        self.check(i, *self.pkt.write4ByteTxRx(self.port, i, addr, v & 0xFFFFFFFF), what)

    def r1(self, i, addr, what):
        v, r, e = self.pkt.read1ByteTxRx(self.port, i, addr)
        self.check(i, r, e, what)
        return v

    def read_state(self):
        """{id: (위치 틱, 전류 mA)}"""
        for _ in range(3):
            if self.sync_read.txRxPacket() == COMM_SUCCESS:
                break
        else:
            raise RuntimeError('Sync Read 실패 (전원/케이블 확인)')
        out = {}
        for i in IDS:
            pos = to_signed32(self.sync_read.getData(i, ADDR_PRESENT_POSITION, 4))
            cur = self.sync_read.getData(i, ADDR_PRESENT_CURRENT, 2)
            cur = cur - 65536 if cur > 32767 else cur
            out[i] = (pos, cur * 2.69)
        return out

    def read_ticks(self):
        return {i: p for i, (p, _) in self.read_state().items()}

    # ---------- 설정 ----------
    def clear_hw_errors(self, ask=True):
        for i in IDS:
            he = self.r1(i, ADDR_HW_ERROR, 'HW error 읽기')
            if he == 0:
                continue
            names = [n for b, n in HW_ERROR_NAMES.items() if he >> b & 1]
            print(f'⚠ ID{i} {JOINT_NAMES[i]} 하드웨어 에러: {names}')
            if he & 0b100000:
                print('  → 이동 중 걸리거나 부딪혀 힘이 과하게 걸린 것. 기구 간섭 여부를 먼저 확인하세요.')
            if ask and input(f'  ID{i} 재부팅해서 에러를 지울까요? (y/n) ').strip().lower() != 'y':
                raise SystemExit('에러 상태로는 제어할 수 없습니다.')
            self.pkt.reboot(self.port, i)
            time.sleep(1.0)

    def torque(self, on):
        for i in IDS:
            self.w1(i, ADDR_TORQUE_ENABLE, 1 if on else 0, 'torque')
        self.torque_is_on = on

    def setup_control(self, goal_current=None):
        """Current-based Position 모드 + 속도기반 프로파일 + 전류 제한. 원래 모드는 restore() 에서 복구"""
        goal_current = goal_current or GOAL_CURRENT
        self.torque(False)
        for i in IDS:
            self.orig_mode[i] = self.r1(i, ADDR_OPERATING_MODE, 'mode 읽기')
            self.w1(i, ADDR_OPERATING_MODE, MODE_CURRENT_BASED_POSITION, 'mode 쓰기')
            self.w1(i, ADDR_DRIVE_MODE, 0, 'drive mode')
            v, r, e = self.pkt.read2ByteTxRx(self.port, i, ADDR_CURRENT_LIMIT)
            self.check(i, r, e, 'current limit')
            self.w2(i, ADDR_GOAL_CURRENT, min(goal_current[i], v), 'goal current')
            self.w4(i, ADDR_PROFILE_ACCELERATION, 0, 'profile acc')

    def set_velocity(self, vel):
        """vel: 전체 공통 int 또는 {id: int}. 1 = 0.229 rpm, 0 = 제한 없음"""
        for i in IDS:
            self.w4(i, ADDR_PROFILE_VELOCITY, vel[i] if isinstance(vel, dict) else vel, 'profile vel')

    def restore(self):
        """토크 OFF, 원래 운전 모드로 복구, 포트 닫기 (예외가 나도 최대한 진행)"""
        for i in IDS:
            try:
                self.pkt.write1ByteTxRx(self.port, i, ADDR_TORQUE_ENABLE, 0)
                if i in self.orig_mode and self.orig_mode[i] != MODE_CURRENT_BASED_POSITION:
                    self.pkt.write1ByteTxRx(self.port, i, ADDR_OPERATING_MODE, self.orig_mode[i])
            except Exception as ex:  # noqa
                print('복구 중 오류:', ex)
        self.torque_is_on = False
        self.port.closePort()

    # ---------- 각도 변환 ----------
    def anchor(self):
        """캘리브레이션 0점을 현재 멀티턴 위치 기준으로 다시 맞춤 (전원/모드가 바뀌면 회전수 카운트가 리셋되므로)"""
        ticks = self.read_ticks()
        for i in IDS:
            self.zero_eff[i] = ticks[i] - wrap_tick(ticks[i] - self.calib['zero'][i])

    def ticks_to_angles(self, ticks):
        return [(ticks[i] - self.zero_eff[i]) * self.calib['sign'][i] / TICK_PER_DEG for i in IDS]

    def angles_to_ticks(self, angles):
        return {i: int(round(self.zero_eff[i] + self.calib['sign'][i] * a * TICK_PER_DEG)) for i, a in zip(IDS, angles)}

    def read_angles(self):
        st = self.read_state()
        return self.ticks_to_angles({i: p for i, (p, _) in st.items()}), [st[i][1] for i in IDS]

    def send_angles(self, angles):
        self.sync_write.clearParam()
        for i, t in self.angles_to_ticks(angles).items():
            self.sync_write.addParam(i, list((t & 0xFFFFFFFF).to_bytes(4, 'little')))
        self.sync_write.txPacket()

    def hold_current_pose(self):
        """토크 켜기 전에 목표 = 현재 위치로 맞춰서 켜는 순간 튀지 않게"""
        self.send_angles(self.read_angles()[0])

    def move_and_wait(self, angles, tol_deg=2.0, timeout=8.0, on_update=None):
        self.send_angles(angles)
        t0 = time.time()
        while time.time() - t0 < timeout:
            now, cur = self.read_angles()
            if on_update:
                on_update(now, cur)
            if all(abs(a - b) <= tol_deg for a, b in zip(angles, now)):
                return True
            time.sleep(0.03)
        return False


class SimFingers:
    """모터 없이 쓰는 가상 손가락 (Fingers 와 같은 사용법). 프로파일 속도대로 목표각을 따라감"""

    def __init__(self, start=(0.0, 0.0, 0.0, 0.0)):
        self.ang = list(start)
        self.goal = list(start)
        self.vel = {i: 30 for i in IDS}
        self.torque_is_on = False
        self._t = time.time()
        self.calib = None

    def _step(self):
        now = time.time()
        dt, self._t = now - self._t, now
        if not self.torque_is_on:
            return
        for k, i in enumerate(IDS):
            v = self.vel[i] * 0.229 * 6 if self.vel[i] > 0 else 300.0   # °/s
            d = self.goal[k] - self.ang[k]
            self.ang[k] += max(-v * dt, min(v * dt, d))

    def read_angles(self):
        self._step()
        return list(self.ang), [0.0] * 4

    def send_angles(self, angles):
        self._step()
        self.goal = list(angles)

    def set_velocity(self, vel):
        self._step()
        self.vel = {i: (vel[i] if isinstance(vel, dict) else vel) for i in IDS}

    def torque(self, on):
        self._step()
        self.torque_is_on = on

    def hold_current_pose(self):
        self.goal = list(self.ang)

    def clear_hw_errors(self, ask=True): pass
    def setup_control(self, goal_current=None): pass
    def anchor(self): pass
    def w2(self, *a): pass
    def restore(self): self.torque_is_on = False

    move_and_wait = Fingers.move_and_wait


def clamp_to_limits(angles, G):
    """플래너 관절 한계로 자르기. (자른 각도, 잘렸는지)"""
    lim = [(G['th1min'], G['th1max']), (G['th2min'], G['th2max'])] * 2
    out = [min(max(a, lo), hi) for a, (lo, hi) in zip(angles, lim)]
    return out, any(abs(a - b) > 1e-6 for a, b in zip(angles, out))
```

### A2. `finger_calibrate.py` — 캘리브레이션 (99줄)

```python
"""손가락 관절 0점 / 방향 캘리브레이션 → finger_calib.json

실행: python3 finger_calibrate.py
  1) 토크 OFF 상태에서 손가락 2개를 손으로 똑바로 편 자세(θ=0)로 맞추고 Enter
  2) 관절 하나씩, 상대 손가락 쪽으로 30° 정도 굽혔다가 Enter → 회전 방향 자동 판별
  3) 저장 후 python3 finger_roll.py --live 로 화면과 실제 손가락이 같은지 확인

모터 조립(혼 위치)을 바꾸면 다시 실행해야 합니다.

실물 손가락이 없을 때 (모터만 책상 위에 있을 때)
  python3 finger_calibrate.py --here
  → 지금 각 모터 위치를 θ=0, 방향은 모두 + 로 저장 (조립 후에는 위 방식으로 다시 실행)
"""
import sys
import json
import time
from finger_hw import Fingers, IDS, JOINT_NAMES, CALIB_PATH, TICK_PER_DEG, wrap_tick

MIN_BEND_DEG = 10

STRAIGHT_GUIDE = """
[1/2] 0점 (θ = 0) 맞추기
  - 왼손·오른손 모두 링크1 이 베이스(센서)에서 수직으로 위를 향하게
  - 링크2 는 링크1 과 일직선이 되게 (손가락을 쭉 편 자세)
  손으로 자세를 잡은 상태에서 Enter (토크가 꺼져 있어 손으로 움직일 수 있습니다)"""

BEND_GUIDE = {
    1: '왼손 θ₁ (아래 관절)을 오른손 쪽으로 약 30° 굽히세요. 나머지 관절은 그대로.',
    2: '왼손 θ₂ (손끝 마디)를 오른손 쪽으로 약 30° 굽히세요. 나머지 관절은 그대로.',
    3: '오른손 θ₁ (아래 관절)을 왼손 쪽으로 약 30° 굽히세요. 나머지 관절은 그대로.',
    4: '오른손 θ₂ (손끝 마디)를 왼손 쪽으로 약 30° 굽히세요. 나머지 관절은 그대로.',
}


def save(zero, sign, note):
    data = {
        'zero': {str(i): zero[i] for i in IDS},
        'sign': {str(i): sign[i] for i in IDS},
        'joints': {str(i): JOINT_NAMES[i] for i in IDS},
        'note': note,
        'date': time.strftime('%Y-%m-%d %H:%M:%S'),
    }
    with open(CALIB_PATH, 'w') as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    print(f'\n저장 완료: {CALIB_PATH}')


def main():
    hw = Fingers()
    try:
        hw.clear_hw_errors()
        # 제어할 때와 같은 모드(5)에서 읽어야 0점이 맞음 (Homing Offset 이 있으면 모드마다 위치값이 다름)
        hw.setup_control()   # 토크 OFF 상태 유지, 종료 시 restore() 가 원래 모드로 복구

        if '--here' in sys.argv:
            zero = {i: t % 4096 for i, t in hw.read_ticks().items()}
            save(zero, {i: 1 for i in IDS}, '임시: 조립 전 모터 단독. 저장 시점 위치 = θ0, 방향 모두 +')
            print('지금 위치를 θ=0 으로 저장했습니다: ' + ', '.join(f'ID{i}={zero[i]}' for i in IDS))
            print('모터 혼에 표시(마스킹테이프 등)를 해두면 각도 확인이 쉽습니다.')
            print('다음: python3 finger_joint.py   (화면의 가상 손가락이 실제 모터 각도로 움직임)')
            return

        print(STRAIGHT_GUIDE)
        input('> ')
        zero = {i: t % 4096 for i, t in hw.read_ticks().items()}
        print('  0점 틱:', ', '.join(f'ID{i}={zero[i]}' for i in IDS))

        print('\n[2/2] 방향 확인 — 한 관절씩 진행합니다 (0점 자세에서 시작)')
        sign = {}
        for i in IDS:
            while True:
                input(f'\n  ID{i} {BEND_GUIDE[i]}\n  굽힌 상태에서 Enter > ')
                delta = wrap_tick(hw.read_ticks()[i] - zero[i]) / TICK_PER_DEG
                if abs(delta) < MIN_BEND_DEG:
                    print(f'  움직임이 {delta:+.1f}° 밖에 안 됩니다. {MIN_BEND_DEG}° 이상 굽혀주세요.')
                    continue
                sign[i] = 1 if delta > 0 else -1
                print(f'  측정 {abs(delta):.1f}° → 모터 {"+" if sign[i] > 0 else "-"} 방향이 굽힘')
                break
            input('  그 관절을 다시 편 자세로 돌린 뒤 Enter > ')

        # 다시 편 자세로 돌아왔는지 확인 (조립 유격·잘못 잡은 0점 검출)
        back = hw.read_ticks()
        err = {i: wrap_tick(back[i] - zero[i]) / TICK_PER_DEG for i in IDS}
        if any(abs(e) > 8 for e in err.values()):
            print('\n⚠ 처음 0점과 차이가 큽니다: ' + ', '.join(f'ID{i} {err[i]:+.1f}°' for i in IDS))
            print('  0점 자세를 정확히 잡지 못했을 수 있습니다. 결과는 저장하지만 --live 로 꼭 확인하세요.')

        save(zero, sign, 'angle_deg = (tick - zero) * sign / (4096/360). θ=0 손가락 편 자세, + 는 상대 손가락 쪽 굽힘')
        print('다음: python3 finger_roll.py --live   (손가락을 손으로 움직이며 화면과 같은지 확인)')
    finally:
        hw.restore()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n중단 (저장하지 않음)')
```

### A3. `finger_joint.py` — 관절각 직접 제어 (206줄)

```python
"""관절각(θ₁, θ₂)으로 손가락 직접 제어 — 링크 치수와 무관

각도 기준 (finger_calibrate.py 로 맞춘 값)
  θ = 0 : 손가락을 똑바로 편 자세,  θ > 0 : 상대 손가락 쪽으로 굽힘
  순서 : 왼손 θ₁, 왼손 θ₂, 오른손 θ₁, 오른손 θ₂  (= ID1, ID2, ID3, ID4)

사용법
  python3 finger_joint.py                     대화형 (그래프 창에 자세 표시)
  python3 finger_joint.py --no-view           대화형, 그래프 창 없이
  python3 finger_joint.py 30 45 30 45         한 번 이동 후 종료 (--vel 로 속도 지정 가능)
  python3 finger_joint.py --sim               모터 없이 가상 손가락으로 (화면만)

대화형 명령
  30 45 30 45     관절각 지정 ('-' = 그 관절 유지, 숫자 하나 = 4개 모두)
  L 30 45         왼손만 (θ₁ θ₂)       R 30 45   오른손만
  v 30 80 30 80   관절별 속도 (1 = 0.229 rpm, '-' = 유지)
  c 300           관절별 힘 제한 (Goal Current, 1 = 2.69 mA)
  0               모두 편 자세로
  p               현재 각도 출력
  q               종료 (토크 OFF)
"""
import argparse
import os
import select
import sys
import time

from finger_hw import (Fingers, IDS, JOINT_NAMES, GOAL_CURRENT, ADDR_GOAL_CURRENT, load_calib)

# 소프트 관절 한계 [°] — 기구가 정해지면 여기만 수정
JOINT_LIMITS = {
    1: (-45, 90),    # 왼손 θ₁
    2: (0, 150),     # 왼손 θ₂
    3: (-45, 90),    # 오른손 θ₁
    4: (0, 150),     # 오른손 θ₂
}
PROFILE_VELOCITY = {1: 30, 2: 30, 3: 30, 4: 30}   # 1 = 0.229 rpm (30 ≈ 41°/s)
TOLERANCE_DEG = 2.0

# 그래프 창용 임시 치수 [mm] — 실제 치수가 정해지면 수정 (제어에는 영향 없음)
VIEW_GEOMETRY = dict(d=110, l1=112, l2=60, b=30, R=22.5, mtop=11.25)


def clamp(angles):
    out, warn = [], []
    for i, a in zip(IDS, angles):
        lo, hi = JOINT_LIMITS[i]
        c = min(max(a, lo), hi)
        if abs(c - a) > 1e-6:
            warn.append(f'ID{i} {JOINT_NAMES[i]} {a:.1f}°→{c:.1f}° (한계 {lo}~{hi}°)')
        out.append(c)
    if warn:
        print('  ⚠ 관절 한계로 제한: ' + ', '.join(warn))
    return out


def parse_values(tokens, n=4):
    text = ' '.join(tokens).replace(',', ' ').replace('[', ' ').replace(']', ' ').split()
    if len(text) == 1 and n > 1:
        text = text * n
    if len(text) != n:
        raise ValueError(f'값을 {n}개 입력하세요')
    try:
        return [None if t == '-' else float(t) for t in text]
    except ValueError:
        raise ValueError(f'숫자 또는 - 만 입력하세요: {" ".join(tokens)}')


def fmt(angles):
    return ' | '.join(f'{JOINT_NAMES[i]} {a:6.1f}°' for i, a in zip(IDS, angles))


class App:
    def __init__(self, hw, view):
        self.hw = hw
        self.view = view
        self.target = None
        self.arrived = True
        self.move_t = 0.0

    def handle(self, line):
        tok = line.split()
        if not tok:
            return True
        cmd = tok[0].lower()
        now = self.hw.read_angles()[0]
        if cmd in ('q', 'quit', 'exit'):
            return False
        if cmd == 'p':
            print('  현재: ' + fmt(now))
            return True
        if cmd == 'v':
            vals = parse_values(tok[1:])
            for i, v in zip(IDS, vals):
                if v is not None:
                    PROFILE_VELOCITY[i] = int(v)
            self.hw.set_velocity(PROFILE_VELOCITY)
            print('  속도: ' + ', '.join(f'ID{i} {PROFILE_VELOCITY[i]} ({PROFILE_VELOCITY[i] * 0.229 * 6:.0f}°/s)' for i in IDS))
            return True
        if cmd == 'c':
            vals = parse_values(tok[1:])
            for i, v in zip(IDS, vals):
                if v is not None:
                    GOAL_CURRENT[i] = int(v)
                    self.hw.w2(i, ADDR_GOAL_CURRENT, GOAL_CURRENT[i], 'goal current')
            print('  힘 제한: ' + ', '.join(f'ID{i} {GOAL_CURRENT[i]} ({GOAL_CURRENT[i] * 2.69 / 1000:.2f}A)' for i in IDS))
            return True
        if cmd in ('l', 'r'):
            a, b = parse_values(tok[1:], 2)
            vals = [a, b, None, None] if cmd == 'l' else [None, None, a, b]
        else:
            vals = parse_values(tok)
        goal = clamp([n if v is None else v for v, n in zip(vals, now)])
        self.hw.send_angles(goal)
        self.target, self.arrived, self.move_t = goal, False, time.time()
        print('  목표: ' + fmt(goal))
        return True

    def ready(self):
        """다음 명령 처리 가능 여부: 이전 이동 도착 또는 10초 경과 (물체/간섭으로 못 가는 경우)"""
        return self.arrived or self.target is None or time.time() - self.move_t > 10

    def tick(self):
        now, cur = self.hw.read_angles()
        if self.target is not None and not self.arrived and \
                all(abs(a - b) <= TOLERANCE_DEG for a, b in zip(now, self.target)):
            self.arrived = True
            print('  도착: ' + fmt(now) + '\n> ', end='', flush=True)
        if self.view:
            from finger_roll import angle_info
            self.view.update(plan=self.target, real=now, info=angle_info(self.target, now, cur),
                             status='색칠 = 목표, 점선 = 실제\n(그림 치수는 임시값)')
        return now


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('angles', nargs='*', help='왼손θ₁ 왼손θ₂ 오른손θ₁ 오른손θ₂')
    ap.add_argument('--vel', nargs='+', help='관절별 속도 (1개면 모두 같은 값)')
    ap.add_argument('--no-view', action='store_true', help='그래프 창 없이')
    ap.add_argument('--sim', action='store_true', help='모터 없이 가상 손가락으로')
    args = ap.parse_args()

    if args.sim:
        from finger_hw import SimFingers
        hw = SimFingers()
        print('[시뮬레이션] 모터 없이 가상 손가락으로 동작합니다.')
    else:
        hw = Fingers(load_calib())
    try:
        hw.clear_hw_errors()
        hw.setup_control()
        hw.anchor()
        hw.hold_current_pose()
        if args.vel:
            for i, v in zip(IDS, parse_values(args.vel)):
                if v is not None:
                    PROFILE_VELOCITY[i] = int(v)
        hw.set_velocity(PROFILE_VELOCITY)
        print('현재: ' + fmt(hw.read_angles()[0]))
        hw.torque(True)

        if args.angles:
            goal = clamp(parse_values(args.angles))
            print('목표: ' + fmt(goal))
            ok = hw.move_and_wait(goal, tol_deg=TOLERANCE_DEG, timeout=15)
            print(('도착: ' if ok else '⚠ 시간 초과 (간섭/힘 제한 확인): ') + fmt(hw.read_angles()[0]))
            return

        view = None
        if not args.no_view:
            from finger_roll import Viewer
            view = Viewer(VIEW_GEOMETRY, '손가락 관절 제어')
        app = App(hw, view)
        print(__doc__.split('대화형 명령')[1].rstrip())
        print('> ', end='', flush=True)
        buf, eof, running = b'', False, True
        while running:
            if view is not None and not view.alive():
                break
            # select + os.read: 여러 줄이 한꺼번에 들어와도(붙여넣기) 한 줄씩 바로 처리
            if not eof and select.select([sys.stdin], [], [], 0)[0]:
                data = os.read(sys.stdin.fileno(), 4096)
                eof = not data
                buf += data
            while running and b'\n' in buf and app.ready():
                line, buf = buf.split(b'\n', 1)
                try:
                    running = app.handle(line.decode(errors='ignore').strip())
                except ValueError as ex:
                    print(' ', ex)
                if running:
                    print('> ', end='', flush=True)
            if eof and not buf and app.ready():
                break
            app.tick()
            time.sleep(0.05)
    except KeyboardInterrupt:
        print('\n중단')
    finally:
        hw.restore()
        print('토크 OFF, 종료')


if __name__ == '__main__':
    main()
```

### A4. `finger_roll.py` — 경로 재생 + 시뮬레이션 화면 (449줄)

```python
"""손가락 굴리기: 시뮬레이션 / 실시간 자세 확인 / 실제 모터 재생

  python3 finger_roll.py 경로.json --sim     모터 없이 플래너 경로만 애니메이션
  python3 finger_roll.py --live              토크 OFF, 손으로 움직이는 실제 자세를 화면에 표시 (캘리브레이션 확인용)
  python3 finger_roll.py 경로.json           실제 모터로 재생 (계획 = 색칠, 실제 = 검은 점선)
  python3 finger_roll.py 경로.json --fake    실제 재생과 같은 순서를 가상 모터로 (모터 없이 흐름 확인)

  옵션  --duration 30   굴리기 구간을 몇 초 동안 재생할지 (기본 30, 느릴수록 안전)
        --open 15       파지 전/후 θ₁ 을 몇 도 벌릴지 (기본 15)
        --vel 30        준비 자세로 갈 때 속도 (1 = 0.229 rpm, 기본 30 ≈ 41°/s)

경로.json 은 workspaceV3.html 에서 '경로 계산' 후 '경로 저장 (JSON)' 버튼으로 받습니다.
진행 단계에서는 그래프 창을 클릭한 뒤 Space/Enter, 또는 터미널에서 Enter.
"""
import argparse
import csv
import json
import math
import os
import select
import sys
import time

import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle, Rectangle

from finger_hw import (Fingers, IDS, JOINT_NAMES, DEFAULT_GEOMETRY, load_calib, clamp_to_limits)

HERE = os.path.dirname(os.path.abspath(__file__))
COL_L, COL_R, COL_OBJ = '#2f6f8f', '#a8582a', '#4b5258'
FILL_L, FILL_R = '#cfe2ea', '#efd9c9'
CONTROL_HZ = 20


# ---------------- 기구학 (workspaceV3.html 의 finger() 와 동일) ----------------
def finger_polys(G, side, t1, t2):
    s = 1 if side == 0 else -1
    T1, T2, h = math.radians(t1), math.radians(t1 + t2), G['b'] / 2
    e1, n1 = np.array([s * math.sin(T1), math.cos(T1)]), np.array([s * math.cos(T1), -math.sin(T1)])
    e2, n2 = np.array([s * math.sin(T2), math.cos(T2)]), np.array([s * math.cos(T2), -math.sin(T2)])
    a1 = np.array([-G['d'] / 2 if side == 0 else G['d'] / 2, 0.0])
    a2 = a1 + e1 * G['l1']
    tc = a2 + e2 * (G['l2'] - h)

    def rect(o, e, n, u0, u1):
        return np.array([o + e * u0 + n * h, o + e * u1 + n * h, o + e * u1 - n * h, o + e * u0 - n * h])

    def circ(c):
        a = np.linspace(0, 2 * math.pi, 28, endpoint=False)
        return np.stack([c[0] + h * np.cos(a), c[1] + h * np.sin(a)], 1)

    if MOTOR_MOUNT['θ1'] == 'link':
        link1 = [rect(a1, e1, n1, -G['mtop'], G['l1']), rect(a1, e1, n1, -G['mtop'], G['l1'])]
    else:   # 모터1 몸체는 베이스에 고정 → 링크1 은 혼(축)에 붙은 팔
        link1 = [circ(a1), rect(a1, e1, n1, 0, G['l1'])]
    return link1 + [circ(a2), rect(a2, e2, n2, 0, G['l2'] - h), circ(tc)], (a1, a2)


# 모터 몸체를 어디에 붙였는지 (XM430 STL 외곽선을 그릴 위치)
#   'parent' : 몸체는 고정, 혼이 링크를 돌림  ← 기본
#              θ1 모터 = 센서 위에 고정 (몸체가 축 아래로 35.25 mm),  θ2 모터 = 링크1 끝에 고정 (링크1과 함께 움직임)
#   'link'   : 몸체가 그 관절이 돌리는 링크와 함께 회전 (workspaceV3.html 플래너의 가정)
MOTOR_MOUNT = {'θ1': 'parent', 'θ2': 'parent'}


def joint_frames(G, side, t1, t2):
    """[(축 위치, 링크 방향 e, 법선 n)] for 관절1, 관절2 + 각 관절의 부모 프레임"""
    s = 1 if side == 0 else -1
    T1, T2 = math.radians(t1), math.radians(t1 + t2)
    e0, n0 = np.array([0.0, 1.0]), np.array([s * 1.0, 0.0])
    e1, n1 = np.array([s * math.sin(T1), math.cos(T1)]), np.array([s * math.cos(T1), -math.sin(T1)])
    e2, n2 = np.array([s * math.sin(T2), math.cos(T2)]), np.array([s * math.cos(T2), -math.sin(T2)])
    a1 = np.array([-G['d'] / 2 if side == 0 else G['d'] / 2, 0.0])
    a2 = a1 + e1 * G['l1']
    return {'θ1': ((a1, e1, n1), (a1, e0, n0)), 'θ2': ((a2, e2, n2), (a2, e1, n1))}


def motor_world(outline, frame, mount):
    """모터 외곽선(모터 x,y; 원점=혼 축)을 관절 위치로. 모터 -Y(케이블 쪽, 35.25 mm)가
    'link' 이면 링크 끝 방향, 'parent' 이면 반대(부모 쪽) 방향을 향함"""
    o, e, n = frame
    u = -outline[:, 1] if mount == 'link' else outline[:, 1]
    return o + np.outer(u, e) + np.outer(outline[:, 0], n)


def obstacles(G, dy=0.0):
    """센서·브래킷 (workspaceV3.html 과 같은 배치). dy 만큼 아래로 내려서 그림"""
    out = []
    for sd in (0, 1):
        x = -G['d'] / 2 if sd == 0 else G['d'] / 2
        top = 26 + (23 if sd == 1 else 0)
        out.append((x - 22, -26 + dy, 44, 4, '브래킷'))
        out.append((x - 40, -top - 21 + dy, 80, 21, '센서 A' if sd == 0 else '센서 B'))
    out.append((G['d'] / 2 - 22, -49 + dy, 44, 23, '스페이서'))
    return out


# ---------------- 화면 ----------------
def setup_korean_font():
    from matplotlib import font_manager
    import glob
    names = {f.name for f in font_manager.fontManager.ttflist}
    for want in ('NanumGothic', 'Noto Sans CJK KR', 'Noto Sans CJK JP', 'UnDotum'):
        if want in names:
            plt.rcParams['font.family'] = [want, 'DejaVu Sans']
            plt.rcParams['font.monospace'] = ['DejaVu Sans Mono', want]
            return
    for path in glob.glob('/usr/share/fonts/**/NotoSansCJK-Regular.ttc', recursive=True) + \
            glob.glob('/usr/share/fonts/**/NanumGothic*.ttf', recursive=True):
        font_manager.fontManager.addfont(path)
        name = font_manager.FontProperties(fname=path).get_name()
        plt.rcParams['font.family'] = [name, 'DejaVu Sans']
        plt.rcParams['font.monospace'] = ['DejaVu Sans Mono', name]
        return


class Viewer:
    def __init__(self, G, title):
        setup_korean_font()
        plt.rcParams['axes.unicode_minus'] = False
        plt.ion()
        self.G = G
        self.fig, self.ax = plt.subplots(figsize=(8, 8.4))
        self.fig.canvas.manager.set_window_title(title)
        ax = self.ax
        ax.set_xlim(-140, 140); ax.set_ylim(-85, 205); ax.set_aspect('equal')
        ax.set_xticks(range(-140, 141, 20)); ax.set_yticks(range(-80, 201, 20))
        ax.grid(True, color='#e7e9e3', lw=0.8); ax.set_axisbelow(True)
        ax.set_xlabel('x [mm]'); ax.set_ylabel('y [mm]')
        self.motor = None
        try:
            from motor_shape import load_outline
            self.motor = load_outline()
        except Exception as ex:  # noqa
            print('모터 형상(XM430 STL)을 불러오지 못해 생략합니다:', ex)
        dy = 0.0
        if self.motor is not None and MOTOR_MOUNT['θ1'] == 'parent':
            dy = min(0.0, self.motor['outline'][:, 1].min() - (-22.0))   # 브래킷 윗면 = 모터 바닥
            ax.set_ylim(-85 + dy, 205)
        for x, y, w, h, name in obstacles(G, dy):
            ax.add_patch(Rectangle((x, y), w, h, fc='#e2e4de', ec='#9aa09a'))
            if name.startswith('센서'):
                ax.text(x + w / 2, y + h / 2, name, ha='center', va='center', fontsize=9, color='#61676d')
        self.plan = [[ax.add_patch(Polygon(np.zeros((3, 2)), closed=True, fc=fill, ec=col, lw=2, alpha=0.9))
                      for _ in range(5)] for col, fill in ((COL_L, FILL_L), (COL_R, FILL_R))]
        self.real = [[ax.add_patch(Polygon(np.zeros((3, 2)), closed=True, fill=False, ec='k', lw=1.6, ls='--', zorder=6))
                      for _ in range(5)] for _ in range(2)]
        self.motor_patches = []
        if self.motor is not None:
            for _ in range(4):   # 왼θ1, 왼θ2, 오른θ1, 오른θ2
                body = ax.add_patch(Polygon(np.zeros((3, 2)), closed=True, fc='#3b4045', ec='#1f2326', lw=1.0,
                                            alpha=0.8, zorder=3, visible=False))
                horn = ax.add_patch(Circle((0, 0), self.motor['horn_r'], fc='#8d949a', ec='#1f2326', lw=0.8,
                                           zorder=4, visible=False))
                hub = ax.add_patch(Circle((0, 0), self.motor['hub_r'], fc='#c9ced1', ec='#1f2326', lw=0.6,
                                          zorder=5, visible=False))
                self.motor_patches.append((body, horn, hub))
        self.obj = ax.add_patch(Circle((0, 0), G['R'], fc='#c9ced1', ec=COL_OBJ, lw=1.5, visible=False))
        self.obj_mark, = ax.plot([], [], color=COL_OBJ, lw=1.2)
        self.status = ax.text(0.01, 0.99, '', transform=ax.transAxes, va='top', fontsize=10,
                              bbox=dict(fc='white', ec='#d7dad3', alpha=0.9))
        self.info = ax.text(0.99, 0.99, '', transform=ax.transAxes, va='top', ha='right', fontsize=9, family=list(plt.rcParams['font.monospace']),
                            bbox=dict(fc='white', ec='#d7dad3', alpha=0.9))
        self.key = None
        self.fig.canvas.mpl_connect('key_press_event', self._on_key)
        self.fig.tight_layout()
        self.fig.show()

    def _on_key(self, ev):
        self.key = ev.key

    def alive(self):
        return plt.fignum_exists(self.fig.number)

    def _set_finger(self, patches, side, t1, t2):
        polys, _ = finger_polys(self.G, side, t1, t2)
        for p, xy in zip(patches, polys):
            p.set_xy(xy); p.set_visible(True)

    def _set_motors(self, pose):
        for k, (body, horn, hub) in enumerate(self.motor_patches):
            side, joint = divmod(k, 2)
            if pose is None:
                for p in (body, horn, hub):
                    p.set_visible(False)
                continue
            name = 'θ1' if joint == 0 else 'θ2'
            child, parent = joint_frames(self.G, side, pose[2 * side], pose[2 * side + 1])[name]
            mount = MOTOR_MOUNT[name]
            body.set_xy(motor_world(self.motor['outline'], child if mount == 'link' else parent, mount))
            horn.center = hub.center = tuple(child[0])
            for p in (body, horn, hub):
                p.set_visible(True)

    def update(self, plan=None, obj=None, real=None, status=None, info=None):
        if self.motor_patches:
            self._set_motors(real if real is not None else plan)   # 모터는 실제 각도(없으면 계획)로
        for side in (0, 1):
            if plan is not None:
                self._set_finger(self.plan[side], side, plan[2 * side], plan[2 * side + 1])
            else:
                for p in self.plan[side]:
                    p.set_visible(False)
            if real is not None:
                self._set_finger(self.real[side], side, real[2 * side], real[2 * side + 1])
            else:
                for p in self.real[side]:
                    p.set_visible(False)
        if obj is not None:
            x, y, phi = obj
            self.obj.center = (x, y); self.obj.set_visible(True)
            a = math.radians(phi)
            self.obj_mark.set_data([x, x + 0.8 * self.G['R'] * math.cos(a)], [y, y + 0.8 * self.G['R'] * math.sin(a)])
        else:
            self.obj.set_visible(False); self.obj_mark.set_data([], [])
        if status is not None:
            self.status.set_text(status)
        if info is not None:
            self.info.set_text(info)
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()

    def wait_continue(self, status, tick=None):
        """그래프 창 Space/Enter 또는 터미널 Enter 까지 대기. 대기 중 tick() 으로 화면 갱신"""
        print('\n' + status.replace('\n', '\n  ') + '\n  (그래프 창에서 Space/Enter, 또는 여기서 Enter)')
        self.status.set_text(status + '\n[Space/Enter 로 진행]')
        self.key = None
        while True:
            if not self.alive():
                raise KeyboardInterrupt
            if self.key in (' ', 'enter'):
                return
            if select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()
                return
            if tick:
                tick()
            self.fig.canvas.flush_events()
            time.sleep(0.04)


def angle_info(plan=None, real=None, cur=None):
    lines = ['관절        계획    실제   전류']
    for k, i in enumerate(IDS):
        p = f'{plan[k]:7.1f}' if plan is not None else '      -'
        r = f'{real[k]:7.1f}' if real is not None else '      -'
        c = f'{cur[k]:5.0f}mA' if cur is not None else ''
        lines.append(f'ID{i} {JOINT_NAMES[i]:<6}{p} {r}  {c}')
    return '\n'.join(lines)


# ---------------- 경로 ----------------
def load_traj(path):
    with open(path) as f:
        T = json.load(f)
    G = dict(DEFAULT_GEOMETRY)
    G.update({k: v for k, v in T['params'].items() if k in G})
    th = np.array([f['th'] for f in T['frames']], float)
    obj = np.array([f['obj'] for f in T['frames']], float)
    return T, G, th, obj


def interp(arr, s):
    """s ∈ [0,1] 위치의 프레임 보간"""
    x = s * (len(arr) - 1)
    k = min(int(x), len(arr) - 2)
    w = x - k
    return arr[k] * (1 - w) + arr[k + 1] * w


def describe_traj(T, th, duration):
    stop = T.get('stop')
    print(f'경로: {T.get("mode")} / {len(th)} 프레임 / 저장 {T.get("saved", "?")}')
    if stop:
        print(f'⚠ 플래너가 중간에 멈춘 경로입니다: {stop.get("why")} (프레임 {stop.get("frame")})')
    speed = np.abs(np.diff(th, axis=0)).max(axis=0) * (len(th) - 1) / duration
    print('최대 관절 속도 [°/s]: ' + ', '.join(f'ID{i} {v:.0f}' for i, v in zip(IDS, speed)))
    return speed


# ---------------- 모드 ----------------
def run_sim(T, G, th, obj, duration):
    describe_traj(T, th, duration)
    v = Viewer(G, '손가락 굴리기 - 시뮬레이션')
    print('창을 닫으면 종료합니다. 반복 재생합니다.')
    while v.alive():
        t0 = time.time()
        while v.alive():
            s = min((time.time() - t0) / duration, 1.0)
            p = interp(th, s)
            v.update(plan=p, obj=interp(obj, s),
                     status=f'시뮬레이션  {s * duration:5.1f} / {duration:.0f} s', info=angle_info(plan=p))
            if s >= 1:
                break
            time.sleep(1 / 30)
        end = time.time()
        while v.alive() and time.time() - end < 1.5:
            v.fig.canvas.flush_events(); time.sleep(0.05)


def run_live(G):
    calib = load_calib()
    hw = Fingers(calib)
    try:
        hw.clear_hw_errors()
        hw.setup_control()   # 캘리브레이션과 같은 모드(5)에서 읽기. 토크는 OFF
        hw.anchor()
        v = Viewer(G, '손가락 굴리기 - 실제 자세 (토크 OFF)')
        print('토크 OFF. 손가락을 손으로 움직이면 화면의 점선이 따라 움직여야 합니다. 창을 닫으면 종료.')
        lim = [(G['th1min'], G['th1max']), (G['th2min'], G['th2max'])] * 2
        while v.alive():
            a, cur = hw.read_angles()
            out = [JOINT_NAMES[i] for i, x, (lo, hi) in zip(IDS, a, lim) if not lo <= x <= hi]
            v.update(real=a, status='실제 자세 (검은 점선)\n손으로 움직여서 화면과 같은지 확인'
                     + (f'\n⚠ 관절 한계 밖: {", ".join(out)}' if out else ''),
                     info=angle_info(real=a, cur=cur))
            time.sleep(1 / CONTROL_HZ)
    finally:
        hw.restore()


def run_real(T, G, th, obj, args):
    calib = None if args.fake else load_calib()
    speed = describe_traj(T, th, args.duration)
    if speed.max() > 90:
        print(f'⚠ 관절 속도가 빠릅니다 (최대 {speed.max():.0f}°/s). --duration 을 늘리는 것을 권장합니다.')

    th_safe = np.array([clamp_to_limits(list(r), G)[0] for r in th])
    if np.abs(th_safe - th).max() > 0.5:
        print(f'⚠ 관절 한계를 넘는 프레임이 있어 한계값으로 잘랐습니다 (최대 {np.abs(th_safe - th).max():.1f}°)')
    th = th_safe

    def opened(a):
        a = list(a)
        a[0] -= args.open; a[2] -= args.open      # θ₁ 을 바깥으로 벌림
        return clamp_to_limits(a, G)[0]

    log_rows = []
    if args.fake:
        from finger_hw import SimFingers
        hw = SimFingers()
        print('[가상 모터] 실제 모터 대신 가상 손가락으로 재생합니다.')
    else:
        hw = Fingers(calib)
    v = None
    try:
        hw.clear_hw_errors()
        hw.setup_control()
        hw.anchor()
        hw.hold_current_pose()
        hw.set_velocity(args.vel)
        v = Viewer(G, '손가락 굴리기 - 실제 모터')

        def show(plan_a, status, show_obj=None):
            def tick():
                a, cur = hw.read_angles()
                v.update(plan=plan_a, obj=show_obj, real=a, info=angle_info(plan_a, a, cur))
            return tick

        start_open = opened(th[0])
        v.wait_continue('1) 토크를 켜고 파지 준비 자세(벌린 자세)로 이동합니다.\n   손가락 주변을 비워두세요.',
                        show(start_open, ''))
        hw.torque(True)
        ok = hw.move_and_wait(start_open, on_update=lambda a, c: v.update(plan=start_open, real=a, info=angle_info(start_open, a, c)))
        if not ok:
            print('⚠ 준비 자세에 도달하지 못했습니다 (간섭/전류 제한 확인)')

        v.wait_continue('2) 물체를 그림(회색 원) 위치에 놓고 진행하면 손가락을 오므려 잡습니다.',
                        show(start_open, '', obj[0]))
        ok = hw.move_and_wait(list(th[0]), tol_deg=4,
                              on_update=lambda a, c: v.update(plan=th[0], obj=obj[0], real=a, info=angle_info(th[0], a, c)))
        if not ok:
            print('  (물체에 닿아 목표각까지 못 간 관절이 있을 수 있습니다 — 전류 제한으로 그 힘으로 쥐고 있음)')

        v.wait_continue(f'3) 굴리기를 시작합니다 ({args.duration:.0f}초).\n   중단: Ctrl+C 또는 창 닫기 (토크 OFF)',
                        show(th[0], '', obj[0]))
        # 스트리밍 중 속도 상한: 계획 속도의 2배 (최소 20°/s)
        cap = {i: max(1, math.ceil(max(20.0, 2 * sp) / 6 / 0.229)) for i, sp in zip(IDS, speed)}
        hw.set_velocity(cap)
        t0 = time.time()
        while True:
            t = time.time() - t0
            s = min(t / args.duration, 1.0)
            p, o = interp(th, s), interp(obj, s)
            hw.send_angles(p)
            a, cur = hw.read_angles()
            log_rows.append([round(t, 3)] + [round(x, 2) for x in p] + [round(x, 2) for x in a] + [round(x) for x in cur])
            v.update(plan=p, obj=o, real=a, status=f'굴리는 중  {t:5.1f} / {args.duration:.0f} s',
                     info=angle_info(p, a, cur))
            if not v.alive():
                raise KeyboardInterrupt
            if s >= 1:
                break
            time.sleep(max(0.0, 1 / CONTROL_HZ - (time.time() - t0 - t)))

        hw.set_velocity(args.vel)
        end_open = opened(th[-1])
        v.wait_continue('4) 완료. 진행하면 손가락을 벌려 물체를 놓고 토크를 끕니다.\n   물체를 받을 준비를 하세요.',
                        show(th[-1], '', obj[-1]))
        hw.move_and_wait(end_open, on_update=lambda a, c: v.update(plan=end_open, real=a, info=angle_info(end_open, a, c)))
        print('완료')
    except KeyboardInterrupt:
        print('\n중단 → 토크 OFF')
    finally:
        hw.restore()
        if log_rows:
            os.makedirs(os.path.join(HERE, 'data'), exist_ok=True)
            path = os.path.join(HERE, 'data', time.strftime('finger_roll_%Y%m%d_%H%M%S.csv'))
            with open(path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t'] + [f'plan_{i}' for i in IDS] + [f'real_{i}' for i in IDS] + [f'current_mA_{i}' for i in IDS])
                w.writerows(log_rows)
            print('기록 저장:', path)
        if v is not None and v.alive():
            v.status.set_text('종료 (토크 OFF). 창을 닫으세요.')
            plt.ioff(); plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('traj', nargs='?', help='workspaceV3.html 에서 저장한 경로 JSON')
    ap.add_argument('--sim', action='store_true', help='모터 없이 시뮬레이션만')
    ap.add_argument('--live', action='store_true', help='토크 OFF 실시간 자세 표시')
    ap.add_argument('--fake', action='store_true', help='가상 모터로 실제 재생 순서 확인')
    ap.add_argument('--duration', type=float, default=30.0)
    ap.add_argument('--open', type=float, default=15.0)
    ap.add_argument('--vel', type=int, default=30)
    args = ap.parse_args()

    try:
        if args.live:
            G = load_traj(args.traj)[1] if args.traj else dict(DEFAULT_GEOMETRY)
            run_live(G)
            return
        if not args.traj:
            ap.error('경로 JSON 이 필요합니다 (또는 --live)')
        T, G, th, obj = load_traj(args.traj)
        if args.sim:
            run_sim(T, G, th, obj, args.duration)
        else:
            run_real(T, G, th, obj, args)
    except KeyboardInterrupt:
        print('\n종료')


if __name__ == '__main__':
    main()
```

### A5. `motor_shape.py` — XM430 STL 외곽선 (83줄)

```python
"""XM430 STL → 운동 평면(모터 XY) 외곽선. 처음 한 번 계산해서 XM430_motor/XM430_outline.json 에 저장

모터 좌표 (XM430_motor/motor_spec.json): 원점 = 혼 회전축, +Z = 혼 방향(운동 평면의 법선)
  x: -14.25 ~ 14.25 (폭 28.5),  y: -35.25 ~ 11.25 (길이 46.5, -Y = 케이블 쪽)
"""
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
STL_PATH = os.path.join(HERE, 'XM430_motor', 'XM430_motor.stl')
CACHE_PATH = os.path.join(HERE, 'XM430_motor', 'XM430_outline.json')
RES = 0.1   # mm/pixel


def read_stl(path):
    data = open(path, 'rb').read()
    n = int.from_bytes(data[80:84], 'little')
    rec = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    return np.frombuffer(data[84:84 + 50 * n], dtype=rec)['v'].astype(float)


def compute_outline(path=STL_PATH):
    from PIL import Image, ImageDraw
    import contourpy

    tris = read_stl(path)
    xy = tris[:, :, :2]
    lo = xy.reshape(-1, 2).min(0) - 1.0
    hi = xy.reshape(-1, 2).max(0) + 1.0
    W, H = np.ceil((hi - lo) / RES).astype(int) + 1
    img = Image.new('L', (W, H), 0)
    draw = ImageDraw.Draw(img)
    px = (xy - lo) / RES
    for t in px:                      # Z 방향으로 투영한 삼각형을 전부 칠해서 실루엣 만들기
        draw.polygon([tuple(p) for p in t], fill=255)
    mask = np.asarray(img, float) / 255.0
    gx = lo[0] + np.arange(W) * RES
    gy = lo[1] + np.arange(H) * RES
    lines = contourpy.contour_generator(gx, gy, mask).lines(0.5)
    outer = max(lines, key=len)                 # 가장 긴 외곽선 = 몸체 실루엣
    keep = [outer[0]]
    for p in outer[1:]:                          # 0.3 mm 간격으로 줄이기
        if np.hypot(*(p - keep[-1])) >= 0.3:
            keep.append(p)

    V = tris.reshape(-1, 3)
    zmax = V[:, 2].max()
    horn = V[V[:, 2] > zmax - 6.5]              # 혼(원판 + 허브) 부분 (몸체 윗면 z≈16.5 제외)
    r = np.hypot(horn[:, 0], horn[:, 1])
    hub = V[V[:, 2] > zmax - 4.5]
    return {
        'outline': np.round(np.array(keep), 3).tolist(),
        'horn_r': round(float(r.max()), 2),
        'hub_r': round(float(np.hypot(hub[:, 0], hub[:, 1]).max()), 2),
        'bbox': [lo.tolist(), hi.tolist()],
        'source': os.path.basename(path),
    }


def load_outline():
    """캐시가 있으면 읽고, 없으면 STL 에서 계산 후 저장. STL 이 없으면 None"""
    if os.path.exists(CACHE_PATH) and (not os.path.exists(STL_PATH)
                                       or os.path.getmtime(CACHE_PATH) >= os.path.getmtime(STL_PATH)):
        with open(CACHE_PATH) as f:
            d = json.load(f)
    elif os.path.exists(STL_PATH):
        print('XM430 STL 외곽선 계산 중... (처음 한 번만)')
        d = compute_outline()
        with open(CACHE_PATH, 'w') as f:
            json.dump(d, f)
    else:
        return None
    d['outline'] = np.array(d['outline'])
    return d


if __name__ == '__main__':
    d = load_outline()
    o = d['outline']
    print(f"점 {len(o)}개, x {o[:, 0].min():.2f}~{o[:, 0].max():.2f}, y {o[:, 1].min():.2f}~{o[:, 1].max():.2f}, "
          f"혼 r={d['horn_r']}, 허브 r={d['hub_r']}")
```

### A6. `move_angles.py` — 모터별 각도·속도 (233줄)

```python
"""모터마다 각도(도, 0~360)를 따로 지정해서 동시에 이동

사용법
  1) 한 번만 이동:   python3 move_angles.py 90 180 45 270
                     → ID1=90°, ID2=180°, ID3=45°, ID4=270°
  2) 대화형 모드:    python3 move_angles.py
                     → 각도 4개를 계속 입력 (토크 유지), q 입력 시 종료
     대화형에서 '-' 를 넣으면 그 모터는 현재 위치 유지  예) 90 - - 270

속도 (모터별)
  - 기본값: 아래 PROFILE_VELOCITY 딕셔너리에서 수정
  - 한 번만 이동할 때: python3 move_angles.py 90 180 45 270 --vel 30 80 30 80
  - 대화형 모드에서:   > v 30 80 - 100     ('-' 는 기존 속도 유지)
  - 단위: 1 = 0.229 rpm (50 ≈ 11.5 rpm), 0 = 최대 속도

각도 기준: 0° = 0, 180° = 2048(중앙), 360° = 4095
"""
import sys
import time
from dynamixel_sdk import *

# --- 설정 ---
DXL_IDS = [1, 2, 3, 4]
BAUDRATE = 57600
DEVICENAME = '/dev/ttyUSB0'
PROTOCOL_VERSION = 2.0
# 모터별 이동 속도 (작을수록 느림, 0 = 최대속도, 1 = 0.229 rpm)
PROFILE_VELOCITY = {
    1: 50,
    2: 50,
    3: 50,
    4: 50,
}
TOLERANCE = 15          # 도착 판정 오차 (틱)
TIMEOUT_SEC = 10

ADDR_DRIVE_MODE = 10
ADDR_HW_ERROR = 70
ADDR_TORQUE_ENABLE = 64
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
ADDR_MAX_POS_LIMIT = 48
ADDR_MIN_POS_LIMIT = 52

port = PortHandler(DEVICENAME)
pkt = PacketHandler(PROTOCOL_VERSION)
sync_write = GroupSyncWrite(port, pkt, ADDR_GOAL_POSITION, 4)
sync_read = GroupSyncRead(port, pkt, ADDR_PRESENT_POSITION, 4)
limits = {}


def deg_to_tick(deg):
    return int(round(deg / 360 * 4096))


def tick_to_deg(tick):
    return tick * 360 / 4096


def check(dxl_id, result, error, what):
    if result != COMM_SUCCESS:
        raise RuntimeError(f'[ID:{dxl_id}] {what}: {pkt.getTxRxResult(result)}')
    if error != 0:
        raise RuntimeError(f'[ID:{dxl_id}] {what}: {pkt.getRxPacketError(error)}')


def read_positions():
    if sync_read.txRxPacket() != COMM_SUCCESS:
        raise RuntimeError('Sync Read 실패')
    out = {}
    for i in DXL_IDS:
        v = sync_read.getData(i, ADDR_PRESENT_POSITION, 4)
        out[i] = v - (1 << 32) if v > 0x7FFFFFFF else v
    return out


def show(pos, goals=None):
    parts = []
    for i in DXL_IDS:
        s = f'ID{i}: {tick_to_deg(pos[i]):6.1f}°'
        if goals:
            s += f'→{tick_to_deg(goals[i]):6.1f}°'
        parts.append(s)
    print('  ' + ' | '.join(parts))


def move_to_angles(angles):
    """angles: {id: 각도(도) 또는 None(현재 위치 유지)}"""
    current = read_positions()
    goals = {}
    for i in DXL_IDS:
        if angles.get(i) is None:
            goals[i] = current[i]
            continue
        tick = deg_to_tick(angles[i])
        lo, hi = limits[i]
        if not lo <= tick <= hi:
            clamped = min(max(tick, lo), hi)
            print(f'  ⚠ ID{i}: {angles[i]}° 는 리밋({tick_to_deg(lo):.0f}°~{tick_to_deg(hi):.0f}°) 밖 → '
                  f'{tick_to_deg(clamped):.1f}° 로 제한')
            tick = clamped
        goals[i] = tick

    sync_write.clearParam()
    for i, g in goals.items():
        sync_write.addParam(i, list(g.to_bytes(4, 'little')))
    sync_write.txPacket()

    start = time.time()
    while time.time() - start < TIMEOUT_SEC:
        pos = read_positions()
        show(pos, goals)
        if all(abs(goals[i] - pos[i]) <= TOLERANCE for i in DXL_IDS):
            print('  도착')
            return
        time.sleep(0.1)
    print('  ⚠ 타임아웃 (부하/기구 간섭 확인)')


def set_velocities(vels):
    """vels: {id: 속도 또는 None(유지)}"""
    for i in DXL_IDS:
        v = vels.get(i)
        if v is None:
            continue
        v = int(v)
        if not 0 <= v <= 32767:
            raise ValueError(f'ID{i} 속도 {v} 는 범위(0~32767) 밖')
        check(i, *pkt.write4ByteTxRx(port, i, ADDR_PROFILE_VELOCITY, v), 'profile vel')
        PROFILE_VELOCITY[i] = v
    print('  속도: ' + ' | '.join(
        f'ID{i}: {PROFILE_VELOCITY[i]} ({"최대" if PROFILE_VELOCITY[i] == 0 else f"{PROFILE_VELOCITY[i] * 0.229:.1f}rpm"})'
        for i in DXL_IDS))


def parse(tokens):
    # "90,90,90,90" / "[90, 90, 90, 90]" / "90 90 90 90" 모두 허용
    text = ' '.join(tokens).replace(',', ' ').replace('[', ' ').replace(']', ' ')
    tokens = text.split()
    if len(tokens) == 1:                 # 숫자 하나 → 모든 모터에 같은 값
        tokens = tokens * len(DXL_IDS)
    if len(tokens) != len(DXL_IDS):
        raise ValueError(f'값을 {len(DXL_IDS)}개 입력하세요 (ID {DXL_IDS} 순서)  예) 90 90 90 90  또는  90')
    try:
        return {i: (None if t == '-' else float(t)) for i, t in zip(DXL_IDS, tokens)}
    except ValueError:
        raise ValueError(f'숫자 또는 - 만 입력하세요: {tokens}')


if not port.openPort():
    print('Failed to open the port'); quit()
if not port.setBaudRate(BAUDRATE):
    print('Failed to set baudrate'); quit()

HW_ERROR_NAMES = {0: '입력 전압 이상', 2: '과열', 3: '엔코더 이상', 4: '전기 충격', 5: '과부하(Overload)'}


def clear_hw_errors():
    """Hardware Error Status 확인 → 에러가 있으면 원인 출력 후 재부팅 여부 질문"""
    for i in DXL_IDS:
        he, r, _ = pkt.read1ByteTxRx(port, i, ADDR_HW_ERROR)
        if r != COMM_SUCCESS:
            raise RuntimeError(f'[ID:{i}] 응답 없음: {pkt.getTxRxResult(r)}')
        if he == 0:
            continue
        names = [n for b, n in HW_ERROR_NAMES.items() if he >> b & 1]
        print(f'⚠ ID{i} 하드웨어 에러: {names}')
        if he & 0b100000:
            print('  → 이동 중 걸리거나 부딪혀 힘이 과하게 걸린 것. 기구 간섭 여부를 먼저 확인하세요.')
        if input(f'  ID{i} 재부팅해서 에러를 지울까요? (y/n) ').strip().lower() != 'y':
            raise RuntimeError(f'ID{i} 에러 상태로는 제어 불가')
        pkt.reboot(port, i)
        time.sleep(1)
        print(f'  ID{i} 재부팅 완료')


torque_on = []
try:
    clear_hw_errors()
    for i in DXL_IDS:
        lo, r, e = pkt.read4ByteTxRx(port, i, ADDR_MIN_POS_LIMIT)
        check(i, r, e, 'min limit')
        hi, r, e = pkt.read4ByteTxRx(port, i, ADDR_MAX_POS_LIMIT)
        check(i, r, e, 'max limit')
        limits[i] = (lo, hi)
        sync_read.addParam(i)

    args = sys.argv[1:]
    angle_args, vel_args = args, None
    if '--vel' in args:
        k = args.index('--vel')
        angle_args, vel_args = args[:k], args[k + 1:]

    # Drive Mode = 0 (속도 기반 프로파일). 4(시간 기반)이면 PROFILE_VELOCITY 가 '이동 시간(ms)'으로 해석됨
    for i in DXL_IDS:
        pkt.write1ByteTxRx(port, i, ADDR_TORQUE_ENABLE, 0)   # EEPROM 수정은 토크 OFF 상태에서만
        check(i, *pkt.write1ByteTxRx(port, i, ADDR_DRIVE_MODE, 0), 'drive mode')

    set_velocities(parse(vel_args) if vel_args else dict(PROFILE_VELOCITY))
    for i in DXL_IDS:
        check(i, *pkt.write1ByteTxRx(port, i, ADDR_TORQUE_ENABLE, 1), 'torque on')
        torque_on.append(i)

    print('현재 각도:')
    show(read_positions())

    if angle_args:
        move_to_angles(parse(angle_args))
    else:
        print(f'\n각도 {len(DXL_IDS)}개 입력 (ID {DXL_IDS} 순서, 유지는 -, 종료는 q)')
        print(f'속도 변경은 v 로 시작  예) v 30 80 - 100')
        while True:
            line = input('> ').strip()
            if line.lower() in ('q', 'quit', 'exit'):
                break
            if not line:
                continue
            try:
                tokens = line.split()
                if tokens[0].lower() == 'v':
                    set_velocities(parse(tokens[1:]))
                else:
                    move_to_angles(parse(tokens))
            except ValueError as ex:
                print(' ', ex)
except KeyboardInterrupt:
    print('\n중단')
finally:
    # 종료 시 토크 OFF (기구에 하중이 걸려 있으면 처질 수 있음)
    for i in torque_on:
        pkt.write1ByteTxRx(port, i, ADDR_TORQUE_ENABLE, 0)
    port.closePort()
```

### A7. `test_4motors.py` — 4개 동시 구동 테스트 (109줄)

```python
"""XM430-W350-R 여러 개 동시 제어 테스트 (Sync Write / Sync Read)
각 모터를 현재 위치 기준 (중앙 방향으로) STEP 만큼 움직였다가 원위치로 복귀.
실행: python3 test_4motors.py
"""
from dynamixel_sdk import *
import time

# --- 설정 (scan_motors.py 결과로 수정) ---
DXL_IDS = [1, 2, 3, 4]
BAUDRATE = 57600
DEVICENAME = '/dev/ttyUSB0'
PROTOCOL_VERSION = 2.0

STEP = 300          # 이동량 (4096 = 360°, 300 ≈ 26°). 기구가 조립돼 있으면 작게 시작
TOLERANCE = 15
TIMEOUT_SEC = 5

# XM430-W350 Control Table
ADDR_OPERATING_MODE = 11
ADDR_TORQUE_ENABLE = 64
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
PROFILE_VELOCITY = 50   # 천천히 (0 = 최대속도)

port = PortHandler(DEVICENAME)
pkt = PacketHandler(PROTOCOL_VERSION)
sync_write = GroupSyncWrite(port, pkt, ADDR_GOAL_POSITION, 4)
sync_read = GroupSyncRead(port, pkt, ADDR_PRESENT_POSITION, 4)


def check(dxl_id, result, error, what):
    if result != COMM_SUCCESS:
        raise RuntimeError(f'[ID:{dxl_id}] {what}: {pkt.getTxRxResult(result)}')
    if error != 0:
        raise RuntimeError(f'[ID:{dxl_id}] {what}: {pkt.getRxPacketError(error)}')


def to_signed(v):
    return v - (1 << 32) if v > 0x7FFFFFFF else v


def read_positions():
    if sync_read.txRxPacket() != COMM_SUCCESS:
        raise RuntimeError('Sync Read 실패')
    return {i: to_signed(sync_read.getData(i, ADDR_PRESENT_POSITION, 4)) for i in DXL_IDS}


def move_to(goals):
    sync_write.clearParam()
    for i, g in goals.items():
        sync_write.addParam(i, list((g & 0xFFFFFFFF).to_bytes(4, 'little')))
    sync_write.txPacket()
    start = time.time()
    while time.time() - start < TIMEOUT_SEC:
        pos = read_positions()
        print('  ' + ' | '.join(f'ID{i}: {pos[i]:5d}→{goals[i]:5d}' for i in DXL_IDS))
        if all(abs(goals[i] - pos[i]) <= TOLERANCE for i in DXL_IDS):
            return True
        time.sleep(0.1)
    print('  ⚠ 타임아웃 (리밋/부하/기구 간섭 확인)')
    return False


if not port.openPort():
    print('Failed to open the port'); quit()
if not port.setBaudRate(BAUDRATE):
    print('Failed to set baudrate'); quit()

torque_on = []
try:
    # 0) 실제 연결된 모터 자동 탐지 (설정한 DXL_IDS 대신 사용)
    detected = [i for i in range(0, 21) if pkt.ping(port, i)[1] == COMM_SUCCESS]
    if detected:
        DXL_IDS = detected
    print('사용할 모터 ID:', DXL_IDS)

    # 1) 연결 및 모드 확인
    for i in DXL_IDS:
        model, r, e = pkt.ping(port, i)
        check(i, r, e, 'ping')
        mode, r, e = pkt.read1ByteTxRx(port, i, ADDR_OPERATING_MODE)
        check(i, r, e, 'read mode')
        print(f'ID {i}: model {model}, operating mode {mode}')
        if mode not in (3, 4):
            raise RuntimeError(f'ID {i} 가 위치제어 모드(3)가 아님 → Wizard에서 Operating Mode=3 설정')
        sync_read.addParam(i)

    # 2) 속도 제한 + 토크 ON
    for i in DXL_IDS:
        check(i, *pkt.write4ByteTxRx(port, i, ADDR_PROFILE_VELOCITY, PROFILE_VELOCITY), 'profile vel')
        check(i, *pkt.write1ByteTxRx(port, i, ADDR_TORQUE_ENABLE, 1), 'torque on')
        torque_on.append(i)

    home = read_positions()
    print('시작 위치:', home)

    # 3) +STEP 이동 → 원위치 복귀
    # 리밋 초과 방지: 중앙(2048) 방향으로 STEP 이동
    print(f'\n▶ 중앙 방향으로 {STEP} 이동')
    move_to({i: home[i] + (STEP if home[i] < 2048 else -STEP) for i in DXL_IDS})
    time.sleep(0.5)
    print('\n▶ 원위치 복귀')
    move_to(home)
    print('\n완료')
finally:
    for i in torque_on:
        pkt.write1ByteTxRx(port, i, ADDR_TORQUE_ENABLE, 0)
    port.closePort()
```

### A8. `scan_motors.py` — 스캔 (57줄)

```python
"""연결된 DYNAMIXEL 모터의 ID / Baudrate / 상태를 스캔 (Wizard Scan 대용)
실행: python3 scan_motors.py
※ Wizard는 완전히 종료한 상태에서 실행할 것
"""
from dynamixel_sdk import *

DEVICENAME = '/dev/ttyUSB0'
PROTOCOL_VERSION = 2.0
BAUDRATES = [57600, 1000000, 115200]

ADDR_MODEL_NUMBER = 0
ADDR_OPERATING_MODE = 11
ADDR_MIN_POS_LIMIT = 52
ADDR_MAX_POS_LIMIT = 48
ADDR_TORQUE_ENABLE = 64
ADDR_HW_ERROR = 70
ADDR_PRESENT_POSITION = 132
ADDR_PRESENT_VOLTAGE = 144

port = PortHandler(DEVICENAME)
pkt = PacketHandler(PROTOCOL_VERSION)
if not port.openPort():
    print(f'포트 열기 실패: {DEVICENAME} (권한/Wizard 실행 여부 확인)')
    quit()

found = {}
try:
    for baud in BAUDRATES:
        port.setBaudRate(baud)
        ids = [i for i in range(0, 253) if pkt.ping(port, i)[1] == COMM_SUCCESS]
        for dxl_id in ids:
            found[dxl_id] = baud
        print(f'[{baud} bps] ' + (f'발견: ID {ids}' if ids else '없음'))
        if ids:
            break

    if not found:
        print('\n모터를 찾지 못함 → 12V 전원/허브 스위치/4핀 결선 확인')
    else:
        print('\n--- 상세 정보 ---')
        for dxl_id in sorted(found):
            port.setBaudRate(found[dxl_id])
            r = lambda addr, n: (pkt.read1ByteTxRx if n == 1 else
                                 pkt.read2ByteTxRx if n == 2 else
                                 pkt.read4ByteTxRx)(port, dxl_id, addr)[0]
            pos = r(ADDR_PRESENT_POSITION, 4)
            if pos > 0x7FFFFFFF:
                pos -= 1 << 32
            print(f'ID {dxl_id:3d} | baud {found[dxl_id]} | model {r(ADDR_MODEL_NUMBER, 2)} '
                  f'| mode {r(ADDR_OPERATING_MODE, 1)} | torque {r(ADDR_TORQUE_ENABLE, 1)} '
                  f'| pos {pos} | limit {r(ADDR_MIN_POS_LIMIT, 4)}~{r(ADDR_MAX_POS_LIMIT, 4)} '
                  f'| {r(ADDR_PRESENT_VOLTAGE, 2) / 10:.1f}V | HW err {r(ADDR_HW_ERROR, 1)}')
        if len(set(found.values())) > 1:
            print('\n⚠ 모터별 Baudrate가 다름 → Wizard에서 하나로 통일 필요')
        print(f'\n→ test_4motors.py 의 DXL_IDS = {sorted(found)} , BAUDRATE = {list(found.values())[0]}')
finally:
    port.closePort()
```

### A9. `set_id.py` — ID 변경 (40줄)

```python
"""모터 ID 변경 — 반드시 모터를 '1개만' 연결한 상태에서 실행
사용: python3 set_id.py <새 ID>      예) python3 set_id.py 3
"""
import sys
from dynamixel_sdk import *

DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 57600
ADDR_ID = 7
ADDR_TORQUE_ENABLE = 64

if len(sys.argv) != 2:
    print(__doc__); quit()
new_id = int(sys.argv[1])
assert 0 <= new_id <= 252

port = PortHandler(DEVICENAME)
pkt = PacketHandler(2.0)
if not port.openPort() or not port.setBaudRate(BAUDRATE):
    print('포트 열기 실패'); quit()

try:
    data, result = pkt.broadcastPing(port)
    ids = sorted(data.keys()) if result == COMM_SUCCESS else []
    if len(ids) != 1:
        print(f'발견된 ID: {ids} → 모터를 정확히 1개만 연결하세요 (같은 ID 여러 개면 충돌)')
        quit()
    old_id = ids[0]
    if old_id == new_id:
        print(f'이미 ID {new_id} 입니다.'); quit()

    pkt.write1ByteTxRx(port, old_id, ADDR_TORQUE_ENABLE, 0)   # EEPROM 수정은 토크 OFF 필요
    r, e = pkt.write1ByteTxRx(port, old_id, ADDR_ID, new_id)
    if r != COMM_SUCCESS or e != 0:
        print('변경 실패:', pkt.getTxRxResult(r), pkt.getRxPacketError(e)); quit()

    _, r, _ = pkt.ping(port, new_id)
    print(f'ID {old_id} → {new_id} 변경 ' + ('성공' if r == COMM_SUCCESS else '확인 실패'))
finally:
    port.closePort()
```

### A10. `workspaceV3.html` — V2 대비 추가한 부분

재생 속도 선택 옆 버튼:

```html
<button type="button" id="save" title="계산된 관절각 경로를 모터 재생용 JSON으로 저장">경로 저장 (JSON)</button>
```

스크립트 (`$("params")` submit 핸들러 아래):

```javascript
$("save").addEventListener("click", () => {
  // export for finger_roll.py: th = [왼손 θ1, 왼손 θ2, 오른손 θ1, 오른손 θ2] (= ID 1..4), obj = [x, y, 회전°]
  if (!F.length || $("run").disabled) { $("phase").textContent = "경로 계산이 끝난 뒤 저장하세요"; return; }
  const { onProgress, ...params } = P, r3 = v => Math.round(v * 1000) / 1000;
  const data = { source: "workspaceV3.html", mode: $("mode").value, saved: new Date().toISOString(), params, stop: F[0].stop || null,
    frames: F.map(f => ({ th: f.x.slice(0, 4).map(r3), obj: f.x.slice(4, 7).map(r3), phase: f.phase, slip: [r3(f.slipL), r3(f.slipR)] })) };
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob([JSON.stringify(data)], { type: "application/json" }));
  a.download = `finger_traj_${$("mode").value}.json`; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 1000);
});
```
