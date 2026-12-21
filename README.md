# in_hand_project

## 폴더 구성

| 경로 | 내용 |
|---|---|
| [`jyahn/`](jyahn/README.md) | 두 손가락 접촉점 추정 비교, 자동 오차 측정, MuJoCo 모델 |
| `test_motor.py` | 모터 테스트 |
| `adin_aft200d80_eCANSender/` | AFT200-D80 + eCAN TCP 송수신, CSV 로그, 플롯 (개인 저장소, 라이선스 없음) |
| `reference/Neuromeka_AFT200-D80-C/` | 참고용 일부 체크아웃. CAN 프로토콜 문서, USB-CAN 샘플 코드 |

프로토콜 문서: `reference/Neuromeka_AFT200-D80-C/[기타]/CAN_Protocol_Specification.md`

참고 저장소의 CAD, 매뉴얼 PDF, uCAN 설치파일은 용량 때문에 받지 않았습니다.
필요하면 해당 폴더에서 `git sparse-checkout disable`을 실행하세요.

## AFT200 + eCAN 설정

### PC 경로

Wi-Fi도 192.168.0.x 대역이면 eCAN으로 가는 패킷만 유선으로 보내야 합니다. 재부팅하면 사라집니다.

```bash
sudo ip addr add 192.168.0.220/32 dev enp3s0
sudo ip route add 192.168.0.223/32 dev enp3s0 src 192.168.0.220
sudo ip neigh flush 192.168.0.223
ip neigh show 192.168.0.223   # MAC이 00:05:f4로 시작해야 eCAN
```

### eCAN 웹 설정

`http://192.168.0.223` (ecan / 99999999). 변경 후 Submit, Reboot.

| 항목 | 값 |
|---|---|
| Operation Mode | TCP Server |
| Local Port | 4001 |
| TCP No-delay | Enable |
| Baudrate | 1000 kbps (참고 저장소 설정값, AIDIN 공식 문서에서는 미확인) |
| Acceptance Spec / ID / MASK | B / 0 / 0 |

### 배선

| 신호 | 센서 케이블 | eCAN DB9 |
|---|---|---|
| CAN H | 노랑/검정 점 | 7 |
| CAN L | 분홍/검정 점 | 2 |
| GND | 회색/검정 점 | 6 |
| 5V | 주황/검정 점 | 안정된 5V 전원 (9번 핀도 5V 입력) |

전원을 끄고 CAN H-L 사이 저항이 60Ω이 아니면 eCAN DIP 스위치 2, 3번을 함께 ON.

## F/T 값 읽기

현재 eCAN IP는 `192.168.0.21`입니다. 위 명령의 `.223` 대신 이 주소를 사용합니다.

```bash
python3 ft_reader.py                          # N, Nm 출력 (Ctrl+C로 종료)
python3 ft_reader.py --duration 10 --csv ft.csv
python3 ft_reader.py --bias                   # 무부하 상태에서 영점 후 시작
python3 ft_reader.py --rate 1000
```

## ROS2 / rqt_plot

`ft_reader.py`와 동시에 실행하지 마세요. eCAN 연결을 함께 쓰게 됩니다.

```bash
python3 ft_ros2_node.py                              # /aft200/wrench 발행
python3 ft_ros2_node.py --ros-args -p bias:=true -p rate:=200

ros2 run rqt_plot rqt_plot \
  /aft200/wrench/wrench/force/x /aft200/wrench/wrench/force/y /aft200/wrench/wrench/force/z
```

### 센서 잡음 기록 (항상 켜짐)

`ft_ros2_node.py`가 돌 때마다(`contact_demo.launch.py` 포함) 원본 샘플을 1초씩 묶어 축별 평균, std, p-p를
`logs/ft_noise/ft_noise_<can0|can1|ecan>_<날짜>.csv`에 한 줄씩 추가합니다. 센서당 약 0.6 MB/h이고, 원본 1 kHz 샘플은 저장하지 않습니다.
끄려면 `-p noise_log:=false`를 줍니다.

```bash
python3 ft_noise_report.py                 # 센서별 잡음 바닥(가장 조용한 10% 구간) + 전체 중앙값
python3 ft_noise_report.py --by-day        # 날짜별 (변화 추적)
python3 ft_noise_report.py --day 20261211
python3 ft_noise_report.py --raw can0_1kg  # 원본 샘플 CSV(ft_reader.py --csv 등)도 같은 방식으로
```

2026-12-11 측정값(hand 장착, 원본 1 kHz, 필터 전): std는 F 약 0.23–0.34 N, M 13–39 mNm이고, 1초 p-p는 F 약 1.5–2.0 N입니다. can0과 can1이 비슷합니다.

## eCANSender 실행 (원본 도구)

```bash
cd adin_aft200d80_eCANSender
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
# config.py의 TCP_IP를 "192.168.0.223"으로 수정
python3 can_sender.py
```

- `config.py`의 `CAN_ID`는 실제로는 센서 ID(송신 데이터 첫 바이트)입니다. CAN 프레임 ID는 `0x102`로 고정입니다.
- 로그(`logs/rx_log.csv`)는 raw 바이트입니다. N, Nm 변환은 하지 않습니다.
- 수신을 `recv(14)` 단위로 하므로 고속 출력에서 패킷이 쪼개지면 프레임이 밀릴 수 있습니다.

## 프로토콜 요약

eCAN 프레임 14바이트: `TYPE(1) ID(4) DLC(1) DATA(8)`. 표준 데이터 프레임은 TYPE `0x04`.

| 동작 | 전송 바이트 (센서 ID 1) |
|---|---|
| 연속 출력 시작 (온도 보상) | `04 00 00 01 02 06 01 03 01 00 00 00 00 00` |
| Bias (온도 보상) | `04 00 00 01 02 06 01 02 01 00 00 00 00 00` |
| 출력 1000Hz 설정 | `04 00 00 01 02 06 01 05 03 E8 00 00 00 00` |

수신 프레임의 `[4]`가 CAN ID 하위 바이트(힘 = 센서 ID, 토크 = 센서 ID + 1)이고, `[6:12]`가 값입니다.

- 값 = 상위 바이트 × 256 + 하위 바이트 (Fx/Tx, Fy/Ty, Fz/Tz 순서)
- 힘[N] = raw / 100 - 300
- 토크[Nm] = raw / 500 - 50

명령 표는 참고 저장소의 프로토콜 문서가 출처이며, 실제 센서로는 아직 시험하지 않았습니다.
사용 전 최소 10분, 권장 30분 예열.

## 손가락 굴리기 (DYNAMIXEL XM430 × 4)

ID1 = 왼손 θ₁, ID2 = 왼손 θ₂, ID3 = 오른손 θ₁, ID4 = 오른손 θ₂ (57600 bps, `/dev/ttyUSB0`)

| 파일 | 내용 |
|---|---|
| `workspaceV3.html` | 손가락 굴리기 플래너 + `경로 저장 (JSON)` 버튼 |
| `finger_calibrate.py` | 관절 0점(손가락 편 자세)·굽힘 방향 측정 → `finger_calib.json` |
| `finger_roll.py` | `--sim` 시뮬레이션, `--fake` 가상 모터 재생, `--live` 실제 자세 표시, 인자 없이 실제 모터 재생 (기록: `data/finger_roll_*.csv`) |
| `finger_joint.py` | 관절각(θ₁, θ₂) 직접 제어. `--sim` 이면 모터 없이 |
| `finger_hw.py` | 공통 모터 코드. Current-based Position(5) 모드, 관절별 전류 제한 `GOAL_CURRENT` |
| `move_angles.py`, `scan_motors.py`, `set_id.py`, `test_4motors.py` | 모터 단독 테스트용 |

실물 없이 확인:
```bash
python3 finger_joint.py --sim                                       # 관절각 입력 → 가상 손가락 (모터 불필요)
python3 finger_roll.py data/finger_traj_tip_example.json --sim      # 플래너 경로 애니메이션
python3 finger_roll.py data/finger_traj_tip_example.json --fake     # 실제 재생 순서를 가상 모터로
python3 finger_calibrate.py --here && python3 finger_joint.py       # 모터만 있을 때: 실제 모터 각도로 가상 손가락이 움직임
```

조립 후:
```bash
python3 finger_calibrate.py                                   # 조립 후 1회
python3 finger_roll.py --live                                 # 캘리브레이션 확인
python3 finger_roll.py ~/Downloads/finger_traj_tip.json --sim # 시뮬레이션
python3 finger_roll.py ~/Downloads/finger_traj_tip.json --duration 40   # 실제 재생
```

- 플래너의 d, l₁, l₂, b, 관절 한계가 실제 기구와 같아야 함 (JSON 에 함께 저장됨)
- 실행 중 모드를 5로 바꾸고 종료 시 원래 모드로 복구. 다른 모터 프로그램과 동시 실행 금지
