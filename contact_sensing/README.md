# D60 실린더 접촉점 실시간 추정

AFT200 렌치로 `AFT200_cylinder_D60_H80_closed` 실린더 표면의 접촉점을 계산해 RViz2에 표시합니다.
`intrinsic/intrinsic_force_sensing_arbitrarysurface`와 같은 원리이고, 단일 점접촉을 가정합니다.

## 실행

`ft_ros2_node.py`, `ft_reader.py`가 이미 실행 중이면 먼저 종료하세요.

```bash
ros2 launch ~/in_hand_project/contact_sensing/contact_demo.launch.py
```

시작 직후 1초 동안 영점을 잡습니다. 이때 실린더에서 손을 떼고 있어야 합니다.

| 명령 | 용도 |
|---|---|
| `... contact_demo.launch.py start_sensor:=false` | 센서 노드를 따로 실행 중일 때 |
| `ros2 service call /contact_estimator/tare std_srvs/srv/Trigger` | 무부하 상태에서 영점 다시 잡기 |
| `ros2 topic echo /contact/point` | 접촉점 좌표 [m] |

파란 궤적은 `contact_config.json`의 `trail_seconds`(기본 3초)가 지나면 흐려지며 사라집니다. 0이면 영점을 다시 잡을 때까지 남습니다.

RViz2에서 초록 구는 접촉점, 빨간 화살표는 힘 방향, 파란 점은 최근 궤적입니다. 위쪽 글자에 영역, 높이 z, 원주 각도 θ, 힘 크기가 표시됩니다.
주황 구는 작용선이 표면을 살짝 벗어나 가장 가까운 면으로 근사한 경우입니다.

## 손가락 (final_1.stl, 한 손가락, 관절 실시간 반영)

```bash
python3 ~/kotaiho/in_hand_project/finger_calibrate_one.py      # 조립 후 1회(관절1 = ID4, 관절2 = ID3): 모터가 잡고 키보드로 미세조정해 0점, 모터가 +30° 돌려 방향 확인
ros2 launch ~/kotaiho/in_hand_project/contact_sensing/contact_demo.launch.py part:=finger
```

| 옵션 | 내용 |
|---|---|
| (기본) `joints:=motor joint_hold:=true` | 시작할 때 두 모터를 현재 자세로 토크 고정해 손가락 전체를 한 강체로 만듦. 각도는 계속 읽어 화면에 반영. 모터는 ID4 = 관절1(아래, 센서 쪽), ID3 = 관절2(위) |
| `joint_hold:=false` | 토크는 건드리지 않고 읽기만 함(토크를 끄고 손으로 움직이며 볼 때) |
| `joint_control:=true` | 모터도 구동. `ros2 topic pub --once /finger/joint_cmd std_msgs/msg/Float64MultiArray "{data: [30.0, 45.0]}"` (deg) |
| `joints:=fake` | 모터 없이 시험. `ros2 param set /finger_joint_state theta_deg "[30.0, 45.0]"` |

- `final_1.stl`의 -Y쪽 손가락 1개를 씁니다. 센서, 주소, 영점 방식은 실린더와 같습니다.
- 화면 기준은 센서 축입니다. 센서가 격자 위에 평평하게 놓이고 손가락이 위로 섭니다. 격자는 센서 바닥면 높이입니다.
- 센서 축은 실물 센서 표시에 맞췄습니다(`parts.finger.yaw_deg` = 90, 2026-11-19 확인). 관절 축은 X축과 평행하고, 관절각이 +면 손가락이 +Y 쪽으로 굽습니다. 축이 90° 또는 180° 돌아가 보이면 yaw_deg를 바꿉니다.
- 관절각 기준은 finger_hw.py와 같습니다. 0은 센서에서 수직으로 편 자세, +는 +Y 쪽(CAD에서 손끝이 굽어 있는 쪽)으로 굽힌 방향입니다. CAD 자세는 (−3.8°, 52.4°)입니다.
- 강체 3개:
  - base(어댑터, 브래킷1)는 센서에 고정
  - link1(모터1, 링크, 모터2)은 관절1(모터1 혼 축)로 회전
  - link2(브래킷2, 손가락 끝)는 관절2(모터2 혼 축)로 회전
- 관절이 움직이면 화면 메시와 접촉 계산용 표면이 같이 움직입니다.
- 무게 보정: 영점을 잡은 뒤 자세가 바뀌면 링크 무게중심이 이동해 토크가 생기고, 이 토크를 빼 줍니다. 질량은 추정값입니다. 모터는 82 g씩이고 나머지는 1 g/cm³로 계산해 base 18 g, link1 204 g, link2 64 g입니다. 실측값이 있으면 `parts.finger.mass_kg`에 [base, link1, link2] kg으로 넣습니다. 오차가 남으면 손을 뗀 상태에서 `/contact_estimator/tare`를 실행합니다.
- 화면 글자와 터미널 좌표는 센서 축 방향, **원점은 센서 윗면 중심**(z = 센서 윗면부터의 높이, mm)이고, 관절각 q도 함께 표시합니다. 곧게 편 자세에서 ID4(아래) 혼은 37 mm, ID3(위) 혼은 149 mm, 손끝 꼭대기는 230.5 mm입니다. `/contact/point`는 `aft200_part` 프레임 기준입니다(축은 `final_1.stl`, 원점은 센서 공구면 중심).
- 노란 구는 힘의 작용선이 다른 면에도 들어가는 경우입니다(브래킷 안쪽 면 등). 힘과 토크만으로는 둘을 구별할 수 없습니다.
- 메시를 다시 만들려면(약 10분) `python3 ../finger_part/build_finger_part.py`를 실행합니다. 결과물인 `part_spec.json`의 `R_sensor_from_part`는 `contact_config.json`에 복사합니다.
- hold 모드는 모터 전류 한도 전체(3.2 A)와 위치 P 게인 1600(공장값 800)으로 고정합니다. 이전 설정(0.8 A, P 800)에서는 아래 관절(ID4)보다 위를 누르면 손가락이 밀려 접촉 위치가 흔들렸습니다. 고정 자세에서 0.5° 넘게 밀리면 터미널에 `손가락이 밀림` 경고가 나옵니다. 이 설정을 써도 센서 잡음은 늘지 않았습니다(2026-11-19 측정).
- hold 모드에서는 launch를 끝내도 손가락이 떨어지지 않게 토크가 유지됩니다. 끄려면 손가락을 잡고 `python3 ~/kotaiho/in_hand_project/finger_joint_state_node.py --ros-args -p release_now:=true`를 실행합니다.
- **실측 맞춤(2026-11-20):** 손가락 모형의 세로 위치를 실측값에 맞췄습니다(`finger_part/warp_to_measured.py`). 센서 윗면 기준으로 어댑터 9, ID4 혼 41.6, ID3 혼 150, 꼭대기 231.4 mm입니다. 원래 CAD 모형은 `finger_part/finger_ym_cad/`에 있습니다.
- **높이 보정(`calib_height.py`):** 위로 갈수록 높이가 틀어지는 것(센서 토크 배율, 모멘트 원점 높이)을 바로잡습니다. launch를 켜고 손가락을 곧게 편 상태에서 `python3 calib_height.py --save`를 실행합니다. 안내에 따라 ID4(아래), ID3(위) 혼 중심 나사를 축 방향으로 수평하게 각 2번 누르면 `torque_gain`과 `p_sensor_to_part_m`이 저장됩니다. 합성 데이터 검증 결과: 배율 15%, 원점 12 mm 오차를 복원했고, 보정 후 235 mm 높이 오차는 1 mm였습니다.
- 움직이는 동안의 관성력은 보정하지 않습니다. 멈춘 상태에서 누를 때 정확합니다.
- 화면에 `NO-JOINT-INPUT`이 보이면 관절각이 들어오지 않아 모양이 고정된 상태입니다. 대부분 모터 포트 권한 문제이므로 `sudo usermod -aG dialout $USER` 후 재로그인합니다. 당장은 `sudo chmod a+rw /dev/ttyUSB0`로 해결됩니다.

## 좌표계

- 원점은 센서와 맞닿는 면의 중심이고, +Z는 실린더 윗면 방향입니다.
- +X는 CAD의 (+15 mm, 0) 체결 구멍 방향이므로, 실제 부품에 표시해 두세요.
- θ = atan2(y, x)입니다.

## 처음 한 번 보정

`contact_config.json`의 아래 값은 실측값이 아니라 초기 추정값입니다.

| 값 | 초기값 | 의미 |
|---|---|---|
| `wrench_sign` | 1 | 센서 출력이 실린더에 가해진 힘이면 1 (intrinsic 코드와 같은 가정) |
| `yaw_deg` | 0 | 센서 축과 실린더 +X 사이 각도 |
| `p_sensor_to_part_m` | [0, 0, 0.00925] | 센서 모멘트 기준점에서 실린더 원점까지 거리. CAD 조립 이동량을 그대로 넣은 추정값 |

펜 끝처럼 뾰족한 것으로 5~10 N 이상 천천히 누르세요. 힘이 작으면 위치 오차가 커집니다.

1. **부호:** 윗면 중앙을 위에서 아래로 누릅니다. 화면에 `check wrench_sign`이 뜨면 `wrench_sign`을 -1로 바꿉니다.
2. **방향:** +X 표시 쪽 옆면 높이 40 mm를 중심 방향으로 수평으로 누릅니다. θ가 0°여야 정상입니다.
   다르게 나오면 `yaw_deg = 기존값 + 표시된 θ`로 고칩니다.
3. **높이:** 같은 지점을 누를 때 표시된 z가 40 mm여야 정상입니다.
   다르면 `p_sensor_to_part_m[2] = 기존값 + (표시된 z − 0.040)`으로 고칩니다(단위 m).
4. 값을 바꾼 뒤에는 launch를 다시 실행하고, -X, ±Y 옆면과 윗면 여러 곳으로 확인합니다.

2, 3번 공식은 합성 데이터로 검증했습니다(실제 yaw 30°, 오프셋 12 mm를 정확히 복원).

## 주의

- **단일 점접촉 가정:** 여러 곳을 동시에 누르거나, 넓은 면으로 누르거나, 비틀면 위치가 틀어집니다.
- **고정 자세 전용:** 영점은 지금 자세의 실린더 무게만 뺍니다. 자세를 바꾸면 영점을 다시 잡으세요.
- **추정 제외 영역:** 바닥과 공구 구멍 안쪽은 추정 대상이 아닙니다.
- **기타 설정:** 필터 15 Hz, 접촉 판정 3 N 켜짐 / 2 N 꺼짐이며 `contact_config.json`에서 바꿉니다.

## 파일

| 파일 | 내용 |
|---|---|
| `contact_estimator.py` | 렌치 → 접촉점 계산 (numpy) |
| `contact_node.py` | ROS2 노드: 영점, 필터, 추정, 마커 발행 |
| `contact_config.json` | 메시 경로, 좌표 변환, 문턱값 |
| `contact.rviz` | RViz2 화면 설정 |
| `contact_demo.launch.py` | 센서 노드 + 추정 노드 + RViz2 |
