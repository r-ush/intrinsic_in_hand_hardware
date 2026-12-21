# 두 손가락 접촉점 추정과 MuJoCo 모델

저장소 최상위 폴더에서 실행한다. 이 폴더의 설정은 루트 하드웨어 프로그램과 독립적으로 사용한다. 기존 팀 프로젝트 파일을 덮어쓰지 않는다.

## MuJoCo

Python 3.10, MuJoCo 3.4.0에서 확인했다.

```bash
python3 -m mujoco.viewer --mjcf=jyahn/mujoco_robot/robot.xml
```

관절 명령 순서는 모터 ID 2, 1, 4, 3이며 단위는 rad이다. 직선 자세와 CAD 자세가 키프레임으로 들어 있다. 관성, 구동기 게인, 토크 한계, 접촉 형상은 근사값이다.

## ROS 2 Humble에서 접촉점 비교

NumPy, SciPy, pandas, RViz2가 필요하다. 자동 측정 창은 Tkinter를 사용한다. 로봇에서 이미 발행 중인 두 센서 토픽과 관절 상태를 구독한다. 아래 명령은 모터를 구동하지 않는다. 시작할 때 영점 설정이 끝날 때까지 손가락에 외력이 없어야 한다.

```bash
source /opt/ros/humble/setup.bash
ros2 launch "$PWD/jyahn/cff/cff.launch.py" position_min_N:=0.5
```

- 입력은 `/aft200/wrench`, `/aft200_2/wrench`, `/hand/joint_states`이다.
- RViz에서 빨간 접촉점은 로컬 모델 기반 추정, 초록 접촉점은 PF 추정이다. 로컬 모델의 마커는 `/jyahn/compare/contact`에 발행한다.
- 두 방식 모두 기본 0.5 N 초과에서 시작하고 0.35 N 이하에서 접촉을 해제한다. 해제 기준은 시작 기준의 70%이다.
- `minimal:=true`는 PF의 입력 저역통과 필터 및 경험적 센서 보정을 생략한다. 영점, 회전 변환, 자중 변화 보상은 유지한다. 비교용 모델은 기존 보정을 사용한다.
- 질량은 `mujoco_robot/robotmeshes/hand.json`에 기록했다. 한 손가락 기준 고정부 56 g은 초기 영점에 포함하며 움직이는 링크는 228.5 g과 58.5 g이다. 센서별 보정은 `sensor_calib.json`을 사용한다.

## 위치 오차 측정

센서와 관절 상태가 발행되는 환경에서 독립적으로 실행한다. 위의 PF 실행은 필요 없다.

```bash
python3 jyahn/cff/auto_position.py
```

기본 대상은 모터 3·4번 손가락 안쪽 평면이다. 관절 쪽 아래 모서리에서 끝 방향 5, 15, 25, 33 mm와 높이 10, 20, 30 mm의 조합을 각 3회 측정한다. CAD 목표점과 실제로 누른 점 사이의 차이도 오차에 포함된다. 자동 측정의 접촉 시작 기준은 2 N이다. 결과는 `cff/error/position_auto/inner_corner_v2`에 저장한다. `--minimal`로 최소 보정, `--new`로 새 세션을 선택한다.
