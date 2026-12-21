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
