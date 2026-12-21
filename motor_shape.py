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
