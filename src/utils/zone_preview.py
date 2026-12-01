"""
[Mac용] Pi로 찍은 사진 한 장에 화분 구역과 초록 판정 결과를 미리 그려서,
구역(POT_ZONES)과 초록 범위(GREEN_LOW/HIGH)를 Pi를 다시 돌리지 않고 맞춰보는 도구.

준비 (Pi에서 사진 한 장 찍기. 단계 판정 스크립트가 켜져 있으면 먼저 Control+C로 끄세요):
    rpicam-still -n --autofocus-on-capture --hflip --vflip --width 2304 --height 1296 -o snap.jpg
    (--hflip --vflip 는 FLIP_CODE = -1 과 같은 180도 회전입니다. 뒤집지 않았다면 이 두 옵션을 빼세요)
    Mac으로 가져오기:  scp aircore@aircore.local:~/snap.jpg ~/Desktop/

사용법 (Mac 터미널, 프로젝트 폴더에서):
    python src/utils/zone_preview.py ~/Desktop/snap.jpg
        -> webcam_send_pi.py 에 적힌 POT_ZONES 와 초록 범위로 미리보기
    python src/utils/zone_preview.py ~/Desktop/snap.jpg --zone 0.30 0.35 0.70 1.00
        -> 구역 하나를 직접 지정해서 시험 (왼쪽 위 오른쪽 아래, 화면 크기에 대한 0~1 비율)
    python src/utils/zone_preview.py ~/Desktop/snap.jpg --zone 0.3 0.35 0.7 1.0 --hsv 60 40 30 84 255 255
        -> 초록 범위도 직접 지정해서 시험

결과: zone_preview.jpg 가 만들어지고 (open zone_preview.jpg 로 열기), 구역마다 숫자가 출력됩니다.
    초록색 사각형 = 구역, 하늘색 윤곽 = 초록으로 센 부분, 노랑 박스 = 초록 영역의 바깥 박스
    구역이 빨강이면 초록이 구역 가장자리에 닿은 것입니다 (모형이 잘렸을 수 있음).
"""

import argparse
import ast
import sys
from pathlib import Path

import cv2
import numpy as np

# webcam_send_pi.py 를 찾지 못했을 때 쓰는 기본값
DEFAULTS = {
    "GREEN_LOW": (25, 40, 50),
    "GREEN_HIGH": (95, 255, 255),
    "GREEN_PRESENT_PCT": 1.0,
    "POT_ZONES": {1: (0.0, 0.0, 1.0, 1.0)},
    "FLIP_CODE": None,
}


def find_config(explicit):
    if explicit:
        return Path(explicit)
    here = Path(__file__).resolve().parent
    for folder in (here, here.parent, here.parent.parent, Path.cwd(), Path.cwd() / "src"):
        p = folder / "webcam_send_pi.py"
        if p.exists():
            return p
    return None


def load_config(path):
    """webcam_send_pi.py 를 실행하지 않고(picamera2가 Mac에 없어서) 설정값만 읽어온다."""
    cfg = dict(DEFAULTS)
    if path is None:
        return cfg, None
    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            name = node.targets[0].id
            if name in DEFAULTS:
                try:
                    cfg[name] = ast.literal_eval(node.value)
                except Exception:
                    pass
    return cfg, path


def green_mask(crop, low, high):
    """webcam_send_pi.py 의 green_mask 와 같은 방식으로 초록 영역 마스크를 만든다."""
    h, w = crop.shape[:2]
    scale = min(1.0, 640.0 / max(h, w))
    if scale < 1.0:
        crop = cv2.resize(crop, (max(1, int(w * scale)), max(1, int(h * scale))))
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(low), np.array(high))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    min_area = max(4, int(0.003 * mask.shape[0] * mask.shape[1]))
    keep = np.zeros_like(mask)
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] >= min_area:
            keep[labels == i] = 255
    return keep


def edge_sides(mask, margin=2):
    sides = []
    if (mask[:margin] > 0).any():
        sides.append("위쪽")
    if (mask[-margin:] > 0).any():
        sides.append("아래쪽")
    if (mask[:, :margin] > 0).any():
        sides.append("왼쪽")
    if (mask[:, -margin:] > 0).any():
        sides.append("오른쪽")
    return sides


def main():
    ap = argparse.ArgumentParser(description="구역과 초록 판정 미리보기")
    ap.add_argument("image", help="Pi로 찍은 사진 파일")
    ap.add_argument("--zone", nargs=4, type=float, metavar=("왼쪽", "위", "오른쪽", "아래"),
                    help="시험할 구역 하나 (0~1 비율). 생략하면 webcam_send_pi.py 의 POT_ZONES 사용")
    ap.add_argument("--hsv", nargs=6, type=int, metavar=("H최소", "S최소", "V최소", "H최대", "S최대", "V최대"),
                    help="초록 판정 범위를 직접 지정")
    ap.add_argument("--flip", type=int, choices=[-1, 0, 1], default=None,
                    help="사진이 뒤집혀 있을 때만 사용 (-1: 180도, 0: 상하, 1: 좌우)")
    ap.add_argument("--config", default=None, help="webcam_send_pi.py 경로 (생략하면 자동으로 찾음)")
    ap.add_argument("--out", default="zone_preview.jpg", help="결과 이미지 이름")
    args = ap.parse_args()

    cfg, cfg_path = load_config(find_config(args.config))
    low, high = cfg["GREEN_LOW"], cfg["GREEN_HIGH"]
    if args.hsv:
        low, high = tuple(args.hsv[:3]), tuple(args.hsv[3:])
    zones = {1: tuple(args.zone)} if args.zone else cfg["POT_ZONES"]
    present_pct = cfg["GREEN_PRESENT_PCT"]

    img = cv2.imread(args.image)
    if img is None:
        sys.exit(f"사진을 읽을 수 없습니다: {args.image}")
    if args.flip is not None:
        img = cv2.flip(img, args.flip)
    H, W = img.shape[:2]

    print(f"사진 크기: {W} x {H}")
    print(f"설정 파일: {cfg_path if cfg_path else '못 찾아서 기본값 사용'}")
    print(f"초록 범위: 하한 {tuple(low)} / 상한 {tuple(high)}  |  구역: {'직접 지정' if args.zone else '설정 파일의 POT_ZONES'}\n")

    out = img.copy()
    thick = max(2, W // 700)
    for pot_id, (zx0, zy0, zx1, zy1) in zones.items():
        px0, py0, px1, py1 = int(zx0 * W), int(zy0 * H), int(zx1 * W), int(zy1 * H)
        crop = np.ascontiguousarray(img[py0:py1, px0:px1])
        if crop.size == 0:
            print(f"[구역 {pot_id}] 구역 크기가 0입니다. 값을 확인하세요.")
            continue

        mask = green_mask(crop, low, high)
        pct = 100.0 * float((mask > 0).sum()) / mask.size
        sides = edge_sides(mask)
        color = (0, 0, 255) if sides else (0, 200, 0)
        label = f"zone {pot_id}  green {pct:.1f}%"

        if pct < present_pct:
            print(f"[구역 {pot_id}] 초록 {pct:.1f}% -> 기준({present_pct}%) 미만이라 '없음(빈 화분)'으로 처리됩니다.")
            label += "  EMPTY"
        else:
            ys, xs = np.nonzero(mask)
            sx, sy = crop.shape[1] / mask.shape[1], crop.shape[0] / mask.shape[0]
            bx1, by1 = int(xs.min() * sx), int(ys.min() * sy)
            bx2, by2 = int((xs.max() + 1) * sx), int((ys.max() + 1) * sy)
            zw, zh = crop.shape[1], crop.shape[0]
            print(f"[구역 {pot_id}] 초록 면적 {pct:.1f}%")
            print(f"    초록 영역이 구역에서 차지하는 범위: 가로 {100 * (bx2 - bx1) / zw:.0f}%, 세로 {100 * (by2 - by1) / zh:.0f}%")
            print(f"    구역 가장자리와의 여백: 왼쪽 {100 * bx1 / zw:.0f}%  오른쪽 {100 * (zw - bx2) / zw:.0f}%  "
                  f"위 {100 * by1 / zh:.0f}%  아래 {100 * (zh - by2) / zh:.0f}%")

            big = cv2.resize(mask, (px1 - px0, py1 - py0), interpolation=cv2.INTER_NEAREST)
            cnts, _ = cv2.findContours(big, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(out, cnts, -1, (255, 200, 0), thick, offset=(px0, py0))
            cv2.rectangle(out, (px0 + bx1, py0 + by1), (px0 + bx2, py0 + by2), (0, 255, 255), thick)

        if sides:
            print(f"    경고: 초록이 구역의 {', '.join(sides)} 가장자리에 닿았어요. 모형이 잘렸거나 구역이 너무 좁을 수 있어요.")
            label += "  EDGE!"
        cv2.rectangle(out, (px0, py0), (px1, py1), color, thick + 1)
        cv2.putText(out, label, (px0 + 10, py0 + 14 + 3 * thick * 4), cv2.FONT_HERSHEY_SIMPLEX,
                    max(0.7, W / 1800), color, thick)
        print()

    scale = min(1.0, 1600.0 / W)
    if scale < 1.0:
        out = cv2.resize(out, (int(W * scale), int(H * scale)))
    cv2.imwrite(args.out, out)
    print(f"결과 이미지: {args.out}  (Mac에서 열기: open {args.out})")


if __name__ == "__main__":
    main()