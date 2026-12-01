"""
[사진 수집용] 모형(또는 상추)을 크기별로 촬영해서, 화분 구역을 잘라낸 사진을 크기별 폴더에 저장하는 스크립트.
라즈베리파이 A에서 webcam_send_pi.py와 같은 폴더(~/lettuce)에 두고 실행하세요.
화분 구역(POT_ZONES)과 촬영 해상도는 webcam_send_pi.py의 설정을 그대로 가져다 씁니다.
(학습 사진과 나중에 추론할 때의 입력 모양을 같게 만들기 위해서입니다.)

사용법 (venv 활성화 후):
    python collect_photos.py large                          # 수확기(큰 것) 40장
    python collect_photos.py large --count 60 --interval 6
    python collect_photos.py medium                         # 생육기(적당한 것)
    python collect_photos.py small                          # 정식기(작은 것)

저장 위치 (이 스크립트가 있는 폴더 기준):
    captures/large/          수확기(큰 것) 사진
    captures/medium/         생육기(적당한 것) 사진
    captures/small/          정식기(작은 것) 사진
    captures/log.csv         사진마다 기록 (초록 면적 % 등)
    captures/settings.json   촬영 설정. 나중에 설정이 달라지면 경고를 띄움

파일 이름: {크기}_{그룹}_p{화분번호}_{날짜시간}.jpg
    그룹은 실행할 때마다 자동으로 달라지는 '촬영 묶음' 이름입니다. 나중에 학습용과 검증용을
    나눌 때 같은 묶음의 사진이 양쪽에 섞이지 않게 하는 데 씁니다.
"""

import argparse
import csv
import json
import shutil
import statistics
import time
from datetime import datetime
from pathlib import Path

print("라이브러리 불러오는 중...", flush=True)

import cv2
from picamera2 import Picamera2

# 단계 판정 스크립트와 같은 설정/함수를 가져옴 (구역이나 초록 판정이 어긋나는 것을 막기 위해)
from webcam_send_pi import CAPTURE_SIZE, FLIP_CODE, GREEN_PRESENT_PCT, POT_ZONES, green_mask, zone_pixels

# 폴더 이름 -> 단계 이름 (클래스 번호는 학습할 때 기존 모델과 같게 맞춥니다: 생육기 0, 수확기 1, 정식기 2)
CLASS_INFO = {"large": "수확기", "medium": "생육기", "small": "정식기"}

SAVE_DIR = Path(__file__).resolve().parent / "captures"


def current_settings():
    return {
        "zones": {str(k): list(v) for k, v in POT_ZONES.items()},
        "capture_size": list(CAPTURE_SIZE),
        "flip": FLIP_CODE,
    }


def check_settings():
    """처음이면 설정을 기록하고, 이전과 다르면 경고한다."""
    path = SAVE_DIR / "settings.json"
    now = current_settings()
    if not path.exists():
        path.write_text(json.dumps(now, ensure_ascii=False, indent=2), encoding="utf-8")
        return
    before = json.loads(path.read_text(encoding="utf-8"))
    if before != now:
        print("\n경고: 이전에 사진을 모을 때와 설정(화분 구역, 촬영 해상도, 뒤집기)이 다릅니다.")
        print(f"  이전: {before}")
        print(f"  지금: {now}")
        print("크기별 사진의 조건이 서로 다르면 학습이 망가질 수 있어요. (카메라 위치, 거리, 조명도 같아야 합니다)")
        input("그래도 계속하려면 Enter, 중단하려면 Ctrl+C: ")


def log_row(row):
    path = SAVE_DIR / "log.csv"
    is_new = not path.exists()
    with open(path, "a", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        if is_new:
            writer.writerow(["time", "file", "class", "stage", "group", "pot_id", "green_pct"])
        writer.writerow(row)


def edge_sides(mask, margin=2):
    """초록 영역이 구역 가장자리에 닿았는지(모형이 잘렸을 가능성) 검사한다."""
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


def folder_size_mb(folder):
    return sum(p.stat().st_size for p in folder.glob("*.jpg")) / 1e6


def main():
    parser = argparse.ArgumentParser(description="크기별 사진 수집")
    parser.add_argument("size_class", choices=list(CLASS_INFO), help="large=수확기, medium=생육기, small=정식기")
    parser.add_argument("--count", type=int, default=40, help="이번에 저장할 사진 수 (기본 40)")
    parser.add_argument("--interval", type=float, default=5.0, help="촬영 간격 초 (기본 5). 그 사이에 모형 위치나 각도를 조금 바꾸세요")
    parser.add_argument("--group", default=None, help="촬영 묶음 이름 (기본: 실행 시각으로 자동 생성)")
    args = parser.parse_args()

    stage = CLASS_INFO[args.size_class]
    group = (args.group or datetime.now().strftime("s%Y%m%d%H%M")).replace("_", "-")
    folder = SAVE_DIR / args.size_class
    folder.mkdir(parents=True, exist_ok=True)
    check_settings()

    free_gb = shutil.disk_usage(SAVE_DIR).free / 1e9
    print(f"저장 폴더: {folder}")
    print(f"남은 저장 공간: {free_gb:.1f}GB" + ("  <- 부족해요. 정리하세요" if free_gb < 1.0 else ""))
    print(f"크기 {args.size_class}({stage}), 묶음 {group}, {args.count}장을 {args.interval:g}초 간격으로 저장합니다.")
    print("Ctrl+C로 중간에 멈춰도 지금까지 저장한 사진은 남습니다.\n")

    picam2 = Picamera2()
    config = picam2.create_still_configuration(main={"size": CAPTURE_SIZE, "format": "RGB888"})
    picam2.configure(config)
    picam2.start()
    time.sleep(2)  # 카메라 워밍업

    saved = 0
    pcts = []
    edge_count = 0
    try:
        while saved < args.count:
            try:
                picam2.autofocus_cycle()  # 오토포커스 카메라라서 촬영 전에 초점을 맞춤
            except Exception:
                pass

            frame = picam2.capture_array()
            if FLIP_CODE is not None:
                frame = cv2.flip(frame, FLIP_CODE)
            h, w = frame.shape[:2]
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]

            for pot_id, zone in POT_ZONES.items():
                px0, py0, px1, py1 = zone_pixels(zone, w, h)
                crop = frame[py0:py1, px0:px1].copy()
                if crop.size == 0:
                    continue

                mask = green_mask(crop)
                pct = 100.0 * float((mask > 0).sum()) / mask.size
                if pct < GREEN_PRESENT_PCT:
                    # 빈 구역을 크기 폴더에 잘못 저장하지 않도록 건너뜀
                    print(f"  화분 {pot_id}: 구역이 비어 있어서(초록 {pct:.1f}%) 저장하지 않음")
                    continue

                name = f"{args.size_class}_{group}_p{pot_id}_{stamp}.jpg"
                cv2.imwrite(str(folder / name), crop, [cv2.IMWRITE_JPEG_QUALITY, 92])
                log_row([datetime.now().isoformat(timespec="seconds"), name, args.size_class,
                         stage, group, pot_id, f"{pct:.2f}"])
                saved += 1
                pcts.append(pct)
                sides = edge_sides(mask)
                warn = ""
                if sides:
                    edge_count += 1
                    warn = f"   (경고: {', '.join(sides)} 가장자리에 닿음, 모형이 잘렸을 수 있어요)"
                print(f"[{saved}/{args.count}] 화분 {pot_id} 초록 면적 {pct:.1f}%  -> {name}{warn}")
                if saved >= args.count:
                    break

            if saved < args.count:
                time.sleep(args.interval)
    except KeyboardInterrupt:
        print("\n중단했습니다.")
    finally:
        picam2.stop()

    print("\n===== 요약 =====")
    print(f"이번에 저장: {saved}장 / {folder.name} 폴더 전체: {len(list(folder.glob('*.jpg')))}장, {folder_size_mb(folder):.1f}MB")
    if pcts:
        print(f"이번 초록 면적: 최소 {min(pcts):.1f}% / 중앙값 {statistics.median(pcts):.1f}% / 최대 {max(pcts):.1f}%")
        print("(작은 것, 적당한 것, 큰 것의 이 범위가 서로 겹치지 않아야 학습이 잘 됩니다)")
    if edge_count:
        print(f"경고: 구역 가장자리에 닿은 사진이 {edge_count}장 있어요. 모형이 잘렸거나 구역이 좁을 수 있으니 "
              "구역을 넓히거나 모형 위치를 조정하고, 그 사진은 지우는 걸 추천해요.")


if __name__ == "__main__":
    main()