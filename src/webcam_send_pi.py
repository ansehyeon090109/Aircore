"""
[단계 판정용 라즈베리파이] 여러 화분의 상추(또는 모형)를 촬영하고, 화분마다 따로 성장 단계를 판정해서
'수확 가능 여부(harvest)'와 함께 Unity PC로 UDP 전송하는 스크립트.

사용법 (venv 활성화 후):
    python webcam_send_pi.py

화분 구분 방식:
    카메라와 화분을 고정해두고, 화면을 화분별 구역(POT_ZONES)으로 나눠서
    구역 번호 = 화분 ID로 사용합니다.

추론 방식 (INFER_MODE):
    "color": 구역 안의 초록색 면적 비율로 크기를 재서 단계를 정함 (모형 테스트용, 모델 불필요)
    "crop" : 구역마다 잘라서 YOLO로 각각 추론 (실제 상추용, 추천)
    "full" : 화면 전체를 YOLO로 한 번에 추론하고 박스 위치로 화분을 배정 (빠름)

Unity로 가는 메시지(JSON) 예시 (화분 하나당 1건):
    {"type": "stage", "pot_id": 1, "stage": "수확기", "confidence": 0.93, "harvest": true, "time": 1793260000.1}
"""

import json
import socket
import time
from collections import deque

print("라이브러리 불러오는 중... (처음에는 1분 정도 걸릴 수 있어요)", flush=True)

import cv2
import numpy as np
from picamera2 import Picamera2

# ===== 설정 (여기만 바꾸면 됨) =====
SEND_TO_UNITY = True             # False로 두면 전송 없이 콘솔 출력만 (기준값 맞출 때 추천)
UNITY_IP = "192.168.0.100"       # Unity PC의 IP 주소
UNITY_PORT = 60000               # UDP 포트
MODEL_PATH = "best_ncnn_model"   # YOLO 모드에서 쓸 NCNN 모델 폴더 (color 모드에서는 안 씀)
INTERVAL_SEC = 5                 # 한 바퀴 처리 후 쉬는 시간(초)
CONF_THRESHOLD = 0.25            # YOLO 모드에서 이 신뢰도 미만의 탐지는 무시
CAPTURE_SIZE = (2304, 1296)     # 촬영 해상도. (2304, 1296)은 센서 전체 화각을 쓰는 모드라 가장 넓게 찍힘.
                                 # (1280, 720)은 센서 가운데만 잘라 쓰는 모드로 잡혀서 더 가깝게 찍힐 수 있음

# 카메라를 뒤집어 설치했을 때 화면을 바로잡는 설정 (구역과 저장 사진은 바로잡은 화면 기준)
#   None: 그대로 / -1: 180도 회전(상하좌우 모두 뒤집기) / 0: 상하만 / 1: 좌우만
FLIP_CODE = -1
SAVE_LAST_IMAGE = True           # 마지막 결과를 last_result.jpg 한 장에 덮어써서 저장
DEBUG_STEPS = True               # 진행 단계를 출력 (멈추는 위치 확인용, 안정되면 False)

# 화분 구역: {화분 ID: (왼쪽, 위, 오른쪽, 아래)}, 값은 화면 크기에 대한 0~1 비율
# 화분 1개:                {1: (0.0, 0.0, 1.0, 1.0)}
# 가로로 3개:              {1: (0.0, 0.0, 0.33, 1.0), 2: (0.33, 0.0, 0.66, 1.0), 3: (0.66, 0.0, 1.0, 1.0)}
# 2x2 배치:                {1: (0.0, 0.0, 0.5, 0.5), 2: (0.5, 0.0, 1.0, 0.5),
#                           3: (0.0, 0.5, 0.5, 1.0), 4: (0.5, 0.5, 1.0, 1.0)}
POT_ZONES = {1: (0.0, 0.0, 1.0, 1.0)}

# 추론 방식: "color" / "crop" / "full" (위 설명 참고)
INFER_MODE = "color"

# --- 색 기준 모드("color") 설정 ---
# 구역 안에서 초록색이 차지하는 비율(%)로 단계를 정합니다.
#   초록 면적 < 첫 번째 값            -> 정식기
#   첫 번째 값 <= 초록 면적 < 두 번째 값 -> 생육기
#   두 번째 값 <= 초록 면적            -> 수확기
# 아래 값은 임시값입니다. 작은 것/적당한 것/큰 것을 실제로 놓고 출력되는 '초록 면적' 값을 보고
# 이웃한 두 값의 중간으로 정하세요.
SIZE_THRESHOLDS = (10.0, 25.0)
GREEN_PRESENT_PCT = 1.0          # 구역 안 초록 면적이 이 값(%) 미만이면 '없음'(빈 화분)
GREEN_LOW = (60, 40, 30)        # 초록 판정 HSV 하한 (H, S, V)
GREEN_HIGH = (84, 255, 255)     # 초록 판정 HSV 상한

# 수확 판정 기준: 아래 조건이 연속으로 충족돼야 harvest = True
HARVEST_STAGE = "수확기"          # 이 단계로 판정되고
HARVEST_CONF = 0.6               # 신뢰도가 이 값 이상인 경우가
HARVEST_CONFIRM_COUNT = 3        # 이 횟수만큼 연속일 때 (한 바퀴가 약 5초면 약 15초)
# ====================================

# 결과 이미지에 쓸 영문 단계 이름 (cv2는 한글을 그리지 못함)
STAGE_EN = {"정식기": "planting", "생육기": "growing", "수확기": "harvest", "없음": "none"}

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
history = {pid: deque(maxlen=HARVEST_CONFIRM_COUNT) for pid in POT_ZONES}


def step(msg):
    if DEBUG_STEPS:
        print(msg, flush=True)


def send_result(pot_id, stage, conf, harvest):
    if not SEND_TO_UNITY:
        return
    msg = json.dumps(
        {
            "type": "stage",
            "pot_id": pot_id,
            "stage": stage,
            "confidence": round(conf, 3),
            "harvest": harvest,
            "time": time.time(),
        },
        ensure_ascii=False,
    )
    sock.sendto(msg.encode("utf-8"), (UNITY_IP, UNITY_PORT))


def update_harvest(pot_id, stage, conf):
    """이번 결과를 기록하고, 연속 확인 조건을 만족하면 True를 반환."""
    is_ripe = stage == HARVEST_STAGE and conf >= HARVEST_CONF
    history[pot_id].append(is_ripe)
    return len(history[pot_id]) == HARVEST_CONFIRM_COUNT and all(history[pot_id])


def zone_pixels(zone, w, h):
    x0, y0, x1, y1 = zone
    return int(x0 * w), int(y0 * h), int(x1 * w), int(y1 * h)


def make_result(stage, conf, box, size_pct, mask=None, zone_px=None):
    """한 화분의 판정 결과. box는 원본 화면 기준 (x1, y1, x2, y2)."""
    return {
        "stage": stage,
        "conf": conf,
        "box": box,
        "size_pct": size_pct,
        "mask": mask,
        "zone_px": zone_px,
    }


# ---------- 색 기준 모드 ----------
def green_mask(crop):
    """구역 이미지에서 초록색 영역 마스크를 만든다 (작은 잡음은 제외)."""
    h, w = crop.shape[:2]
    scale = min(1.0, 640.0 / max(h, w))
    if scale < 1.0:
        crop = cv2.resize(crop, (max(1, int(w * scale)), max(1, int(h * scale))))
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(GREEN_LOW), np.array(GREEN_HIGH))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    min_area = max(4, int(0.003 * mask.shape[0] * mask.shape[1]))
    keep = np.zeros_like(mask)
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] >= min_area:
            keep[labels == i] = 255
    return keep


def stage_from_size(pct):
    """초록 면적(%)을 단계로 바꾼다.
    신뢰도는 가장 가까운 경계에서 얼마나 떨어져 있는지로 정한다.
    경계에 걸리면 0.5, 경계에서 멀수록 1.0에 가까워진다.
    그래서 수확 판정은 경계를 확실히 넘었을 때(약 10% 이상)에만 나온다."""
    t1, t2 = SIZE_THRESHOLDS
    if pct < t1:
        stage, nearest, dist = "정식기", t1, t1 - pct
    elif pct < t2:
        stage = "생육기"
        if pct - t1 <= t2 - pct:
            nearest, dist = t1, pct - t1
        else:
            nearest, dist = t2, t2 - pct
    else:
        stage, nearest, dist = "수확기", t2, pct - t2
    conf = min(1.0, 0.5 + dist / max(nearest, 1e-6))
    return stage, conf


def detect_color(frame):
    """구역마다 초록 면적 비율을 재서 단계를 정한다.
    반환: {화분 ID: 결과(dict)}. 초록이 거의 없는 구역은 결과에 넣지 않는다(= 없음)."""
    h, w = frame.shape[:2]
    found = {}
    for pot_id, zone in POT_ZONES.items():
        px0, py0, px1, py1 = zone_pixels(zone, w, h)
        crop = np.ascontiguousarray(frame[py0:py1, px0:px1])
        if crop.size == 0:
            continue
        mask = green_mask(crop)
        pct = 100.0 * float((mask > 0).sum()) / mask.size
        if pct < GREEN_PRESENT_PCT:
            continue

        ys, xs = np.nonzero(mask)
        sx, sy = crop.shape[1] / mask.shape[1], crop.shape[0] / mask.shape[0]
        box = (
            int(xs.min() * sx) + px0,
            int(ys.min() * sy) + py0,
            int((xs.max() + 1) * sx) + px0,
            int((ys.max() + 1) * sy) + py0,
        )
        stage, conf = stage_from_size(pct)
        found[pot_id] = make_result(stage, conf, box, pct, mask, (px0, py0, px1, py1))
    return found


# ---------- YOLO 모드 ----------
def detect_full(model, frame):
    """화면 전체를 한 번에 추론하고, 박스 중심이 속한 구역으로 화분을 배정한다."""
    h, w = frame.shape[:2]
    r = model.predict(
        source=frame, conf=CONF_THRESHOLD, agnostic_nms=True, verbose=False
    )[0]
    found = {}
    for box in r.boxes:
        xc, yc = float(box.xywhn[0][0]), float(box.xywhn[0][1])
        conf = float(box.conf[0])
        for pot_id, zone in POT_ZONES.items():
            x0, y0, x1, y1 = zone
            if x0 <= xc <= x1 and y0 <= yc <= y1:
                if pot_id not in found or conf > found[pot_id]["conf"]:
                    xyxy = tuple(int(v) for v in box.xyxy[0].tolist())
                    px0, py0, px1, py1 = zone_pixels(zone, w, h)
                    zone_area = max((px1 - px0) * (py1 - py0), 1)
                    size_pct = 100.0 * (xyxy[2] - xyxy[0]) * (xyxy[3] - xyxy[1]) / zone_area
                    found[pot_id] = make_result(
                        model.names[int(box.cls[0])], conf, xyxy, size_pct
                    )
                break
    return found


def detect_crop(model, frame):
    """구역마다 잘라서 각각 추론한다. 학습 데이터(상추 한 포기가 화면에 가득)와
    비슷한 모양이 되어 판정이 안정적이다."""
    h, w = frame.shape[:2]
    found = {}
    for pot_id, zone in POT_ZONES.items():
        px0, py0, px1, py1 = zone_pixels(zone, w, h)
        crop = frame[py0:py1, px0:px1].copy()
        if crop.size == 0:
            continue
        r = model.predict(
            source=crop, conf=CONF_THRESHOLD, agnostic_nms=True, verbose=False
        )[0]
        if len(r.boxes) == 0:
            continue
        best = max(r.boxes, key=lambda b: float(b.conf[0]))
        x1, y1, x2, y2 = (int(v) for v in best.xyxy[0].tolist())
        crop_area = max(crop.shape[0] * crop.shape[1], 1)
        size_pct = 100.0 * (x2 - x1) * (y2 - y1) / crop_area
        found[pot_id] = make_result(
            model.names[int(best.cls[0])],
            float(best.conf[0]),
            (x1 + px0, y1 + py0, x2 + px0, y2 + py0),
            size_pct,
        )
    return found


def draw_overlay(frame, found, flags):
    """구역(초록, 수확 가능이면 빨강), 탐지 박스(노랑), 색 기준 모드에서 센 초록 영역(하늘색 윤곽),
    결과 글자를 그려서 반환."""
    img = frame.copy()
    h, w = img.shape[:2]
    for pot_id, zone in POT_ZONES.items():
        px0, py0, px1, py1 = zone_pixels(zone, w, h)
        ready = flags.get(pot_id, False)
        color = (0, 0, 255) if ready else (0, 200, 0)  # BGR
        cv2.rectangle(img, (px0, py0), (px1, py1), color, 2)

        res = found.get(pot_id)
        if res is not None:
            if res["mask"] is not None:
                big = cv2.resize(
                    res["mask"], (px1 - px0, py1 - py0), interpolation=cv2.INTER_NEAREST
                )
                cnts, _ = cv2.findContours(big, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(img, cnts, -1, (255, 200, 0), 2, offset=(px0, py0))
            x1, y1, x2, y2 = res["box"]
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 255), 2)
            label = (
                f"P{pot_id} {STAGE_EN.get(res['stage'], res['stage'])} "
                f"{res['conf']:.2f} size {res['size_pct']:.0f}%"
            )
        else:
            label = f"P{pot_id} none"
        if ready:
            label += " HARVEST"
        cv2.putText(
            img, label, (px0 + 6, py0 + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2
        )
    return img


def main():
    step(f"추론 방식: {INFER_MODE}")
    if INFER_MODE == "color":
        model = None
        step("색 기준 모드라서 YOLO 모델을 불러오지 않습니다.")
    else:
        from ultralytics import YOLO  # 무거운 라이브러리라서 필요할 때만 불러옴

        step("모델 불러오는 중...")
        model = YOLO(MODEL_PATH)
        step("모델 로드 완료")

    step("카메라 시작 중...")
    picam2 = Picamera2()
    # picamera2의 RGB888은 OpenCV와 같은 BGR 순서로 나와서 그대로 쓸 수 있음
    config = picam2.create_still_configuration(
        main={"size": CAPTURE_SIZE, "format": "RGB888"}
    )
    picam2.configure(config)
    picam2.start()
    time.sleep(2)  # 카메라 워밍업
    step("카메라 준비 완료. 촬영을 시작합니다.")

    save_image = SAVE_LAST_IMAGE
    size_label = "초록 면적" if INFER_MODE == "color" else "구역 대비 크기"

    try:
        while True:
            # 오토포커스 카메라(Camera Module 3)라서 촬영 전에 초점을 한 번 맞춤
            step("초점 맞추는 중...")
            try:
                picam2.autofocus_cycle()
            except Exception:
                pass  # 오토포커스가 없는 카메라면 건너뜀

            step("촬영 중...")
            frame = picam2.capture_array()
            if FLIP_CODE is not None:
                frame = cv2.flip(frame, FLIP_CODE)

            step("추론 중...")
            t0 = time.time()
            if INFER_MODE == "color":
                found = detect_color(frame)
            elif INFER_MODE == "full":
                found = detect_full(model, frame)
            else:
                found = detect_crop(model, frame)
            elapsed = time.time() - t0

            flags = {}
            for pot_id in POT_ZONES:
                res = found.get(pot_id)
                if res is not None:
                    stage, conf, size_pct = res["stage"], res["conf"], res["size_pct"]
                else:
                    stage, conf, size_pct = "없음", 0.0, 0.0

                harvest = update_harvest(pot_id, stage, conf)
                flags[pot_id] = harvest
                print(
                    f"[화분 {pot_id}] {stage} (신뢰도 {conf:.2f}, {size_label} {size_pct:.1f}%) "
                    f"수확 판정: {'예' if harvest else '아니오'}"
                )
                send_result(pot_id, stage, conf, harvest)
            print(f"-- 한 바퀴 추론 {elapsed:.2f}초 --")

            if save_image:
                try:
                    cv2.imwrite("last_result.jpg", draw_overlay(frame, found, flags))
                except Exception as e:
                    print(f"결과 이미지 저장 실패, 이후 저장은 건너뜁니다: {e}")
                    save_image = False

            time.sleep(INTERVAL_SEC)
    except KeyboardInterrupt:
        print("종료합니다.")
    finally:
        picam2.stop()


if __name__ == "__main__":
    main()