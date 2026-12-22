#!/usr/bin/env python3
"""OV3660 intrinsics and ground-plane calibration at the actual stream resolution."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

CONFIG = Path(__file__).resolve().parents[1]/'src/amr_description/config'
PATTERN = (9, 6)


def corners(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    ok, pts = cv2.findChessboardCornersSB(gray, PATTERN)
    return pts if ok else None


def intrinsics(images, size):
    obj = np.zeros((54, 3), np.float32)
    obj[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2)*.018
    if len(images) < 12:
        raise ValueError('Need at least 12 clear board views with different tilts and positions')
    centers = np.array([i.reshape(-1, 2).mean(axis=0) for i in images])
    if np.any(np.ptp(centers, axis=0) < np.array(size)*.22):
        raise ValueError('Move the board across the image, including near the edges')
    rms, K, D, _, _ = cv2.calibrateCamera([obj]*len(images), images, size, None, None,
                                         flags=cv2.CALIB_FIX_K3)
    if not np.isfinite(rms) or rms > 1 or min(K[0,0], K[1,1]) <= 0:
        raise ValueError(f'Poor lens fit ({rms:.3f} px). Retake the board images.')
    return dict(size=size, K=K.tolist(), D=D.tolist(), rms_px=rms, views=len(images))


def read_image(path):
    img = cv2.imread(str(path))
    if img is None:
        raise ValueError(f'Unreadable image {path}')
    return img


def solve_lens(folder):
    views, size = [], None
    for path in sorted(folder.iterdir()):
        if path.suffix.lower() not in ('.png', '.jpg', '.jpeg'):
            continue
        image = read_image(path)
        if size is None:
            size = image.shape[1::-1]
        if size != image.shape[1::-1]:
            raise ValueError('Use a single stream resolution')
        pts = corners(image)
        if pts is not None:
            views.append(pts)
    return intrinsics(views, size)


def world_rows(distances):
    return np.float32([(x, y) for y in distances for x in (-.15, .15)])


def ground(points, size):
    # Six fitted markers, then four independent lookahead check markers.
    src = np.float32(points)
    if src.shape != (10, 2) or not np.isfinite(src).all() or (src < 0).any() or (src >= size).any():
        raise ValueError('Need ten visible markers')
    if np.any(src[::2,0] >= src[1::2,0]):
        raise ValueError('Select each row from left to right')
    H, _ = cv2.findHomography(world_rows([.35, .85, 1.70]), src[:6])
    if H is None:
        raise ValueError('Invalid ground markers')
    def project(pts, matrix):
        matrix = matrix / np.max(np.abs(matrix))
        return cv2.perspectiveTransform(pts.reshape(-1, 1, 2), matrix).reshape(-1, 2)
    observed = project(src, np.linalg.inv(H))
    errors = np.linalg.norm(observed-world_rows([.35,.85,1.70,.45,1.20]), axis=1)
    if not np.isfinite(errors).all() or errors.max() > .04:
        raise ValueError(f'Ground error {errors.max()*1000:.1f} mm exceeds 40 mm. Check points.')
    configs = {}
    for label in ('near', 'far'):
        cfg = json.loads((CONFIG/f'sim_320x240_{label}.json').read_text())
        pts = project(world_rows([cfg['far_m'], cfg['near_m']]), H)
        cfg.update(points=pts[[0,1,3,2]].tolist(), calibration_size=list(size))
        configs[label] = cfg
    return configs, errors.tolist()


def capture(url, folder):
    folder.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(url)
    try:
        while True:
            ok, image = cap.read()
            if not ok:
                raise RuntimeError('No camera frame')
            cv2.imshow('Space saves raw frame - Q quits', image)
            key = cv2.waitKey(20) & 255
            if key in (27, ord('q')):
                break
            if key == 32:
                import time
                if not cv2.imwrite(str(folder/f'{time.time_ns()}.png'), image):
                    raise RuntimeError('Could not save frame')
    finally:
        cap.release()
        cv2.destroyAllWindows()


def pick(img):
    scale = max(1, 960//img.shape[1])
    view = cv2.resize(img, None, fx=scale, fy=scale)
    pts = []
    name = 'Ground markers - backspace undoes - escape cancels'
    cv2.namedWindow(name)
    def click(event, x, y, flags, data):
        if event == cv2.EVENT_LBUTTONDOWN:
            pts.append([(x+.5)/scale-.5, (y+.5)/scale-.5])
    cv2.setMouseCallback(name, click)
    while len(pts) < 10:
        frame = view.copy()
        for p in pts:
            cv2.circle(frame, tuple(np.rint(np.array(p)*scale).astype(int)), 4, (0,255,0), -1)
        row = [.35,.85,1.70,.45,1.20][len(pts)//2]
        label = f'{row:.2f} m  ' + ('right' if len(pts)%2 else 'left')
        cv2.putText(frame, label, (20,35), cv2.FONT_HERSHEY_SIMPLEX, .85, (0,0,255), 2)
        cv2.imshow(name, frame)
        key = cv2.waitKey(20) & 255
        if key == 27:
            raise SystemExit('Cancelled')
        if key in (8,127) and pts:
            pts.pop()
    cv2.destroyAllWindows()
    return pts


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['capture','solve'])
    parser.add_argument('folder', type=Path)
    parser.add_argument('--url', default='http://127.0.0.1:8081/stream')
    parser.add_argument('--floor', type=Path)
    parser.add_argument('--out', type=Path, default=Path('ov3660'))
    args = parser.parse_args()
    if args.mode == 'capture':
        capture(args.url, args.folder)
    else:
        if not args.floor:
            parser.error('solve needs --floor IMAGE')
        lens = solve_lens(args.folder)
        print('Lens RMS (px)', lens['rms_px'])
        raw = read_image(args.floor)
        if raw.shape[1::-1] != lens['size']:
            parser.error('Floor and lens images must have identical resolution')
        corrected = cv2.undistort(raw, np.array(lens['K']), np.array(lens['D']))
        points = pick(corrected)
        configs, errors = ground(points, lens['size'])
        args.out.mkdir(parents=True, exist_ok=False)
        lens.update(marker_errors_m=errors, markers_px=points)
        for key, value in dict(configs, lens=lens).items():
            (args.out/f'{key}.json').write_text(json.dumps(value, indent=2))
        print('Lookahead errors (mm)', np.round(np.array(errors[6:])*1000, 1))
