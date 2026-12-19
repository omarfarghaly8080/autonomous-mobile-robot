"""ESP32 camera lane guidance. See README.md for mounting and calibration."""
import argparse
import json
import socket
from pathlib import Path

import cv2
import numpy as np


def calibrate(cam, args):
    cols, rows = args.board
    grid = np.zeros((rows * cols, 3), np.float32)
    grid[:, :2] = np.mgrid[:cols, :rows].T.reshape(-1, 2)
    samples = []
    while True:
        frame = read(cam)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        ok, corners = cv2.findChessboardCorners(gray, (cols, rows))
        if ok:
            cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                             (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 30, .01))
            cv2.drawChessboardCorners(frame, (cols, rows), corners, ok)
        label(frame, f"{len(samples)} views | SPACE capture | ENTER solve | Q quit")
        cv2.imshow("Lens calibration", frame)
        key = cv2.waitKey(1) & 255
        if key == ord("q"):
            return
        if key == 32 and ok:
            samples.append(corners.copy())
        if key == 13 and len(samples) >= 12:
            break
    size = gray.shape[::-1]
    rms, k, d, _, _ = cv2.calibrateCamera([grid] * len(samples), samples, size, None, None)
    print(f"Lens reprojection RMS: {rms:.2f} px")
    if not np.isfinite(rms) or rms > 1.5:
        raise SystemExit("Repeat with sharper, varied views. Fit exceeded 1.5 px RMS.")
    input("Place the floor rectangle, remove the checkerboard, then press Enter.")
    # Open a fresh stream to discard frames buffered during setup.
    cam.release()
    if not cam.open(source(args.source)):
        raise SystemExit("Could not reopen the camera.")
    frame = cv2.undistort(read(cam), k, d)
    clicks = []
    window = "Ground calibration"
    cv2.namedWindow(window)
    def click(event, x, y, flags, data):
        if event == cv2.EVENT_LBUTTONDOWN and len(clicks) < 4:
            clicks.append((x, y))
    cv2.setMouseCallback(window, click)
    while True:
        view = frame.copy()
        for i, p in enumerate(clicks):
            cv2.putText(view, str(i + 1), p, 0, .7, (0, 0, 255), 2)
        label(view, "Far L, Far R, Near R, Near L | R reset | Enter save")
        cv2.imshow(window, view)
        key = cv2.waitKey(30) & 255
        if key == ord("q"):
            return
        if key == ord("r"):
            clicks.clear()
        if key == 13 and len(clicks) == 4:
            pts = np.array(clicks, np.int32)
            if cv2.isContourConvex(pts) and cv2.contourArea(pts, oriented=True) > 100:
                break
            print("Invalid rectangle. Click again.")
            clicks.clear()
    args.profile.write_text(json.dumps(dict(size=size, k=k.tolist(), d=d.tolist(),
                                  points=clicks, width=args.width, rms=rms), indent=2))
    print("Saved", args.profile)


def read(cam):
    ok, frame = cam.read()
    if not ok:
        raise SystemExit("Camera frame unavailable. Guidance stopped.")
    return frame


def label(frame, msg):
    cv2.putText(frame, msg, (6, 22), 0, .5, (0, 180, 255), 2)


def edges(mask, y):
    pairs = []
    for row in mask[y-5:y+6]:
        changes = np.diff(np.r_[0, row > 0, 0].astype(int))
        runs = [(a, b) for a, b in zip(np.where(changes == 1)[0], np.where(changes == -1)[0])
                if 2 <= b-a <= 60 and a > 0 and b < len(row)]
        if len(runs) == 2 and runs[1][0] - runs[0][1] >= 30:
            pairs.append((runs[0][1], runs[1][0]))
    if len(pairs) >= 8 and np.max(np.ptp(pairs, axis=0)) < 25:
        return np.median(pairs, axis=0)


def wheel_command(steering, speed):
    if steering is None:
        return (0, 0)
    return (round(speed * (1 + min(0, steering))),
            round(speed * (1 - max(0, steering))))


def track(cam, args, send):
    cfg = json.loads(args.profile.read_text())
    size = tuple(cfg["size"])
    k = np.array(cfg["k"])
    maps = cv2.initUndistortRectifyMap(k, np.array(cfg["d"]), None, k, size, cv2.CV_16SC2)
    h = cv2.getPerspectiveTransform(np.float32(cfg["points"]),
                                    np.float32([[0,0],[639,0],[639,319],[0,319]]))
    while True:
        frame = read(cam)
        if frame.shape[1::-1] != size:
            raise SystemExit("Resolution changed. Recalibrate.")
        view = cv2.warpPerspective(cv2.remap(frame, *maps, cv2.INTER_LINEAR), h, (640,320))
        gray = cv2.cvtColor(view, cv2.COLOR_BGR2GRAY)
        _, mask = cv2.threshold(gray, args.dark, 255, cv2.THRESH_BINARY_INV)
        near, far = edges(mask, 285), edges(mask, 105)
        result = {"valid": False, "steering": None}
        if near is not None and far is not None:
            scale = cfg["width"] / 639
            left, right = (319.5-near[0])*scale, (near[1]-319.5)*scale
            steering = float(np.clip((far.mean()-319.5) / ((far[1]-far[0])/2), -1, 1))
            result = dict(valid=True, left_cm=round(left, 1), right_cm=round(right, 1),
                          steering=round(steering, 3))
            for y, pair in [(285, near), (105, far)]:
                for x in pair:
                    cv2.circle(view, (int(x), y), 4, (0,255,0), -1)
        wheels = wheel_command(result["steering"], args.speed)
        result.update(left_pwm=wheels[0], right_pwm=wheels[1])
        send(wheels)
        print(json.dumps(result), flush=True)
        label(view, str(result))
        cv2.imshow("Lane tracking", view)
        if cv2.waitKey(1) & 255 == ord("q"):
            return


def source(value):
    return int(value) if value.isdecimal() else value


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["calibrate", "track"])
    p.add_argument("source", help="MJPEG stream URL or USB video device index")
    p.add_argument("--profile", type=Path, default=Path("camera.json"))
    p.add_argument("--board", type=int, nargs=2, default=(9,6), metavar=("COLS","ROWS"))
    p.add_argument("--width", type=float, help="floor rectangle width in cm")
    p.add_argument("--dark", type=int, default=75, help="black tape grayscale threshold")
    p.add_argument("--drive-ip", help="optional IP of ESP32 wheel controller (UDP 4210)")
    p.add_argument("--speed", type=int, choices=range(256), metavar="0..255", default=65)
    args = p.parse_args()
    if args.mode == "calibrate" and (not args.width or args.width <= 0):
        p.error("Calibration requires --width in centimetres")
    cam = cv2.VideoCapture(source(args.source))
    try:
        if not cam.isOpened():
            p.exit(1, "Cannot open camera source. Check URL/device and stream firmware.\n")
        if args.mode == "calibrate":
            calibrate(cam, args)
        else:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
                def send(wheels):
                    if args.drive_ip:
                        udp.sendto(bytes(wheels), (args.drive_ip, 4210))
                try:
                    track(cam, args, send)
                finally:
                    send((0, 0))
    finally:
        cam.release()
        cv2.destroyAllWindows()
