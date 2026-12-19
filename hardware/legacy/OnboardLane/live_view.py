"""Display frames and matching onboard lane estimates from the USB adapter."""
import argparse
import json
import time

import cv2
import numpy as np
import serial


def receive(port):
    port.write(b"VIEW\n")
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        header = port.readline()
        if header.startswith((b"CAMERA_ERROR", b"VIEW_ERROR")):
            raise RuntimeError(header.decode().strip())
        if header.startswith(b"VIEW "):
            _, count, metadata = header.split(b" ", 2)
            size = int(count)
            if not 0 < size <= 100000:
                raise RuntimeError("Invalid preview frame length.")
            payload = port.read(size)
            if len(payload) != size:
                raise RuntimeError("Incomplete camera frame. Reopen the preview.")
            frame = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                raise RuntimeError("Could not decode the camera frame.")
            return frame, json.loads(metadata)
    raise RuntimeError("No preview response. Upload the firmware with VIEW support first.")


def overlay(frame, result):
    image = cv2.resize(frame, None, fx=4, fy=4)
    if result["valid"]:
        points = np.array(result["edges"], dtype=int)*4+2
        for pair, color in [(points[:2], (80,220,80)), (points[2:], (0,210,255))]:
            cv2.line(image, pair[0], pair[1], color, 1)
            for point in pair:
                cv2.circle(image, point, 5, color, -1)
        steer = result["steering"]
        direction = "RIGHT" if steer > 0 else "LEFT" if steer < 0 else "STRAIGHT"
        message = (f"L {result['left_cm']:.1f} cm    R {result['right_cm']:.1f} cm"
                   f"    {direction} {steer:+.2f}")
    else:
        message = "No valid lane estimate"
    image = cv2.copyMakeBorder(image, 0, 35, 0, 0, cv2.BORDER_CONSTANT)
    cv2.putText(image, message, (8,image.shape[0]-10), 0, .65, (255,255,255), 1)
    return image


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("port", nargs="?", default="COM6")
    args = parser.parse_args()
    title = "Onboard lane camera | Q to close"
    try:
        with serial.Serial(args.port, 115200, timeout=2) as port:
            time.sleep(2)
            port.reset_input_buffer()
            while True:
                cv2.imshow(title, overlay(*receive(port)))
                if cv2.waitKey(1) & 255 in (27, ord("q")) or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE)<1:
                    break
    finally:
        cv2.destroyAllWindows()
