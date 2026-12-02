"""One-time floor calibration. Run with Python, pyserial, numpy and opencv-python."""
import argparse
import time

import cv2
import numpy as np
import serial


def line_starting(port, prefix):
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        line = port.readline().strip()
        if line.startswith(prefix):
            return line
    raise RuntimeError("No expected response from the onboard lane firmware.")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port")
    args = parser.parse_args()
    with serial.Serial(args.port, 115200, timeout=2) as port:
        time.sleep(2)
        port.reset_input_buffer()
        port.write(b"SNAP\n")
        _, width, height = line_starting(port, b"FRAME ").split()
        w, h = int(width), int(height)
        pixels = port.read(w*h)
        if len(pixels) != w*h:
            raise RuntimeError("Incomplete snapshot. Retry.")
        gray = np.frombuffer(pixels, np.uint8).reshape(h, w)
        preview = cv2.cvtColor(cv2.resize(gray, None, fx=4, fy=4), cv2.COLOR_GRAY2BGR)
        points = []
        status = "Select all four paper corners."
        title = "Click NEAR left, NEAR right, FAR right, FAR left | Enter save | R redo | Q exit"
        cv2.namedWindow(title)
        def click(event, x, y, flags, data):
            if event == cv2.EVENT_LBUTTONDOWN and len(points) < 4:
                points.append((x, y))
        cv2.setMouseCallback(title, click)
        while True:
            view = preview.copy()
            for i, point in enumerate(points):
                cv2.putText(view, str(i+1), point, 0, .7, (0,0,255), 2)
            if len(points) > 1:
                cv2.polylines(view, [np.int32(points)], len(points)==4, (0,180,255), 1)
            view = cv2.copyMakeBorder(view, 0, 32, 0, 0, cv2.BORDER_CONSTANT)
            cv2.putText(view, status, (6, view.shape[0]-10), 0, .50, (255,255,255), 1)
            cv2.imshow(title, view)
            key = cv2.waitKey(30) & 255
            if key == ord("q"):
                return
            if key == ord("r"):
                points.clear()
                status = "Select all four paper corners."
            if key in (10,13):
                if len(points) != 4:
                    status = f"{len(points)} of 4 corners selected. Click the remaining corners."
                    continue
                corners = np.float32(points)/4
                if not cv2.isContourConvex(corners):
                    status = "Corners cross or overlap. Press R and click around the sheet."
                elif cv2.contourArea(corners)<=200:
                    status = "Selection too small. Press Q, move the sheet closer, then rerun."
                else:
                    break
                print(status, flush=True)
        ground = np.float32([[-14.85,0],[14.85,0],[14.85,21],[-14.85,21]])
        matrix = cv2.getPerspectiveTransform(ground, corners)
        packet = "CAL " + " ".join(format(v, ".9g") for v in matrix.flat) + "\n"
        port.reset_input_buffer()
        port.write(packet.encode("ascii"))
        line_starting(port, b"CAL_OK")
        print("Ground calibration saved on the camera.")


if __name__ == "__main__":
    try:
        main()
    finally:
        cv2.destroyAllWindows()
