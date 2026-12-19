# ESP32-S3 camera lane tracker

The ESP32-S3 supplies a live MJPEG stream over Wi-Fi. Python runs on the Windows computer. Use the actual stream URL from your board's camera firmware. A board exposed as a USB webcam can use device index 0. A serial programming port alone cannot supply this video input.

Open a terminal in this folder. Install dependencies with `python -m pip install opencv-python numpy`. Run the following commands with your actual stream URL.

## Calibrate the mounted camera

1. Secure the camera, point it forward and downward, and keep the operating resolution and mount angle fixed. Print a flat checkerboard with 10 × 7 squares (9 × 6 inner corners).
2. Mark four corners of a rectangle on the flat driving surface. Align its sides with the vehicle's forward axis and center its width on the chassis centerline. Place the near edge just ahead of the bumper and the far edge about one car length farther forward. Choose a width that contains both lane stripes with room outside them. Measure the width in centimetres. Keep all four points visible.
3. Start calibration, substituting the measured width for 80.

   ```powershell
   python lane_tracker.py calibrate "YOUR_STREAM_URL" --width 80
   ```

4. Move the checkerboard through the image center, edges and corners, varying its tilt and distance. With all corners detected and the board still, press Space once per distinct pose. Capture at least 12 views and press Enter. The terminal reports the lens fit error in pixels.
5. Follow the terminal prompt. Click the floor rectangle's far-left, far-right, near-right and near-left corners in order, as seen from the car. Press Enter to save camera.json in the working folder. Remove the floor markers. Repeat calibration after moving the mount or changing resolution.

## Track

```powershell
python lane_tracker.py track "YOUR_STREAM_URL"
```

Each valid frame prints JSON. For example, `{"valid": true, "left_cm": 8.0, "right_cm": 22.0, "steering": 0.47}` means the car's projected centerline is closer to the left stripe. Distances measure sideways to each stripe's inner edge at the near scan row, slightly ahead of the bumper. To estimate side clearance there, subtract half the car width from each distance. A negative distance means the projected centerline lies beyond that boundary.

Steering uses the midpoint between the stripes farther ahead. Positive requests right, negative requests left, and zero requests straight. The range is −1 to +1. These values are guidance for a steering controller. Motor and servo integration depends on the car's controller and protocol.

For differential drive, each frame also reports left_pwm and right_pwm (0–255). A right turn slows the right wheel. To drive, integrate the two-byte UDP receiver in wheel_receiver/wheel_receiver.ino with your existing ESP32 motor code. Byte one controls the left wheel and byte two the right. The example assumes independent forward PWM inputs and requires your actual pins, direction/enable configuration and Wi-Fi credentials. The receiver stops both wheels after 300 ms without a command. With the wheels lifted, verify the sides, forward directions and stop behavior first. Then add `--drive-ip CAR_ESP32_IP --speed 65` to the tracking command. Both boards and the computer must be mutually reachable on the network.

Use dark continuous stripes on a lighter, evenly lit surface. Adjust `--dark 75` if necessary. Green dots mark the detected edges in the overhead view. Ambiguous or missing stripe pairs produce `{"valid": false, "steering": null}`. A controller consuming this stream should stop on invalid or stale data. Press Q in the preview window to exit.
