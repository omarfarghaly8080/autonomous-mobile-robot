# Operating the physical robot

The ESP32 host runs the motors, encoders, ultrasonic sensor, IMU and dashboard. The ESP32-S3 camera estimates lane distances locally. It sends them directly to the host over ESP-NOW and serves a grayscale preview over Wi-Fi. Once both boards are programmed, the robot runs without a PC or router.

[First installation](#first-installation) · [Calibration](#calibrate-the-camera) · [Driving](#drive-and-stop) · [Troubleshooting](#troubleshooting)

## Start here if the boards are already programmed

1. Keep motor power off. Position the car between dark stripes on a light floor. Start in the right lane. Leave the adjacent lane clear. Place a flat target about 1 m ahead for the initial ultrasonic check.
2. Power the host and camera. Keep the car still for about 15 seconds during gyro startup. The host takes 4,000 samples when it detects the IMU.
3. Connect your phone to **AMR_CAR** using the password programmed into both boards. Stay connected if the phone reports no internet. Open [the dashboard](http://192.168.4.1/) in a browser.
4. Confirm **IDLE**, zero motor PWM, a changing preview and increasing packet count. Check the two lane distances against a ruler. Verify the filtered range follows the target when you move it. Remove the test target before driving and check the range again.
5. Complete the checks under [Drive and stop](#drive-and-stop) before applying motor power.

**Keep a physical motor power cutoff within reach.** Closing the page, losing Wi-Fi or losing lane detection does not stop the car. The robot cannot check whether the adjacent lane is clear. Use a controlled test track away from people.

## First installation

| Folder | Purpose |
| --- | --- |
| [CarHost](CarHost/) | Current host sketch. Controller.h includes the dashboard and drive logic. Sensors.h handles the IMU and receiver. LaneGuard.h contains steering and compile-time checks. |
| [CameraNow](CameraNow/) | Current PlatformIO camera project. Includes the original mount's A4 transform. |
| [tools](tools/) | USB calibration and optional PC preview. |
| [examples/LaneHost](examples/LaneHost/) | Receiver-only diagnostic sketch. Uploading this in place of CarHost removes the drive controls. |
| [legacy](legacy/) | Earlier PC tracker, UDP example and USB camera firmware. These are separate experiments. |

### Wiring for this build

Disconnect power before changing wiring. Use the motor driver's appropriate supply and a common signal ground with the host. Do not feed a 5 V echo directly into the ESP32. Use the existing divider or a suitable level shifter.

| Host connection | GPIO |
| --- | --- |
| Left motor driver IN3 / IN4 | 26 / 25 |
| Right motor driver IN1 / IN2 | 27 / 32 |
| Left encoder A / B | 19 / 18 |
| Right encoder A / B | 13 / 33 |
| Ultrasonic TRIG / ECHO | 12 / 14 |
| IMU SDA / SCL | 21 / 22, address 0x68 |

The camera uses XCLK 15, SDA 4, SCL 5, D0–D7 on 11, 9, 8, 10, 12, 18, 17, 16, VSYNC 6, HREF 7 and PCLK 13. Check your camera module's pinout before replacing it. Communication between boards is wireless.

### Build and flash

1. From this hardware directory, copy [RobotSecrets.example.h](RobotSecrets.example.h) to both `CarHost/RobotSecrets.h` and `CameraNow/src/RobotSecrets.h`. Set the same private AP password in both copies. These local files are ignored by Git. The original password is not included.
2. For replacement boards, update the host station MAC in `CameraNow/src/main.cpp` and the camera sender MAC in `CarHost/Sensors.h`. This pair uses host `80:F3:DA:54:76:74` and camera `94:A9:90:0C:16:74`. Both use channel 1. The preview uses 192.168.4.200. Keep that address free.
3. Connect only the host by USB. Open [CarHost.ino](CarHost/CarHost.ino) in Arduino IDE with ESP32 Arduino core 3.3.8. Select **ESP32 Dev Module**, the host port and upload speed 115200. Upload. The original host was COM3.
4. Connect the ESP32-S3 camera by USB. Open the CameraNow folder in PlatformIO and upload environment **camera**. The tested platform was espressif32 8.0.0. From the hardware directory the equivalent command is `pio run -d CameraNow -e camera -t upload --upload-port COM9`. Replace COM9 with the actual camera port.
5. Open the host serial monitor at 115200 baud. Verify the station MAC and watch the camera packet count. A valid packet contains two little-endian float32 values, left then right in centimeters. A pair of −1 values means the camera did not find both stripes. ESP-NOW is unencrypted. Keep the control network private.

## Calibrate the camera

Recalibrate after moving the camera or changing the mount. Keep the wheels still, disable motor power and close other serial monitors on the camera port.

1. Install the PC dependencies from this directory with `python -m pip install -r tools/requirements.txt`.
2. Place a flat A4 sheet on the driving surface. Center it on the chassis centerline, with the 29.7 cm edge across the track and 21 cm along the direction of travel. All four corners must be visible.
3. Run `python tools/calibrate_a4.py COM9`. Click the corners in the order shown. Press **R** to redo or **Enter** to save. Wait for confirmation that the calibration was saved on the camera.

```text
                Forward
             4 -------- 3    far
             |          |
             |    A4    |    21 cm
             1 -------- 2    near
                29.7 cm
                 Car
```

4. Remove the sheet without moving the car. Check both distances on the dashboard. The camera samples 27–33 cm forward of the sheet's former near edge. This extends beyond the calibration sheet. Measure from the projected vehicle centerline to each stripe center at that location. Compare the sum with the measured lane width. These estimates are not tire clearance.
5. Optional PC diagnostics: `python tools/lane_preview.py COM9`. Press **C** to freeze, click in the same order, **Enter** to save locally, right-click to undo, **Esc** to cancel and **Q** to quit. This viewer runs its own detector. Its calibration file affects the PC only. [a4_ground.json](tools/a4_ground.json) records the original PC transform for reference. Use the camera tool in step 3 for autonomous driving.

## Drive and stop

- With the wheels lifted, check that each encoder count increases when you rotate its wheel forward. Verify the configured 360 ticks per revolution, 3 cm wheel radius and 26 cm wheel separation. Test motor direction briefly with the chassis secured and the sensor facing a valid target. Press **STOP** before lowering the car.
- **Start** resets odometry and starts following. It requires a fresh range and more than 28 cm clearance. **STOP** commands zero PWM. **Reset** stops and clears the run state. Confirm zero PWM and stationary wheels before handling the car.
- The first 0.8 seconds ramp up speed. A 4% reduction in right motor command fades over 1.5 seconds to compensate for initial left drift. Check actual tracking before tuning these values. Wheel feedback remains active.
- **Lane assist** waits for three consecutive observations with at least 4 cm offset and a stripe within 16 cm of center. A 26 cm left and 14 cm right reading calls for a gentle left correction. Correction releases below 3 cm offset or above 17 cm nearest-stripe distance. It is limited to 0.12 rad/s. Widths outside 32–48 cm, missing readings and observations older than 250 ms disable correction. The dashboard can still display a reading for up to 500 ms.
- **Obstacle avoidance** is independent. A median of three valid echoes and three confirmations at or below 60 cm trigger a lane change when allowed. Planned lane width is 40 cm, switch length 95 cm and cooldown distance 1.2 m. Emergency thresholds are 28 cm while following and 18 cm while switching. Three close echoes trigger an emergency stop. A missing valid echo for 350 ms also stops motion. The IMU reports yaw for monitoring. The switch uses encoder odometry.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| No dashboard | Join AMR_CAR and type http://192.168.4.1/ explicitly. Wait for startup calibration. |
| Preview offline | Open [one JPEG](http://192.168.4.200/frame.jpg) on the same Wi-Fi. Check the camera password and power. The preview refreshes individual frames. |
| No signal | Verify both station MACs, channel 1 and power. The packet counter should increase. |
| No pair | Packets are arriving. Check lighting, dark tape, both stripe edges, camera angle and calibration. |
| Start disabled or emergency stop | Check for a stable target within the 2–250 cm range. Open space can produce no echo. Inspect TRIG, ECHO, level shifting and ground. Clear the cause before restarting. |
| IMU unavailable | Verify SDA, SCL, power and address. The startup code accepts IDs 0x68 and 0x70. Restart stationary. |
| Strong steering | Stop. Check the displayed drive state, both encoder directions and lane distances. A SWITCH maneuver uses separate control from lane assist. |

## Verification limits

The original boards passed firmware upload verification. The host received camera packets and fetched JPEG frames over Wi-Fi. The steering logic passed its compile-time checks. At the last stationary check the camera reported no pair, the ultrasonic sensor had no valid echo and the IMU was unavailable. Physical steering, stopping distances and measurement accuracy still need a controlled track test.

