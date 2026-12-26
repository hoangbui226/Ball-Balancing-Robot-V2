# Ball Balancing Robot V2

<p align="center">
  <img src="media/cover.jpg" alt="Ball balancing robot with the ESP32-CAM on the camera tower" width="600">
</p>

A ball-on-plate balancer: a camera finds an orange ball, and three servos tilt the plate to keep the ball at the center.

## Demo

<p align="center">
  <a href="media/demo.mp4">
    <img src="media/demo.jpg" alt="Demo: the plate holding the ball at the center (click to play the video)" width="700">
  </a>
</p>

Click the picture to play [`media/demo.mp4`](media/demo.mp4).

| <img src="media/esp32_connections.jpg" alt="ESP32-CAM in its cradle on the camera tower" width="400"> | <img src="media/cad.png" alt="Fusion 360 model of the V2 mechanism" width="400"> |
|:---:|:---:|
| ESP32-CAM on the camera tower | Fusion 360 model |

It runs in two configurations:

| | **A. ESP32-CAM only** (current) | **B. ESP32-CAM + STM32** |
|---|---|---|
| Vision | ESP32-CAM, core 0 | ESP32-CAM |
| Control (PID, IK, servos) | ESP32-CAM, core 1 | STM32L152RE |
| Link between them | none, same chip | UART, 460800 baud |
| Boards | 1 (about €2) | 2 |
| Firmware | [`esp32_firmware/`](esp32_firmware/) | [`vision/ball_track/`](vision/ball_track/) + [`firmware/`](firmware/) |
| Tuning tool | [`esp32_firmware/view.py`](esp32_firmware/view.py): camera, live plot, live PID, servo offsets | [`vision/ball_track/view.py`](vision/ball_track/view.py): camera and color test; PID set in code |

The project started as configuration B. After the STM32 burned out, the control loop was moved onto the ESP32-CAM's second core, which became configuration A.

## How it works

The pipeline is the same in both configurations. Only where the control runs is different.

```
OV2640 camera (160x120 YUV422)
        │
        ▼
Vision: find the orange ball by color (sub-pixel centroid, no OpenCV)
        │  x, y  (half pixels)
        │      A: function call on the same chip
        │      B: "x: .., y: .." line over UART to the STM32
        ▼
Control: error from plate center → deadband → PID → inverse kinematics → 3 servos (50 Hz PWM)
```

- **Vision** runs on the ESP32-CAM as a FreeRTOS task pinned to core 0.
  - Each frame is tested pixel by pixel for "orange" using Cr / Cb / Y thresholds.
  - The ball's center is the centroid of those pixels.
  - Coordinates are in half pixels (pixel × 2), so the center has sub-pixel resolution.
- **Control** runs once per camera frame:
  - Error from the plate center, then a deadband.
  - PID control.
  - The output is limited with `theta = k·tanh(beta·r)`.
  - Inverse kinematics turns tilt amount and direction into three servo angles.
- **Video streaming** to the PC never blocks vision or control. Picture bytes are written only as fast as the USB serial buffer takes them (about 3–4 pictures/s at 1.5 Mbaud). It is for debugging only.

### Differences between the two control firmwares

| | A. ESP32 (`esp32_firmware/`) | B. STM32 (`firmware/`) |
|---|---|---|
| Deadband | 5, subtracted (no jump at its edge) | 10, hard cut |
| Filtering | low-pass on the D term only | low-pass on the whole PID output |
| Tilt direction trim | `phi_off`, adjustable | none |
| Servo command | float, 16-bit LEDC PWM (about 0.03°/step) | whole degrees, TIM2/TIM3 PWM (1 µs/step) |
| Servo trim | 3 offsets, adjustable live in 0.01° steps | fixed in code (−10° on one servo) |
| Tuning | live over serial from `view.py` | edit `pid.c` and reflash |
| Log | inside `view.py` | `x y dt` lines on USART2 (115200), for MATLAB |
| IK geometry | V2 dimensions from the CAD | older dimensions (see the note below) |

> **Note:** `firmware/Core/Src/ik.c` still has the dimensions of the earlier mechanism. To run configuration B on the V2 mechanism, copy the geometry constants (`top_radius`, `upper_arm`, `lower_arm`, `bottom_radius`, `height`, `servo_level`) from `esp32_firmware/ik.c`. Then check the startup and level angles in `main.c`.

## Repository layout

| Folder | Contents |
|---|---|
| [`esp32_firmware/`](esp32_firmware/) | Configuration A: ESP32-CAM vision + control (Arduino), and its `view.py` app |
| [`vision/ball_track/`](vision/ball_track/) | Configuration B, vision side: ESP32-CAM sketch that sends `x, y` to the STM32, and its `view.py` |
| [`firmware/`](firmware/) | Configuration B, control side: STM32L152RE (STM32CubeIDE project) |
| [`cad/`](cad/) | Fusion 360 model (`Ball Balancer V2.f3d`) |
| [`print/`](print/) | 3D-print files (`.3mf`) |
| [`pcb/`](pcb/) | KiCad carrier board (schematic + PDF) |

## Hardware

- ESP32-CAM (AI Thinker) with OV2640
- 3× digital servos
- 5 V supply that can deliver enough current for the servos
- USB-serial adapter (FTDI or similar) for flashing the ESP32-CAM
- An orange ball (a 40 mm ping-pong ball works well)
- Configuration B only: an STM32L152RE board. Pin names below are for the Arduino-style headers of a Nucleo-64 board.

---

## Configuration A: ESP32-CAM only

### Wiring

| ESP32-CAM pin | Use |
|---|---|
| GPIO 13 | Servo 1 (120° arm) |
| GPIO 14 | Servo 2 (+X arm) |
| GPIO 15 | Servo 3 (240° arm) |
| GPIO 1 / GPIO 3 | UART TX / RX (USB serial) |
| GPIO 0 | Tie to GND while flashing |
| 5V, GND | Power |

The camera uses its own internal pins. Do not use GPIO 16 (PSRAM) or GPIO 12 (a strapping pin).

### Build and flash

1. In the Arduino IDE (or arduino-cli), install the **esp32** board package and select **AI Thinker ESP32-CAM** (`esp32:esp32:esp32cam`).
2. Open `esp32_firmware/esp32_firmware.ino`.
3. Connect GPIO 0 to GND, reset the board, then upload.
4. Disconnect GPIO 0 and reset again. The servos do a short startup sweep, then the plate starts balancing.

VS Code tasks for building and uploading are also in `.vscode/tasks.json`.

### Tuning app

```bash
pip install opencv-python numpy pyserial
python esp32_firmware/view.py --port COM7
```

Close the Arduino Serial Monitor first, because it holds the port.

The app shows:
- the live camera picture, with the detected ball, its recent path and the deadband square;
- a live plot of the error from the plate center;
- the control loop's sample rate.

From the app you can:
- **Tune PID live** (kp, ki, kd, alpha, beta, phi_off). Save sends the values to the ESP32 and writes them into `pid.c`.
- **Open Settings.** The plate holds its startup pose and ignores the ball, so you can level it: move each servo offset in 0.1° or 0.01° steps, then Save writes the offsets into `control.cpp`.

Saved values are written to the source files. Flash once more to keep them after the ESP32 resets.

Keys: `m` toggles the color mask, `F11` switches to full screen, `Esc` leaves full screen, `q` quits. Left-click a pixel to print its Y / Cb / Cr values.

---

## Configuration B: ESP32-CAM + STM32

### Wiring

| From | To | Use |
|---|---|---|
| ESP32-CAM GPIO 13 (TX) | STM32 PA10 / D2 (USART1 RX) | ball position, 460800 baud |
| ESP32-CAM GND | STM32 GND | common ground |
| STM32 PA5 / D13 (TIM2 CH1) | Servo 1 | |
| STM32 PA6 / D12 (TIM3 CH1) | Servo 2 | |
| STM32 PA7 / D11 (TIM3 CH2) | Servo 3 | |
| STM32 PA2 (USART2 TX) | USB virtual COM port | `x y dt` log, 115200 baud |

### Build and flash

1. **ESP32-CAM:** flash `vision/ball_track/ball_track.ino` the same way as in configuration A.
2. **STM32:** open `firmware/` in STM32CubeIDE, then build and flash.
3. Power both boards and reset them. The STM32 runs the servo startup sweep and then waits for position lines from the ESP32.

The ESP32 sends one line per frame, for example:

```
x: 167, y: 122, frame: 17, q: 21000, det: 3000
```

- `x`, `y`: ball position in half pixels.
- `frame`: milliseconds since the previous frame.
- `q`: microseconds from the frame timestamp until detection starts.
- `det`: microseconds the detection took.

### Vision tool

```bash
python vision/ball_track/view.py --port COM7
```

This shows the camera picture and what the STM32 receives, and has sliders for the orange color test. Reset the ESP32 before running the robot, because the camera drops frames while the stream is on. PID gains for this configuration are in `firmware/Core/Src/pid.c`.

---

## Status and known limits

- **Configuration A:** on the real hardware the control loop currently runs at **about 20 Hz**; the target is 60 Hz. The cause (camera exposure or detection time) is still being investigated.
- The video stream is limited to about 3–4 fps by the serial link. It is for debugging only and does not affect control.
- Detection depends on lighting: strong glare on the plate can bias the measured ball center. Diffuse light works best.
- **Configuration B:** needs the IK geometry update described above to run on the V2 mechanism.
