# Ball Balancing Robot V2

<p align="center">
  <img src="media/cover.jpg" alt="Ball balancing robot with the ESP32-CAM on the camera tower" width="600">
</p>

A three-servo plate that keeps a ball centered. An ESP32-CAM looks down at the plate and finds an orange ball. A PID loop and the plate's inverse kinematics then drive the three servos.

The control can run on **either board**:

- **ESP32-CAM only.** One €2 board does vision on one core and control on the other.
- **ESP32-CAM + STM32 Nucleo.** The ESP32-CAM does vision and sends the ball position over UART to an STM32, which does control.

Both versions use the same inverse kinematics, PID gains, deadband, startup and lost-ball behavior, so they drive the same V2 mechanism in the same way.

## Demo



https://github.com/user-attachments/assets/b278eb36-e348-46ca-82d8-a50c043ea860



## Gallery

| Build | Camera | CAD |
|:---:|:---:|:---:|
| <img src="media/demo.jpg" alt="V2 robot with the ball on the plate" width="300"> | <img src="media/esp32_connections.jpg" alt="ESP32-CAM in its cradle on the camera tower" width="300"> | <img src="media/cad.png" alt="Fusion 360 model of the V2 mechanism" width="300"> |

## Two ways to run it

| | **ESP32-CAM only** | **ESP32-CAM + STM32** |
|---|---|---|
| Vision | ESP32-CAM, core 0 | ESP32-CAM |
| Control (PID, IK, servos) | ESP32-CAM, core 1 | STM32 Nucleo-L152RE |
| Link | none, same chip | UART, 460800 baud |
| Boards | 1 (about €2) | 2 |
| Firmware | [`esp32_firmware/`](esp32_firmware/) | [`vision/ball_track/`](vision/ball_track/) + [`firmware/`](firmware/) |
| Tuning | [`esp32_firmware/view.py`](esp32_firmware/view.py): camera, live plot, live PID, servo offsets | [`vision/ball_track/view.py`](vision/ball_track/view.py): camera and color test; PID set in `pid.c` |

```mermaid
flowchart LR
    CAM["ESP32-CAM<br/>find the orange ball<br/>in YUV"]

    subgraph CTRL["Control: ESP32-CAM core 1 or STM32"]
        direction TB
        ERR["Error from center<br/>+ deadband"]
        PID["PID + filter"]
        IK["Inverse kinematics"]
        ERR --> PID --> IK
    end

    SERVO["3 servos"]
    PLATE(["Plate + ball"])

    CAM -- "x, y<br/>(same chip, or UART 460800)" --> ERR
    IK -- "PWM 50 Hz" --> SERVO
    SERVO -- "tilt" --> PLATE
    CAM -. "camera sees<br/>the ball move" .- PLATE
```

## How it works

1. **Vision.**
   - The ESP32-CAM reads 160×120 YUV422 frames straight from the sensor, with no JPEG decoding.
   - It finds the orange ball by color (high Cr, low Cb), so shadows and the plate drop out.
   - The ball's center is the centroid of the orange pixels, in half pixels (pixel × 2).
   - Vision runs as a FreeRTOS task pinned to core 0.
2. **Error and deadband.**
   - The error is the ball's distance from the plate center, (167, 122) in half pixels.
   - A deadband of ±5 is *subtracted* from the error, so the error has no jump when the ball leaves the deadband.
3. **PID.**
   - One PID per axis, followed by a low-pass filter. The result is a tilt direction and a tilt amount.
   - The tilt amount is capped at 18° by `tanh`.
   - `phi_off` (−20°) turns the tilt direction to match the camera's axes with the IK axes.
4. **Inverse kinematics.**
   - Turns the tilt into three servo angles, using dimensions measured in the V2 CAD.
   - Each arm is solved in its own vertical plane.
   - 90° is the servo angle where the horn is level.
5. **Servos.** Driven by 50 Hz PWM, 500–2500 µs for 0–180°.
6. **Ball lost.** If the ball is lost for 1 s, the error goes back to zero and the plate holds still.

### What still differs between the two control firmwares

| | ESP32-CAM | STM32 |
|---|---|---|
| Low-pass filter | on the D term only | on the whole PID output |
| Servo command | float, 16-bit LEDC (about 0.03°/step) | whole degrees, TIM2/TIM3 (1 µs/step) |
| Servo trim | 3 offsets, adjustable live in 0.01° steps | fixed in `servos_set_deg` (−10° on D13) |
| PID tuning | live from `view.py` | edit `pid.c` and reflash |
| Log | inside `view.py` | `x y dt` lines on the ST-Link COM port, 115200 baud |

## V1 vs V2

[Ball Balancing Robot V1](https://github.com/hoangbui226/Ball-Balancing-Robot-V1) proved the idea. V2 is a new mechanism and new firmware.

| | V1 | V2 |
|---|---|---|
| Boards | ESP32-CAM + STM32 Nucleo (both needed) | ESP32-CAM alone, **or** ESP32-CAM + STM32 |
| Mechanism | first design, clear acrylic plate | new CAD: new arm geometry, hexagon plate, camera tower with cable guides |
| Electronics | wired to the Nucleo | KiCad carrier board ([`pcb/`](pcb/)) |
| Plate center | (160, 140) | (167, 122) |
| Deadband | ±10, hard cut | ±5, subtracted |
| PID filter | on the whole output | ESP32: on D only. STM32: on the whole output |
| Max tilt | 15° | 18° |
| Tilt direction trim | none | `phi_off` |
| IK | quadratic solve per arm, V1 dimensions | per-arm solve in its own plane, V2 dimensions, 90° = horn level |
| Level pose | 62° | 90° |
| Ball lost | back to center after 5 s | back to center after 1 s |
| Tuning | edit code and reflash; MATLAB live plots | full-screen `view.py` app: live PID, live error plot, servo offsets in 0.01° steps |

### What's new in V2

- **Runs on a single ESP32-CAM.** Vision and control share one chip, one core each, with no UART link in between. The STM32 version still works.
- **New mechanism.** A redesigned base, arms, plate and camera tower in Fusion 360 ([`cad/`](cad/)), with print files in [`print/`](print/).
- **New inverse kinematics** matching the V2 geometry, shared by both firmwares.
- **Smoother control.** A smaller, subtracted deadband with no step at its edge, a higher tilt limit, and a tilt direction trim.
- **Tuning app** ([`esp32_firmware/view.py`](esp32_firmware/view.py)):
  - a full-screen camera view with the ball's path, plus a live plot of the error;
  - PID gains changed live over serial, and saved back into `pid.c`;
  - a **Settings** mode that holds the plate at its level pose while you trim each servo in 0.01° steps.
- **Video never slows control.** Pictures stream to the PC only as fast as the serial buffer takes them. Every frame's ball position still reaches the controller.

## Hardware

| Part | Qty |
|---|---|
| ESP32-CAM (AI-Thinker) with OV2640 | 1 |
| STM32 Nucleo-L152RE (only for the STM32 version) | 1 |
| 20 kg digital servo, 180° | 3 |
| 5–6 V power supply for the servos | 1 |
| USB-serial adapter, for flashing the ESP32-CAM | 1 |
| Table tennis ball, orange | 1 |

The servos take power from the supply, not from the boards. All GNDs are common.

## Repository layout

```
esp32_firmware/    ESP32-CAM only: vision + control, and view.py
vision/ball_track/ ESP32-CAM vision for the STM32 version, and its view.py
firmware/          STM32CubeIDE project for the Nucleo-L152RE (main.c, pid.c, ik.c)
cad/               Fusion 360 design (Ball Balancer V2.f3d)
print/             3D-print files (.3mf)
pcb/               KiCad carrier board
media/             photos and video
```

---

## Run it: ESP32-CAM only

### Wiring

| ESP32-CAM pin | Use |
|---|---|
| GPIO 14 | Arm A servo (+X arm) |
| GPIO 13 | Arm B servo (120° arm) |
| GPIO 15 | Arm C servo (240° arm) |
| GPIO 1 / GPIO 3 | UART TX / RX (USB serial) |
| GPIO 0 | Tie to GND while flashing |
| 5V, GND | Power |

The camera uses its own internal pins. Do not use GPIO 16 (PSRAM) or GPIO 12 (a strapping pin).

### Build and flash

1. In the Arduino IDE (or arduino-cli), install the **esp32** board package and select **AI-Thinker ESP32-CAM** (`esp32:esp32:esp32cam`).
2. Open [`esp32_firmware/esp32_firmware.ino`](esp32_firmware/esp32_firmware.ino).
3. Connect GPIO 0 to GND, reset the board, then upload.
4. Disconnect GPIO 0 and reset again. The servos sweep 90° → 115° → 90°, then the plate starts balancing.

VS Code tasks for building and uploading are in `.vscode/tasks.json`.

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
- **Open Settings.** The plate holds 90/90/90 and ignores the ball, so you can level it: move each servo offset in 0.1° or 0.01° steps, then Save writes the offsets into `control.cpp`.

Saved values are written to the source files. Flash once more to keep them after the ESP32 resets.

Keys: `m` toggles the color mask, `F11` switches to full screen, `Esc` leaves full screen, `q` quits. Left-click a pixel to print its Y / Cb / Cr values.

---

## Run it: ESP32-CAM + STM32

### Wiring

| From | To |
|---|---|
| ESP32-CAM GPIO 13 (TX) | Nucleo D2 / PA10 (USART1 RX) |
| Arm A servo (+X arm) | Nucleo D12 / PA6 (TIM3 CH1) |
| Arm B servo (120° arm) | Nucleo D13 / PA5 (TIM2 CH1) |
| Arm C servo (240° arm) | Nucleo D11 / PA7 (TIM3 CH2) |
| All GND | common ground |

### Build and flash

1. **ESP32-CAM:** open [`vision/ball_track/ball_track.ino`](vision/ball_track/ball_track.ino) in the Arduino IDE, pick the AI-Thinker ESP32-CAM board with PSRAM enabled, and flash it.
2. **STM32:** in STM32CubeIDE, choose *File → Import → Existing Projects into Workspace*, select [`firmware/`](firmware/), then build and flash the Nucleo.
3. Power both boards. The servos sweep 90° → 115° → 90°, then the STM32 follows the ball positions from the ESP32.

The ESP32 sends one line per frame:

```
x: 167, y: 122, frame: 17, q: 21000, det: 3000
```

The fields are:
- `x`, `y`: the ball position in half pixels;
- `frame`: milliseconds since the previous frame;
- `q`: microseconds from the frame timestamp until detection starts;
- `det`: microseconds the detection took.

The STM32 logs `x y dt` on the ST-Link virtual COM port at 115200 baud.

### Vision tool

```bash
python vision/ball_track/view.py --port COM7
```

This shows the camera picture and what the STM32 receives, and has sliders for the orange color test. Reset the ESP32 before you run the robot, because the picture stream slows the tracker. PID gains are at the top of [`firmware/Core/Src/pid.c`](firmware/Core/Src/pid.c).

---

## Status and known limits

- On the real hardware, the ESP32-only control loop currently runs at **about 20 Hz**, against a target of 60 Hz. The cause (camera exposure or detection time) is still being investigated.
- The video stream is limited to about 3–4 fps by the serial link. It is for debugging only and does not affect control.
- Detection depends on lighting: strong glare on the plate can bias the measured ball center. Diffuse light works best.
- The STM32 firmware with the V2 IK builds, but has not yet been tested on the V2 mechanism.

## Credits

The V1 mechanical design started from the CAD of [I-M-Robotics-Lab/Ball-Balancing-Robot](https://github.com/I-M-Robotics-Lab/Ball-Balancing-Robot). V2 builds on V1.
