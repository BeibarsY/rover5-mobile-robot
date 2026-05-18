# Rover 5 Mobile Robot — Embedded Systems & Real-Time Control

A tracked mobile robot built on the Rover 5 chassis, controlled by a Raspberry Pi 4 over an L298N H-bridge motor driver. Supports remote phone-based teleoperation, IMU-based closed-loop yaw control, and x4 quadrature encoder readout — all written from scratch in C++ and Python with strict attention to real-time behavior, thread-safety, and fail-safe defaults.

---

## Demo

<!-- ============================================================
     TODO: Replace the line below with your demo GIF.

     Put your GIF at:    docs/demo.gif
     Then update to:     ![demo](docs/demo.gif)

     Recommended: 10-15 second loop, 480p width, 15 fps, < 5MB.
     Convert MP4 -> GIF at https://ezgif.com/video-to-gif or with:
       ffmpeg -i input.mp4 -vf "fps=15,scale=480:-1" -loop 0 docs/demo.gif
     ============================================================ -->

*Demo GIF coming soon — phone joystick teleoperation + IMU PD rotation to a 90° target.*

---

## Architecture

The system splits cleanly into a perception/command layer (phone, IMU, encoders), a decision layer (Flask server, PD controller, differential mixer), and an actuation layer (pigpio PWM, L298N, motors). Every closed loop has its own thread; shared state is protected by locks (Python) or atomics (C++).

![System architecture](docs/01_architecture.png)

### Power & wiring topology

The Raspberry Pi runs from a separate 5 V USB supply. Motor power comes from an 11.1 V Li-Po battery stepped down to 7.2 V by an XL4015E1 buck converter and fed to the L298N's motor-supply input. All grounds are tied together at a common bus — without this the Pi cannot reliably read the L298N's logic levels and motors twitch unpredictably.

![Power and wiring](docs/02_power_wiring.png)

### Pin mapping

| Raspberry Pi | L298N | Purpose |
|---|---|---|
| GPIO12 | ENA | PWM for Motor A |
| GPIO22 | IN1 | Direction A |
| GPIO23 | IN2 | Direction A |
| GPIO13 | ENB | PWM for Motor B |
| GPIO25 | IN3 | Direction B |
| GPIO24 | IN4 | Direction B |
| GPIO17 | Encoder A (via 5 V → 3.3 V level shifter) | Quadrature channel A |
| GPIO27 | Encoder B (via 5 V → 3.3 V level shifter) | Quadrature channel B |
| I2C SDA/SCL | AltIMU-10 v5 | Gyro readout |
| GND | L298N / XL4015 / battery GND | Common reference |

![Pin mapping reference](docs/03_pin_mapping.jpg)

---

## What's in this project

| Module | Language | What it does |
|---|---|---|
| [`src/motor_test.cpp`](src/motor_test.cpp) | C++ | 1 kHz PWM differential-drive motor control via pigpio. Demonstrates forward, reverse, and graceful stop. |
| [`src/joystick.py`](src/joystick.py) | Python | Multi-threaded Flask server with phone-based nipplejs joystick UI. Includes 500 ms safety watchdog. |
| [`src/imu_pd.py`](src/imu_pd.py) | Python | IMU yaw PD controller. ~100 Hz I2C read + ~50 Hz control loop, thread-safe shared state. |
| [`src/encoder.cpp`](src/encoder.cpp) | C++ | Thread-safe `QuadratureEncoder` class with x4 decoding, atomic counters, and glitch filtering. |

---

## Task 1 — Hardware integration

The chassis is a Rover 5 tracked platform with two brushed DC motors and built-in quadrature encoders on each motor shaft.

| Component | Role |
|---|---|
| Rover 5 chassis | Tracked platform with two DC motors + encoders |
| Raspberry Pi 4 | Main controller; runs C++ and Python programs |
| L298N H-bridge driver | Bidirectional motor control with PWM speed control |
| XL4015E1 buck converter | Steps Li-Po 11.1 V down to ~7.2 V for the motors |
| 11.1 V Li-Po battery | Motor power source |
| AltIMU-10 v5 (LSM6DS33) | Gyro for Task 4 yaw feedback |
| Logic level shifter | Required to bring 5 V encoder signals down to 3.3 V before the Pi GPIO |

<table>
<tr>
<td><img src="docs/04_hardware_setup.jpg" alt="Initial hardware wiring" width="100%"></td>
<td><img src="docs/05_mounted_robot.png" alt="Mounted on chassis" width="100%"></td>
</tr>
<tr>
<td align="center"><em>First wiring pass — Pi, L298N, XL4015E1, Li-Po, common-ground bus.</em></td>
<td align="center"><em>Final integration on the Rover 5 chassis.</em></td>
</tr>
</table>

---

## Task 2 — PWM motor control (C++)

`motor_test.cpp` brings up the L298N from a clean state and exercises the full speed envelope: forward 30%, forward 60%, stop, reverse 30%, stop. Key implementation decisions:

- **1 kHz PWM** via `gpioSetPWMfrequency` — fast enough that the motors hear a smooth voltage, slow enough to be safe for the L298N's input slew rate.
- **8-bit duty range (0–255)** via `gpioSetPWMrange`, with the public API in `[-100, +100]` for ergonomics.
- **Direction set first, PWM second** in `drive()` — flipping direction at high duty would draw an inrush spike through the H-bridge.

### Bring-up troubleshooting

The pigpio daemon takes an exclusive lock on `/var/run/pigpio.pid`. Killing it leaves the file behind; the next run fails with "Can't lock". The fix below is now in every run script in this repo:

```bash
sudo killall pigpiod 2>/dev/null ; sleep 2 ; sudo ./motor_test
```

![pigpio lock issue](docs/06_pigpio_lock_issue.png)

Before running the compiled binary, we verified each direction pin individually with `pigs` (the pigpio command-line tool) — easier than re-compiling to bisect a wiring fault:

![pigs commands GPIO check](docs/07_pigs_gpio_test.png)

### Successful motor sequence

![PWM motor test output](docs/08_pwm_motor_test.png)

All four behaviors passed: forward at two speeds, stop, reverse, stop. This confirmed direction logic, PWM scaling, and L298N wiring in one shot.

---

## Task 3 — Phone joystick teleoperation (Flask + nipplejs)

`joystick.py` exposes a single HTML page at `http://<pi-ip>:8080` that renders a full-screen nipplejs joystick on the phone. Joystick events POST to `/drive?x=...&y=...` at up to 20 Hz; the server converts the 2D vector to differential motor commands.

| Element | Implementation |
|---|---|
| Server | Flask on `0.0.0.0:8080`, `threaded=True` |
| Phone UI | nipplejs joystick + STOP button, served as inline HTML |
| Command protocol | `GET /drive?x=<value>&y=<value>` with `x, y ∈ [-1, 1]` |
| Differential mixer | `left = y + x`, `right = y - x`, then normalize so neither saturates |
| Safety | Watchdog thread stops motors if no `/drive` received for 500 ms |

The **watchdog thread** is the part recruiters/teachers usually flag for missing in student projects: if the phone disconnects, the browser tab closes, or the WiFi drops, the last command would otherwise keep the motors driving indefinitely. With the watchdog, the robot fails safe to a halt within half a second.

### Server receiving live commands

![Flask server log](docs/09_flask_server_log.png)

### Phone UI

<p align="center">
  <img src="docs/10_phone_joystick_ui.jpg" alt="Phone joystick UI" width="280">
</p>

---

## Task 4 — IMU-based yaw PD control (Python)

`imu_pd.py` rotates the robot in place to a user-entered yaw target (e.g. "90", "0", "-90") using closed-loop PD control on integrated gyroscope rate.

### I2C bring-up

`i2cdetect -y 1` confirms the LSM6DS33 (gyro+accel) at `0x6b`, the LIS3MDL (magnetometer) at `0x1e`, and the LPS25H (pressure) at `0x5d`:

![I2C scan](docs/11_i2c_scan.png)

### Algorithm

1. **Gyro bias calibration** — average 500 stationary samples once at start-up. Without this the integrated yaw drifts ~5 °/s by default (visible in the test log as `Gyro Z bias = -5.621 deg/s`).
2. **IMU thread (~100 Hz)** — read Z rate, subtract bias, integrate into yaw with the elapsed `dt`.
3. **Control thread (~50 Hz)** — compute wrapped error `err ∈ [-180, 180]`, apply PD law, clamp, command motors in opposite directions.

```
u = Kp * err - Kd * yaw_rate
left_pwm  = +u
right_pwm = -u   # opposite signs -> rotate in place
```

| Parameter | Value | Notes |
|---|---|---|
| `Kp` | 2.5 | Proportional gain |
| `Kd` | 0.15 | Damping; resists overshoot |
| Dead-band | ±2° | Stop instead of dithering when close to target |
| PWM min / max | 25 / 60 | Below 25 the motors stall; above 60 the robot lurches |
| IMU loop | ~100 Hz | I2C-bound |
| Control loop | ~50 Hz | `time.sleep(0.02)` |

![PD control loop](docs/13_pd_control_loop.png)

### Test run

Entering successive targets `90 → -90 → 180 → 0 → -90` and watching the integrated yaw track each one:

<p align="center">
  <img src="docs/12_imu_pd_run.jpg" alt="IMU PD test run" width="80%">
</p>

---

## Task 5 — Quadrature encoder readout (C++)

`encoder.cpp` is a self-contained `QuadratureEncoder` class that reads channels A and B via pigpio alert callbacks and applies **x4 decoding** through a 16-entry lookup table indexed by `(prev_state << 2) | next_state`. Every transition counts, in either direction.

```cpp
static const int8_t delta[16] = {
    //  next: 00  01  10  11
           0,  1, -1,  0,   // prev 00
          -1,  0,  0,  1,   // prev 01
           1,  0,  0, -1,   // prev 10
           0, -1,  1,  0    // prev 11
};
```

Implementation notes:

- **`std::atomic` everywhere** — the pigpio alert callback runs on a separate thread from the main loop, so `count_`, `lastState_`, `lastVelTime_`, and `lastVelCount_` are all atomic. No locks, no torn reads.
- **`gpioGlitchFilter(50 µs)`** rejects contact bounce and EMI spikes shorter than the filter window without missing real edges from a reasonably-geared motor.
- **5 V → 3.3 V level shifter is required.** Rover 5 encoders run at 5 V; the Pi's GPIO is 3.3 V tolerant only. Without a shifter, the Pi will be damaged. This is documented at the top of the file in case anyone copies the code into a new project.

### Test output

`pigs r 17` and `pigs r 27` confirmed both encoder channels were reaching the Pi at the expected logic level (after the shifter), and the compiled program then printed live counts and ω in rad/s as the wheel was turned by hand:

<p align="center">
  <img src="docs/14_encoder_test.jpg" alt="Encoder test output" width="60%">
</p>

---

## How to run

### Dependencies (Raspberry Pi OS / Debian)

```bash
sudo apt update
sudo apt install -y libpigpio-dev python3-pigpio python3-flask python3-smbus i2c-tools
sudo systemctl enable pigpiod
```

Enable I2C via `sudo raspi-config` → Interface Options → I2C → Enable.

### Build and run the C++ programs

```bash
# Motor PWM demo
g++ src/motor_test.cpp -o motor_test -lpigpio -lpthread
sudo killall pigpiod 2>/dev/null ; sleep 2 ; sudo ./motor_test

# Encoder reader
g++ src/encoder.cpp -o encoder_test -lpigpio -lpthread
sudo ./encoder_test
```

### Run the Python programs

```bash
# Phone joystick (open http://<pi-ip>:8080 on your phone)
sudo systemctl start pigpiod
hostname -I             # find the Pi IP on your network
sudo python3 src/joystick.py

# IMU PD yaw control (confirm IMU first)
sudo i2cdetect -y 1     # IMU should appear at 0x6b
sudo python3 src/imu_pd.py
# Then enter targets: 90, 0, -90, q
```

---

## Test summary

| Test | Expected behavior | Status |
|---|---|---|
| Motor 30% forward | Tracks roll forward slowly | ✅ Passed |
| Motor 60% forward | Tracks roll faster | ✅ Passed |
| Reverse 30% | Tracks roll backward | ✅ Passed |
| Stop | PWM goes to 0, motors coast | ✅ Passed |
| Phone joystick | Server receives `/drive` requests; robot responds | ✅ Passed |
| Watchdog | Motors stop within 500 ms of dropped connection | ✅ Passed |
| IMU I2C scan | Sensor addresses detected (`0x6b`, `0x1e`, `0x5d`) | ✅ Passed |
| Encoder x4 decoding | Count increments / decrements on hand-rotation | ✅ Passed |

---

## What I would do differently

A few honest observations from finishing the project:

- **Single-threaded `time.sleep` is not real-time.** The 50 Hz control loop in `imu_pd.py` jitters by ~5 ms under Python GIL contention. A future version should either use `pigpio.wave_chain` to offload timing or move the inner control to C++ with a proper RT priority. For demonstrations the jitter is invisible; for fine motion it isn't.
- **Yaw drift correction.** The gyro bias is calibrated once at startup. Over a long session it drifts; periodic re-calibration (or fusion with an accelerometer-based tilt estimate, or magnetometer-based heading) would extend the usable session length.
- **Encoder-based velocity feedback.** The encoder class is wired up and tested, but the PD controller in this project uses gyro rate, not wheel velocity. Closing a second loop on encoder ω would let the robot reject slope/grip disturbances that pure yaw control cannot.

---

## Tech stack

**Hardware:** Rover 5 tracked chassis, Raspberry Pi 4, L298N H-bridge driver, XL4015E1 buck converter, 11.1 V Li-Po battery, AltIMU-10 v5 (LSM6DS33 + LIS3MDL + LPS25H), 5 V → 3.3 V logic level shifter.

**Software:** C++17 (pigpio, `std::atomic`, `std::thread`), Python 3 (Flask, pigpio, smbus, threading), nipplejs (browser joystick), I2C.

---

## Authors

Beibars Ybraiakhyn, Alim Daniyarov — CSCI502/702 Hardware/Software Co-Design, Spring 2026, Nazarbayev University.

## License

MIT — see [LICENSE](LICENSE).
