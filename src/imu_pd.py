"""
imu_pd.py
IMU-based yaw PD controller for the Rover 5.

The AltIMU-10 v5 (LSM6DS33) is read over I2C at ~100 Hz. The gyroscope
Z-axis rate (deg/s) is integrated to estimate yaw (deg). A second thread
runs a PD controller at ~50 Hz that drives the two motors in opposite
directions to rotate the robot in place toward a user-entered target yaw.

Control law (clamped):
    u = Kp * err - Kd * yaw_rate
    err   = wrapped (target - yaw) into [-180, 180]
    left motor   <-  +u
    right motor  <-  -u

Run:    sudo i2cdetect -y 1            # confirm IMU appears at 0x6B
        sudo python3 imu_pd.py         # then enter targets: 90, 0, -90, q
"""

import pigpio
import smbus
import threading
import time

# Motor pin assignments (same as motor_test.cpp).
IN1, IN2, ENA = 22, 23, 12
IN3, IN4, ENB = 25, 24, 13

# LSM6DS33 (gyro+accel inside the AltIMU-10 v5).
LSM_ADDR = 0x6B
CTRL2_G = 0x11   # Gyro control register: enables sampling + scale.
OUTX_L_G = 0x22  # Gyro X output low byte (Y and Z follow).

pi = pigpio.pi()
if not pi.connected:
    exit(1)

for pin in (IN1, IN2, IN3, IN4):
    pi.set_mode(pin, pigpio.OUTPUT)
    pi.write(pin, 0)

for en in (ENA, ENB):
    pi.set_mode(en, pigpio.OUTPUT)
    pi.set_PWM_frequency(en, 1000)
    pi.set_PWM_range(en, 255)
    pi.set_PWM_dutycycle(en, 0)


def drive(en, in1, in2, speed):
    speed = max(-100, min(100, int(speed)))
    pi.write(in1, 1 if speed > 0 else 0)
    pi.write(in2, 1 if speed < 0 else 0)
    pi.set_PWM_dutycycle(en, abs(speed) * 255 // 100)


def stop_all():
    drive(ENA, IN1, IN2, 0)
    drive(ENB, IN3, IN4, 0)


# Configure gyro: CTRL2_G = 0x54 => 416 Hz ODR, 500 dps full scale.
bus = smbus.SMBus(1)
bus.write_byte_data(LSM_ADDR, CTRL2_G, 0x54)
time.sleep(0.1)

# At 500 dps full scale the sensitivity is 17.5 mdps / LSB = 0.0175 deg/s/LSB.
GYRO_SENS = 0.0175

# Calibrate gyro Z bias: average 500 samples while robot is stationary.
# This bias is later subtracted from every reading so a still robot
# integrates to (close to) zero yaw drift.
gyro_bias = 0.0
samples = 500
total = 0.0
for _ in range(samples):
    data = bus.read_i2c_block_data(LSM_ADDR, OUTX_L_G, 6)
    raw = (data[5] << 8) | data[4]
    if raw >= 0x8000:
        raw -= 0x10000  # convert from unsigned to signed 16-bit
    total += raw * GYRO_SENS
    time.sleep(0.002)
gyro_bias = total / samples

# Shared state between the IMU thread and the control thread.
running = True
yaw_deg = 0.0
yaw_rate = 0.0
target_deg = 0.0
lock = threading.Lock()


def read_gyro_z():
    """Read a single bias-corrected gyro Z rate (deg/s)."""
    data = bus.read_i2c_block_data(LSM_ADDR, OUTX_L_G, 6)
    raw = (data[5] << 8) | data[4]
    if raw >= 0x8000:
        raw -= 0x10000
    return raw * GYRO_SENS - gyro_bias


def imu_thread():
    """~100 Hz loop: read gyro Z rate and integrate to yaw."""
    global yaw_deg, yaw_rate
    last_t = time.time()
    while running:
        now = time.time()
        dt = now - last_t
        last_t = now
        gz = read_gyro_z()
        with lock:
            yaw_rate = gz
            yaw_deg += gz * dt
        time.sleep(0.01)


def control_thread():
    """~50 Hz PD loop driving the motors in opposite directions."""
    Kp = 2.5
    Kd = 0.15
    eps_deg = 2.0     # dead-band: stop once within +/- 2 deg
    pwm_min = 25      # below this the motors stall; bump up
    pwm_max = 60      # cap to keep rotations slow and stable

    while running:
        with lock:
            yaw = yaw_deg
            rate = yaw_rate
            tgt = target_deg

        # Wrap heading error into [-180, 180] so we always turn the short way.
        err = tgt - yaw
        while err > 180:
            err -= 360
        while err < -180:
            err += 360

        if abs(err) < eps_deg:
            stop_all()
        else:
            u = Kp * err - Kd * rate
            # Clamp |u| to [pwm_min, pwm_max] while preserving sign.
            if u > pwm_max:
                u = pwm_max
            if u < -pwm_max:
                u = -pwm_max
            if 0 < u < pwm_min:
                u = pwm_min
            if -pwm_min < u < 0:
                u = -pwm_min
            drive(ENA, IN1, IN2, u)
            drive(ENB, IN3, IN4, -u)  # opposite direction -> rotation in place

        time.sleep(0.02)

    stop_all()


threading.Thread(target=imu_thread, daemon=True).start()
threading.Thread(target=control_thread, daemon=True).start()

try:
    while True:
        cmd = input("target> ").strip()
        if cmd in ("q", "quit", "exit"):
            break
        try:
            deg = float(cmd)
            with lock:
                target_deg = deg
            print(f"Moving to {deg} deg. Current yaw = {yaw_deg:.1f}")
        except ValueError:
            print("Type a number")
except KeyboardInterrupt:
    pass

running = False
time.sleep(0.3)
stop_all()
pi.stop()
