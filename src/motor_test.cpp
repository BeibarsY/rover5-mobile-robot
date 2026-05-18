// motor_test.cpp
// PWM motor control for Rover 5 chassis via L298N H-bridge driver.
// Compile:  g++ motor_test.cpp -o motor_test -lpigpio -lpthread
// Run:      sudo killall pigpiod 2>/dev/null ; sleep 2 ; sudo ./motor_test
//
// Demonstrates bidirectional motor control at multiple speeds:
//   Forward 30% -> Forward 60% -> Stop -> Reverse 30% -> Stop

#include <pigpio.h>
#include <iostream>
#include <thread>
#include <chrono>

// Motor A on L298N: ENA = PWM, IN1/IN2 = direction
// Motor B on L298N: ENB = PWM, IN3/IN4 = direction
const int IN1 = 22, IN2 = 23, ENA = 12;
const int IN3 = 25, IN4 = 24, ENB = 13;

// Configure a single motor channel: set GPIO modes, PWM frequency to 1 kHz,
// PWM range to 0-255, and idle the motor.
void setupMotor(int en, int in1, int in2) {
    gpioSetMode(en, PI_OUTPUT);
    gpioSetMode(in1, PI_OUTPUT);
    gpioSetMode(in2, PI_OUTPUT);
    gpioSetPWMfrequency(en, 1000);
    gpioSetPWMrange(en, 255);
    gpioPWM(en, 0);
    gpioWrite(in1, 0);
    gpioWrite(in2, 0);
}

// Drive a motor at signed speed in [-100, +100].
//   Positive speed -> forward (IN1=1, IN2=0)
//   Negative speed -> reverse (IN1=0, IN2=1)
//   Zero speed     -> coast   (both IN pins 0, PWM 0)
void drive(int en, int in1, int in2, int speed) {
    if (speed > 100) speed = 100;
    if (speed < -100) speed = -100;
    int pwm = (speed >= 0 ? speed : -speed) * 255 / 100;
    gpioWrite(in1, speed > 0 ? 1 : 0);
    gpioWrite(in2, speed < 0 ? 1 : 0);
    gpioPWM(en, pwm);
}

int main() {
    if (gpioInitialise() < 0) {
        std::cerr << "pigpio init failed\n";
        return 1;
    }

    setupMotor(ENA, IN1, IN2);
    setupMotor(ENB, IN3, IN4);

    using namespace std::chrono_literals;

    std::cout << "Forward 30%\n";
    drive(ENA, IN1, IN2, 30);
    drive(ENB, IN3, IN4, 30);
    std::this_thread::sleep_for(2s);

    std::cout << "Forward 60%\n";
    drive(ENA, IN1, IN2, 60);
    drive(ENB, IN3, IN4, 60);
    std::this_thread::sleep_for(2s);

    std::cout << "Stop\n";
    drive(ENA, IN1, IN2, 0);
    drive(ENB, IN3, IN4, 0);
    std::this_thread::sleep_for(1s);

    std::cout << "Reverse 30%\n";
    drive(ENA, IN1, IN2, -30);
    drive(ENB, IN3, IN4, -30);
    std::this_thread::sleep_for(2s);

    std::cout << "Stop\n";
    drive(ENA, IN1, IN2, 0);
    drive(ENB, IN3, IN4, 0);

    gpioTerminate();
    return 0;
}
