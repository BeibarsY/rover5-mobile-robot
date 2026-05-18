// encoder.cpp
// Thread-safe quadrature encoder reader using pigpio alert callbacks
// and a 4-state lookup table (x4 decoding -> 1332 counts per revolution
// for the Rover 5 motor).
//
// Compile:  g++ encoder.cpp -o encoder_test -lpigpio -lpthread
// Run:      sudo ./encoder_test
//
// IMPORTANT: Rover 5 encoders run on 5 V. Raspberry Pi GPIO is 3.3 V
// only; a logic level shifter must sit between the encoder outputs
// (channels A and B) and the Pi GPIO pins, or the Pi will be damaged.

#include <pigpio.h>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <thread>

class QuadratureEncoder {
public:
    // gpioA / gpioB : Pi GPIO pins receiving the shifted A/B encoder channels.
    // cpr           : counts per revolution after x4 decoding (Rover 5 ~= 1332).
    // glitchUs      : pigpio glitch filter window in microseconds.
    QuadratureEncoder(int gpioA, int gpioB, double cpr = 1332.0, unsigned glitchUs = 50)
        : gpioA_(gpioA), gpioB_(gpioB), cpr_(cpr), glitchUs_(glitchUs) {}

    void init() {
        gpioSetMode(gpioA_, PI_INPUT);
        gpioSetMode(gpioB_, PI_INPUT);
        gpioSetPullUpDown(gpioA_, PI_PUD_UP);
        gpioSetPullUpDown(gpioB_, PI_PUD_UP);

        // Glitch filter rejects pulses shorter than glitchUs_ microseconds,
        // which removes the worst contact bounce / EMI spikes without
        // missing real edges from a sensibly geared motor.
        gpioGlitchFilter(gpioA_, glitchUs_);
        gpioGlitchFilter(gpioB_, glitchUs_);

        // Seed lastState_ with the current AB so the first edge decodes correctly.
        int a = gpioRead(gpioA_);
        int b = gpioRead(gpioB_);
        lastState_.store((a << 1) | b);

        // pigpio fires this callback on each rising or falling edge of A or B.
        gpioSetAlertFuncEx(gpioA_, &QuadratureEncoder::callback, this);
        gpioSetAlertFuncEx(gpioB_, &QuadratureEncoder::callback, this);

        lastVelTime_.store(gpioTick());
        lastVelCount_.store(count_.load());
    }

    void shutdown() {
        gpioSetAlertFunc(gpioA_, nullptr);
        gpioSetAlertFunc(gpioB_, nullptr);
        gpioGlitchFilter(gpioA_, 0);
        gpioGlitchFilter(gpioB_, 0);
    }

    // Current encoder count (signed). Safe to call from any thread.
    int32_t count() const {
        return count_.load();
    }

    // Angular velocity in rad/s, averaged over the interval since the
    // previous call. Safe to call from any thread.
    double omega() {
        uint32_t now = gpioTick();
        int32_t cNow = count_.load();
        uint32_t prev = lastVelTime_.load();
        int32_t cPrev = lastVelCount_.load();

        uint32_t dtUs = now - prev;
        if (dtUs == 0) dtUs = 1;
        int32_t dc = cNow - cPrev;

        lastVelTime_.store(now);
        lastVelCount_.store(cNow);

        double dt = static_cast<double>(dtUs) * 1e-6;
        double revPerSec = (static_cast<double>(dc) / cpr_) / dt;
        return revPerSec * 2.0 * 3.141592653589793;
    }

private:
    // pigpio alert callback. The `user` pointer was set via gpioSetAlertFuncEx.
    static void callback(int gpio, int level, uint32_t tick, void* user) {
        (void)gpio;
        (void)tick;
        if (level == PI_TIMEOUT) return;
        static_cast<QuadratureEncoder*>(user)->onEdge();
    }

    // Decode one edge using a 16-entry lookup table indexed by (prev<<2 | next),
    // where prev and next are 2-bit AB states. Invalid transitions return 0.
    // This is the standard x4 quadrature decoding scheme.
    void onEdge() {
        int a = gpioRead(gpioA_);
        int b = gpioRead(gpioB_);
        int next = (a << 1) | b;
        int prev = lastState_.exchange(next);
        int idx = (prev << 2) | next;

        static const int8_t delta[16] = {
            //  next: 00  01  10  11
                   0,  1, -1,  0,   // prev 00
                  -1,  0,  0,  1,   // prev 01
                   1,  0,  0, -1,   // prev 10
                   0, -1,  1,  0    // prev 11
        };
        int8_t d = delta[idx & 0x0F];
        if (d != 0) count_.fetch_add(d);
    }

    int gpioA_;
    int gpioB_;
    double cpr_;
    unsigned glitchUs_;

    // All shared state is atomic so onEdge() (which runs in pigpio's
    // alert thread) can update it without locks, and the main loop can
    // read it concurrently.
    std::atomic<int32_t> count_{0};
    std::atomic<int> lastState_{0};
    std::atomic<uint32_t> lastVelTime_{0};
    std::atomic<int32_t> lastVelCount_{0};
};

int main() {
    if (gpioInitialise() < 0) return 1;

    QuadratureEncoder encoder(17, 25, 1332.0, 50);
    encoder.init();

    while (true) {
        std::cout << "count=" << encoder.count()
                  << " omega=" << encoder.omega() << " rad/s\n";
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    encoder.shutdown();
    gpioTerminate();
    return 0;
}
