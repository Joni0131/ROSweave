// Host-side mock of the ESP32 Arduino API surface used by lib/Motor.
//
// The units under test (Motor, ServoMotor) only use Serial logging,
// pinMode()/digitalWrite() and a handful of constants. The mock records
// every call so the native tests can assert on them. This header must
// never be added to the ESP32 firmware include path; it exists solely for
// `pio test -e native` (see platformio.ini [env:native] and test/README).
#ifndef MOCK_ARDUINO_H
#define MOCK_ARDUINO_H

#include <cstdarg>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#define PI 3.14159265358979323846264338327950288

#define INPUT 0x00
#define OUTPUT 0x01
#define INPUT_PULLUP 0x02
#define LOW 0x00
#define HIGH 0x01

namespace mock_arduino
{
    // (pin, mode) pairs in call order.
    inline std::vector<std::pair<int, int>> &pinModeCalls()
    {
        static std::vector<std::pair<int, int>> calls;
        return calls;
    }

    // (pin, value) pairs in call order.
    inline std::vector<std::pair<int, int>> &digitalWriteCalls()
    {
        static std::vector<std::pair<int, int>> calls;
        return calls;
    }

    // Every Serial.println()/Serial.printf() line, in order.
    inline std::vector<std::string> &serialLines()
    {
        static std::vector<std::string> lines;
        return lines;
    }

    // Fake wall-clock milliseconds. Tests advance it explicitly (see
    // advanceMs()) so time-dependent firmware logic (e.g. the ServoMotor
    // drive watchdog) can be tested without real waiting.
    inline uint32_t &clockMs()
    {
        static uint32_t ms = 0;
        return ms;
    }

    inline void advanceMs(uint32_t delta)
    {
        clockMs() += delta;
    }

    inline void reset()
    {
        pinModeCalls().clear();
        digitalWriteCalls().clear();
        serialLines().clear();
        clockMs() = 0;
    }
} // namespace mock_arduino

inline void pinMode(int pin, int mode)
{
    mock_arduino::pinModeCalls().push_back(std::make_pair(pin, mode));
}

inline void digitalWrite(int pin, int value)
{
    mock_arduino::digitalWriteCalls().push_back(std::make_pair(pin, value));
}

// Fake-clock Arduino time API: millis()/micros() read the mock clock, and
// delay() advances it (tests never block on real time).
inline unsigned long millis()
{
    return mock_arduino::clockMs();
}

inline unsigned long micros()
{
    return (unsigned long)mock_arduino::clockMs() * 1000UL;
}

inline void delay(unsigned long ms)
{
    mock_arduino::clockMs() += (uint32_t)ms;
}

class MockSerial
{
public:
    void println(const char *line)
    {
        mock_arduino::serialLines().push_back(line);
    }

    void printf(const char *fmt, ...)
    {
        char buf[512];
        va_list args;
        va_start(args, fmt);
        vsnprintf(buf, sizeof(buf), fmt, args);
        va_end(args);
        mock_arduino::serialLines().push_back(buf);
    }
};

inline MockSerial Serial;

// ESP32 Arduino log macros (esp32-hal-log.h), routed into the mock Serial.
#define log_e(...) ::Serial.printf(__VA_ARGS__)
#define log_w(...) ::Serial.printf(__VA_ARGS__)
#define log_i(...) ::Serial.printf(__VA_ARGS__)
#define log_d(...) ::Serial.printf(__VA_ARGS__)

#endif // MOCK_ARDUINO_H