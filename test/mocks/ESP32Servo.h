// Host-side mock of the ESP32Servo library API used by lib/Motor.
//
// Only the methods ServoMotor calls are provided: setPeriodHertz(),
// attach(), detach(), write() and read(). Every write()/attach() is
// recorded globally so the native tests can assert on the commanded
// pulse widths. This header must never be added to the ESP32 firmware
// include path; it exists solely for `pio test -e native`.
#ifndef MOCK_ESP32SERVO_H
#define MOCK_ESP32SERVO_H

#include <vector>

namespace mock_esp32_servo
{
    // All write() angles, in call order across every Servo instance.
    inline std::vector<int> &writtenAngles()
    {
        static std::vector<int> angles;
        return angles;
    }

    // All attach() pins, in call order.
    inline std::vector<int> &attachedPins()
    {
        static std::vector<int> pins;
        return pins;
    }

    // Number of detach() calls.
    inline int &detachCount()
    {
        static int count = 0;
        return count;
    }

    inline void reset()
    {
        writtenAngles().clear();
        attachedPins().clear();
        detachCount() = 0;
    }
} // namespace mock_esp32_servo

class Servo
{
public:
    void setPeriodHertz(int hz)
    {
        period_hertz_ = hz;
    }

    void attach(int pin)
    {
        attached_ = true;
        pin_ = pin;
        mock_esp32_servo::attachedPins().push_back(pin);
    }

    void detach()
    {
        attached_ = false;
        mock_esp32_servo::detachCount()++;
    }

    // ESP32Servo semantics: write() sets the output angle, read() returns
    // the angle most recently written to this instance.
    void write(int angle)
    {
        last_angle_ = angle;
        mock_esp32_servo::writtenAngles().push_back(angle);
    }

    int read() const
    {
        return last_angle_;
    }

    bool attached() const
    {
        return attached_;
    }

    int getPeriodHertz() const
    {
        return period_hertz_;
    }

private:
    int pin_ = -1;
    int last_angle_ = 0;
    int period_hertz_ = 0;
    bool attached_ = false;
};

#endif // MOCK_ESP32SERVO_H