// Host-side mock of rmw_microros/rmw_microros.h.
//
// ServoMotor::infoCallback stamps JointState messages with
// rmw_uros_epoch_nanos(); the mock returns a test-controlled value. The
// default is a SYNCHRONIZED epoch: the firmware now refuses to publish
// sensor/info messages while the epoch is unsynced (<= 0), so tests that
// expect a publish rely on the default (or set a positive value), and
// tests for the unsynced path set it to 0 explicitly. This header must
// never be added to the ESP32 firmware include path; it exists solely for
// `pio test -e native`.
#ifndef MOCK_RMW_MICRO_ROS_H
#define MOCK_RMW_MICRO_ROS_H

#include <stdint.h>

namespace mock_rmw
{
    inline int64_t &epochNanos()
    {
        static int64_t nanos = 1700000000000000000LL;
        return nanos;
    }

    inline void reset()
    {
        epochNanos() = 1700000000000000000LL;
    }
} // namespace mock_rmw

static inline int64_t rmw_uros_epoch_nanos(void)
{
    return mock_rmw::epochNanos();
}

#endif // MOCK_RMW_MICRO_ROS_H