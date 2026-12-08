// Host-side mock of micro_ros_platformio.h.
//
// The firmware's MicroRos* headers include it for the transport setup; on
// the host there is nothing to provide, it only needs to exist. This header
// must never be added to the ESP32 firmware include path; it exists solely
// for `pio test -e native`.
#ifndef MOCK_MICRO_ROS_PLATFORMIO_H
#define MOCK_MICRO_ROS_PLATFORMIO_H

#include <functional>

#endif // MOCK_MICRO_ROS_PLATFORMIO_H