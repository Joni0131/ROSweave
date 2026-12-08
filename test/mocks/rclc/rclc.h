// Host-side mock of rclc/rclc.h.
//
// Provides the rclc_support_t placeholder referenced by the firmware's
// MicroRosPublishers/Subscribers/Services headers. This header must never
// be added to the ESP32 firmware include path; it exists solely for
// `pio test -e native`.
#ifndef MOCK_RCLC_RCLC_H
#define MOCK_RCLC_RCLC_H

#include <functional>

typedef struct rclc_support_s
{
    int id;
} rclc_support_t;

#endif // MOCK_RCLC_RCLC_H