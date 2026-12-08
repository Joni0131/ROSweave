// Host-side mock of the generated std_msgs/msg/float64.h.
//
// ServoMotor subscribes to std_msgs/Float64 for joint targets. The mock
// mirrors the real struct layout and provides the type-support handle
// accessor the factory dereferences when constructing the GeneralTopic.
// This header must never be added to the ESP32 firmware include path; it
// exists solely for `pio test -e native`.
#ifndef MOCK_STD_MSGS_MSG_FLOAT64_H
#define MOCK_STD_MSGS_MSG_FLOAT64_H

#include <stddef.h>

#include "rosidl_runtime_c/message_type_support_struct.h"

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct std_msgs__msg__Float64
    {
        double data;
    } std_msgs__msg__Float64;

    static inline const rosidl_message_type_support_t *
    rosidl_typesupport_c__get_message_type_support_handle__std_msgs__msg__Float64(void)
    {
        static const rosidl_message_type_support_t handle = {NULL, NULL};
        return &handle;
    }

#ifdef __cplusplus
}
#endif

#endif // MOCK_STD_MSGS_MSG_FLOAT64_H