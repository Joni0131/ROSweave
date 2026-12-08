// Host-side mock of the generated sensor_msgs/msg/joint_state.h (plus the
// std_msgs/Header and builtin_interfaces/Time types it nests).
//
// ServoMotor publishes sensor_msgs/JointState on its info topic. The mock
// mirrors the real struct layouts and the JointState__init/__fini semantics
// the GeneralTopic message callbacks rely on (init zeroes, fini releases the
// allocated sequences and frame_id). This header must never be added to the
// ESP32 firmware include path; it exists solely for `pio test -e native`.
#ifndef MOCK_SENSOR_MSGS_MSG_JOINT_STATE_H
#define MOCK_SENSOR_MSGS_MSG_JOINT_STATE_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_runtime_c/primitives_sequence.h"
#include "rosidl_runtime_c/primitives_sequence_functions.h"
#include "rosidl_runtime_c/string.h"
#include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct builtin_interfaces__msg__Time
    {
        int32_t sec;
        uint32_t nanosec;
    } builtin_interfaces__msg__Time;

    typedef struct std_msgs__msg__Header
    {
        builtin_interfaces__msg__Time stamp;
        rosidl_runtime_c__String frame_id;
    } std_msgs__msg__Header;

    typedef struct sensor_msgs__msg__JointState
    {
        std_msgs__msg__Header header;
        rosidl_runtime_c__String__Sequence name;
        rosidl_runtime_c__double__Sequence position;
        rosidl_runtime_c__double__Sequence velocity;
        rosidl_runtime_c__double__Sequence effort;
    } sensor_msgs__msg__JointState;

    static inline void sensor_msgs__msg__JointState__init(sensor_msgs__msg__JointState *msg)
    {
        if (msg == NULL)
        {
            return;
        }
        // The real generated init() zeroes every field; the GeneralTopic
        // buffer is calloc'd, so zeroing is equivalent.
        memset(msg, 0, sizeof(*msg));
    }

    static inline void sensor_msgs__msg__JointState__fini(sensor_msgs__msg__JointState *msg)
    {
        if (msg == NULL)
        {
            return;
        }
        rosidl_runtime_c__String__fini(&msg->header.frame_id);
        rosidl_runtime_c__String__Sequence__fini(&msg->name);
        rosidl_runtime_c__double__Sequence__fini(&msg->position);
        rosidl_runtime_c__double__Sequence__fini(&msg->velocity);
        rosidl_runtime_c__double__Sequence__fini(&msg->effort);
    }

    static inline const rosidl_message_type_support_t *
    rosidl_typesupport_c__get_message_type_support_handle__sensor_msgs__msg__JointState(void)
    {
        static const rosidl_message_type_support_t handle = {NULL, NULL};
        return &handle;
    }

#ifdef __cplusplus
}
#endif

#endif // MOCK_SENSOR_MSGS_MSG_JOINT_STATE_H