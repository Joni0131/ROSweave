// Host-side mock of rosidl_runtime_c/message_type_support_struct.h.
//
// The units under test (GeneralTopic and the component factories) only store
// and copy the message type-support handle; they never dereference it inside
// the code paths exercised by the native tests. An opaque placeholder with the
// same typedef name is therefore sufficient to compile the real firmware
// sources on the host without linking the micro-ROS library.
//
// IMPORTANT: this header must never be added to the ESP32 firmware include
// path. It exists solely for `pio test -e native`.
#ifndef MOCK_ROSIDL_RUNTIME_C_MESSAGE_TYPE_SUPPORT_STRUCT_H
#define MOCK_ROSIDL_RUNTIME_C_MESSAGE_TYPE_SUPPORT_STRUCT_H

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct rosidl_message_type_support_t
    {
        const char *typesupport_identifier;
        const void *data;
    } rosidl_message_type_support_t;

#ifdef __cplusplus
}
#endif

#endif // MOCK_ROSIDL_RUNTIME_C_MESSAGE_TYPE_SUPPORT_STRUCT_H