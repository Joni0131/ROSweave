// Host-side mock of rosidl_runtime_c/service_type_support_struct.h.
//
// See message_type_support_struct.h for the rationale. The service type-support
// handle is likewise only stored and copied by the units under test, so an
// opaque placeholder is enough for host compilation.
//
// IMPORTANT: this header must never be added to the ESP32 firmware include
// path. It exists solely for `pio test -e native`.
#ifndef MOCK_ROSIDL_RUNTIME_C_SERVICE_TYPE_SUPPORT_STRUCT_H
#define MOCK_ROSIDL_RUNTIME_C_SERVICE_TYPE_SUPPORT_STRUCT_H

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct rosidl_service_type_support_t
    {
        const char *typesupport_identifier;
        const void *data;
    } rosidl_service_type_support_t;

#ifdef __cplusplus
}
#endif

#endif // MOCK_ROSIDL_RUNTIME_C_SERVICE_TYPE_SUPPORT_STRUCT_H