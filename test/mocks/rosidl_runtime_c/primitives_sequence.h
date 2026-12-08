// Host-side mock of rosidl_runtime_c/primitives_sequence.h.
//
// Mirrors the real generated sequence structs (data/size/capacity) for the
// primitive types the firmware messages use. Static inline implementations
// live in primitives_sequence_functions.h. This header must never be added
// to the ESP32 firmware include path; it exists solely for
// `pio test -e native`.
#ifndef MOCK_ROSIDL_RUNTIME_C_PRIMITIVES_SEQUENCE_H
#define MOCK_ROSIDL_RUNTIME_C_PRIMITIVES_SEQUENCE_H

#include <stddef.h>
#include <stdint.h>

#define MOCK_PRIMITIVE_SEQUENCE(STRUCT_NAME, TYPE_NAME)                                        \
    typedef struct rosidl_runtime_c__ ## STRUCT_NAME ## __Sequence                             \
    {                                                                                          \
        TYPE_NAME *data;                                                                       \
        size_t size;                                                                           \
        size_t capacity;                                                                       \
    } rosidl_runtime_c__ ## STRUCT_NAME ## __Sequence;

MOCK_PRIMITIVE_SEQUENCE(double, double)
MOCK_PRIMITIVE_SEQUENCE(float, float)
MOCK_PRIMITIVE_SEQUENCE(int32, int32_t)
MOCK_PRIMITIVE_SEQUENCE(uint32, uint32_t)
MOCK_PRIMITIVE_SEQUENCE(int64, int64_t)
MOCK_PRIMITIVE_SEQUENCE(uint8, uint8_t)

#endif // MOCK_ROSIDL_RUNTIME_C_PRIMITIVES_SEQUENCE_H