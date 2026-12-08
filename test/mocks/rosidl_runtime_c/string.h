// Host-side mock of rosidl_runtime_c/string.h.
//
// Mirrors the real rosidl_runtime_c__String layout and the String__Sequence
// type it generates via ROSIDL_RUNTIME_C__PRIMITIVE_SEQUENCE. This header
// must never be added to the ESP32 firmware include path; it exists solely
// for `pio test -e native`.
#ifndef MOCK_ROSIDL_RUNTIME_C_STRING_H
#define MOCK_ROSIDL_RUNTIME_C_STRING_H

#include <stddef.h>

#include "rosidl_runtime_c/primitives_sequence.h"

typedef struct rosidl_runtime_c__String
{
    /// The pointer to the first character, the sequence ends with a null byte.
    char *data;
    /// The length of the string (excluding the null byte).
    size_t size;
    /// The number of allocated bytes (including the null byte).
    size_t capacity;
} rosidl_runtime_c__String;

typedef struct rosidl_runtime_c__String__Sequence
{
    rosidl_runtime_c__String *data;
    size_t size;
    size_t capacity;
} rosidl_runtime_c__String__Sequence;

#endif // MOCK_ROSIDL_RUNTIME_C_STRING_H