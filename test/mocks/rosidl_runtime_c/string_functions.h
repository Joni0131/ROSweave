// Host-side mock of rosidl_runtime_c/string_functions.h.
//
// ServoMotor::initTopics uses String__Sequence__init / String__assign to
// fill the JointState name and frame_id. The mock implements the real
// semantics with malloc/strcpy: init() zeroes `size` slots, assign()
// (re)allocates the string buffer and copies, fini() releases it. This
// header must never be added to the ESP32 firmware include path; it exists
// solely for `pio test -e native`.
#ifndef MOCK_ROSIDL_RUNTIME_C_STRING_FUNCTIONS_H
#define MOCK_ROSIDL_RUNTIME_C_STRING_FUNCTIONS_H

#include <stdlib.h>
#include <string.h>

#include "rosidl_runtime_c/string.h"

#ifdef __cplusplus
extern "C"
{
#endif

    static inline bool rosidl_runtime_c__String__init(rosidl_runtime_c__String *str)
    {
        if (str == NULL)
        {
            return false;
        }
        str->data = NULL;
        str->size = 0;
        str->capacity = 0;
        return true;
    }

    static inline bool rosidl_runtime_c__String__fini(rosidl_runtime_c__String *str)
    {
        if (str == NULL)
        {
            return false;
        }
        free(str->data);
        str->data = NULL;
        str->size = 0;
        str->capacity = 0;
        return true;
    }

    static inline bool rosidl_runtime_c__String__Sequence__init(rosidl_runtime_c__String__Sequence *sequence, size_t size)
    {
        if (sequence == NULL)
        {
            return false;
        }
        sequence->data = NULL;
        sequence->size = 0;
        sequence->capacity = 0;
        if (size > 0)
        {
            sequence->data = (rosidl_runtime_c__String *)calloc(size, sizeof(*sequence->data));
            if (sequence->data == NULL)
            {
                return false;
            }
            sequence->capacity = size;
            sequence->size = size;
        }
        return true;
    }

    static inline void rosidl_runtime_c__String__Sequence__fini(rosidl_runtime_c__String__Sequence *sequence)
    {
        if (sequence == NULL)
        {
            return;
        }
        for (size_t i = 0; i < sequence->size; i++)
        {
            rosidl_runtime_c__String__fini(&sequence->data[i]);
        }
        free(sequence->data);
        sequence->data = NULL;
        sequence->size = 0;
        sequence->capacity = 0;
    }

    static inline bool rosidl_runtime_c__String__assign(rosidl_runtime_c__String *str, const char *value)
    {
        if (str == NULL || value == NULL)
        {
            return false;
        }
        size_t len = strlen(value);
        if (str->data == NULL || str->capacity < len + 1)
        {
            char *next = (char *)realloc(str->data, len + 1);
            if (next == NULL)
            {
                return false;
            }
            str->data = next;
            str->capacity = len + 1;
        }
        memcpy(str->data, value, len + 1);
        str->size = len;
        return true;
    }

#ifdef __cplusplus
}
#endif

#endif // MOCK_ROSIDL_RUNTIME_C_STRING_FUNCTIONS_H