// Host-side mock of rosidl_runtime_c/primitives_sequence_functions.h.
//
// ServoMotor::initTopics uses double__Sequence__init for the JointState
// position/velocity arrays. The mock implements the real semantics with
// calloc/free. This header must never be added to the ESP32 firmware
// include path; it exists solely for `pio test -e native`.
#ifndef MOCK_ROSIDL_RUNTIME_C_PRIMITIVES_SEQUENCE_FUNCTIONS_H
#define MOCK_ROSIDL_RUNTIME_C_PRIMITIVES_SEQUENCE_FUNCTIONS_H

#include <stdlib.h>

#include "rosidl_runtime_c/primitives_sequence.h"

#ifdef __cplusplus
extern "C"
{
#endif

    static inline bool rosidl_runtime_c__double__Sequence__init(rosidl_runtime_c__double__Sequence *sequence, size_t size)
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
            sequence->data = (double *)calloc(size, sizeof(*sequence->data));
            if (sequence->data == NULL)
            {
                return false;
            }
            sequence->capacity = size;
            sequence->size = size;
        }
        return true;
    }

    static inline void rosidl_runtime_c__double__Sequence__fini(rosidl_runtime_c__double__Sequence *sequence)
    {
        if (sequence == NULL)
        {
            return;
        }
        free(sequence->data);
        sequence->data = NULL;
        sequence->size = 0;
        sequence->capacity = 0;
    }

#ifdef __cplusplus
}
#endif

#endif // MOCK_ROSIDL_RUNTIME_C_PRIMITIVES_SEQUENCE_FUNCTIONS_H