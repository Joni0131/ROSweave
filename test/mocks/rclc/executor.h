// Host-side mock of rclc/executor.h.
//
// Provides the executor handle types and the subscription/service callback
// signatures (including the ON_NEW_DATA invocation constant) that the
// firmware's MicroRosSubscribers header and ServoMotor reference. This
// header must never be added to the ESP32 firmware include path; it exists
// solely for `pio test -e native`.
#ifndef MOCK_RCLC_EXECUTOR_H
#define MOCK_RCLC_EXECUTOR_H

typedef struct rclc_executor_s
{
    int id;
} rclc_executor_t;

// Mirrors rclc/executor_handle.h: ON_NEW_DATA invokes the callback only
// when new data arrived, ALWAYS invokes it on every spin.
typedef enum rclc_executor_handle_invocation_s
{
    ON_NEW_DATA,
    ALWAYS
} rclc_executor_handle_invocation_t;

typedef void (*rclc_subscription_callback_with_context_t)(const void *, void *);

typedef void (*rclc_service_callback_with_context_t)(const void *, void *, void *);

#endif // MOCK_RCLC_EXECUTOR_H