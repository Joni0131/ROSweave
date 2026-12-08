// Host-side mock of rcl/rcl.h.
//
// Only the types and functions the firmware headers under test reference
// are provided. The opaque entity types are minimal complete structs so
// std::vector<rcl_publisher_t> et al. compile; rcl_publish() records every
// publish so the native tests can assert on published messages. This header
// must never be added to the ESP32 firmware include path; it exists solely
// for `pio test -e native`.
#ifndef MOCK_RCL_RCL_H
#define MOCK_RCL_RCL_H

#include <stdint.h>
#include <vector>

typedef enum rcl_ret_t
{
    RCL_RET_OK = 0,
    RCL_RET_ERROR = -1
} rcl_ret_t;

typedef struct rcl_publisher_s
{
    int id;
} rcl_publisher_t;

typedef struct rcl_timer_s
{
    int id;
} rcl_timer_t;

typedef struct rcl_subscription_s
{
    int id;
} rcl_subscription_t;

typedef struct rcl_service_s
{
    int id;
} rcl_service_t;

typedef struct rcl_node_s
{
    int id;
} rcl_node_t;

typedef struct rcl_allocator_s
{
    int id;
} rcl_allocator_t;

namespace mock_rcl
{
    // (publisher, message) pairs recorded by the mock rcl_publish().
    inline std::vector<std::pair<const rcl_publisher_t *, const void *>> &publishes()
    {
        static std::vector<std::pair<const rcl_publisher_t *, const void *>> records;
        return records;
    }

    inline void reset()
    {
        publishes().clear();
    }
} // namespace mock_rcl

static inline rcl_ret_t rcl_publish(const rcl_publisher_t *publisher, const void *raw_msg, void *allocation)
{
    (void)allocation;
    mock_rcl::publishes().push_back(std::make_pair(publisher, raw_msg));
    return RCL_RET_OK;
}

#endif // MOCK_RCL_RCL_H