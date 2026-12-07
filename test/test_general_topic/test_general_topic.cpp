// Native unit tests for GeneralTopic (lib/CoreComponents/src/GeneralTopic.cpp).
//
// Why this test includes the implementation file directly:
//   The firmware target cannot be unit-tested as-is because every class is
//   entangled with the ESP32/Arduino/micro-ROS stack. Per the project
//   constraint the source is NOT modified; instead the host test compiles the
//   real implementation file against the mock headers in test/mocks. This keeps
//   the test honest (it exercises the shipped code) without a source refactor.
//   See test/README for the full rationale.
//
// GeneralTopic is the one foundational unit that is cleanly isolatable: it only
// manages raw memory (malloc/calloc/free) and copies, and the rosidl type
// handles it stores are opaque. These tests pin down its memory semantics,
// which every publisher/subscriber/service relies on.

#include <unity.h>

#include <cstring>

// Compile the real unit under test into this translation unit.
#include "../../lib/CoreComponents/src/GeneralTopic.cpp"

// --- test helpers ---------------------------------------------------------

namespace
{
    int g_msg_init_calls = 0;
    int g_msg_fini_calls = 0;

    void counting_msg_init(void *msg)
    {
        (void)msg;
        g_msg_init_calls++;
    }

    void counting_msg_fini(void *msg)
    {
        (void)msg;
        g_msg_fini_calls++;
    }

    void reset_call_counts()
    {
        g_msg_init_calls = 0;
        g_msg_fini_calls = 0;
    }

    rosidl_message_type_support_t make_msg_type_support()
    {
        rosidl_message_type_support_t ts = {};
        return ts;
    }

    rosidl_service_type_support_t make_srv_type_support()
    {
        rosidl_service_type_support_t ts = {};
        return ts;
    }
} // namespace

// --- tests ----------------------------------------------------------------

// A message topic must copy the name, null-terminate it, report the timeout,
// identify itself as a non-service, start with id == -1, and own a message
// buffer.
void test_message_topic_stores_metadata(void)
{
    char name[] = "front_left_target";
    GeneralTopic topic(name, sizeof(name), sizeof(double), 1500, make_msg_type_support());

    TEST_ASSERT_EQUAL_STRING("front_left_target", topic.getName());
    TEST_ASSERT_FALSE(topic.isService());
    TEST_ASSERT_EQUAL_INT(1500, topic.getTimeout());
    TEST_ASSERT_EQUAL_INT(-1, topic.getID());
    TEST_ASSERT_NOT_NULL(topic.getMsg());
}

// The name buffer must be truncated (not overflowed) when name_size is smaller
// than the source string, and must always be null-terminated. This guards the
// strncpy(..., name_size - 1) boundary in the constructor.
void test_message_topic_name_is_truncated_and_terminated(void)
{
    char long_name[] = "a_very_long_topic_name_that_does_not_fit";
    // Allocate only enough room for 8 characters including the terminator.
    GeneralTopic topic(long_name, 8, sizeof(double), 100, make_msg_type_support());

    // Exactly 7 characters fit, the 8th byte is the terminator.
    TEST_ASSERT_EQUAL_STRING_LEN("a_very_", topic.getName(), 7);
    TEST_ASSERT_EQUAL_CHAR('\0', topic.getName()[7]);
}

// msg_init must run exactly once at construction and msg_fini exactly once at
// destruction for a message topic.
void test_message_topic_runs_init_and_fini_callbacks(void)
{
    reset_call_counts();
    char name[] = "cb_topic";
    {
        GeneralTopic topic(name, sizeof(name), sizeof(double), 100, make_msg_type_support(),
                           counting_msg_init, counting_msg_fini);
        TEST_ASSERT_EQUAL_INT(1, g_msg_init_calls);
        TEST_ASSERT_EQUAL_INT(0, g_msg_fini_calls);
    }
    TEST_ASSERT_EQUAL_INT(1, g_msg_init_calls);
    TEST_ASSERT_EQUAL_INT(1, g_msg_fini_calls);
}

// The message buffer is calloc'd, so every byte must be zero before any
// component writes to it. This is what prevents an uninitialised frame_id from
// being published as garbage (see the comment in GeneralTopic.cpp).
void test_message_topic_msg_buffer_is_zeroed(void)
{
    char name[] = "zeroed";
    const size_t msg_size = 64;
    GeneralTopic topic(name, sizeof(name), msg_size, 100, make_msg_type_support());

    unsigned char *bytes = static_cast<unsigned char *>(topic.getMsg());
    TEST_ASSERT_NOT_NULL(bytes);
    for (size_t i = 0; i < msg_size; i++)
    {
        TEST_ASSERT_EQUAL_UINT8(0, bytes[i]);
    }
}

// setID/getID must round-trip.
void test_set_id_roundtrip(void)
{
    char name[] = "id_topic";
    GeneralTopic topic(name, sizeof(name), sizeof(double), 100, make_msg_type_support());
    TEST_ASSERT_EQUAL_INT(-1, topic.getID());
    topic.setID(42);
    TEST_ASSERT_EQUAL_INT(42, topic.getID());
}

// A service topic must identify itself as a service and own separately
// allocated request/response buffers.
void test_service_topic_allocates_request_and_response(void)
{
    char name[] = "compute_service";
    {
        GeneralTopic topic(name, sizeof(name), sizeof(int), sizeof(int), 250, make_srv_type_support());
        TEST_ASSERT_TRUE(topic.isService());
        TEST_ASSERT_EQUAL_INT(250, topic.getTimeout());

        srv_msg *svc = topic.getService();
        TEST_ASSERT_NOT_NULL(svc);
        TEST_ASSERT_NOT_NULL(svc->request);
        TEST_ASSERT_NOT_NULL(svc->response);

        // Request/response buffers are calloc'd too.
        unsigned char *req = static_cast<unsigned char *>(svc->request);
        unsigned char *res = static_cast<unsigned char *>(svc->response);
        TEST_ASSERT_EQUAL_UINT8(0, req[0]);
        TEST_ASSERT_EQUAL_UINT8(0, res[0]);
    }
}

// A message topic must NOT allocate service request/response buffers; the
// service member stays zeroed and isService() is false.
void test_message_topic_has_no_service_buffers(void)
{
    char name[] = "not_service";
    GeneralTopic topic(name, sizeof(name), sizeof(double), 100, make_msg_type_support());
    TEST_ASSERT_FALSE(topic.isService());
    srv_msg *svc = topic.getService();
    TEST_ASSERT_NULL(svc->request);
    TEST_ASSERT_NULL(svc->response);
}

// --- runner ---------------------------------------------------------------

int main(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_message_topic_stores_metadata);
    RUN_TEST(test_message_topic_name_is_truncated_and_terminated);
    RUN_TEST(test_message_topic_runs_init_and_fini_callbacks);
    RUN_TEST(test_message_topic_msg_buffer_is_zeroed);
    RUN_TEST(test_set_id_roundtrip);
    RUN_TEST(test_service_topic_allocates_request_and_response);
    RUN_TEST(test_message_topic_has_no_service_buffers);
    return UNITY_END();
}