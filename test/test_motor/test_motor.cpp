// Native unit tests for the Motor library (lib/Motor/src/Motor.cpp and
// lib/Motor/src/ServoMotor.cpp).
//
// Same isolation strategy as test_general_topic: the REAL implementation
// files are compiled directly against the mock headers in test/mocks, so
// the shipped code is exercised without the ESP32/Arduino/micro-ROS stack
// and the source is NOT modified. See test/README and platformio.ini
// [env:native].
//
// ServoMotor depends on two units that cannot compile on the host:
//   * the micro-ROS registries (MicroRosPublishers/MicroRosSubscribers,
//     whose real implementations need libmicroros), and
//   * the ESP32Servo/ArduinoJson/Arduino layers (mocked in test/mocks).
// The registries are replaced by test doubles defined below: they keep the
// REAL class interfaces from lib/CoreComponents/include (so the signatures
// under test stay honest) but record registrations instead of touching
// rclc. Everything else — pin configuration, topic setup, callback
// registration/rollback, the target/info callback logic and the JSON
// factory — is the shipped code.

#include <unity.h>

#include <cmath>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

// Compile the real units under test into this translation unit.
#include "../../lib/CoreComponents/src/GeneralTopic.cpp"
#include "../../lib/Motor/src/Motor.cpp"
#include "../../lib/Motor/src/ServoMotor.cpp"

// --- test doubles for the micro-ROS registries -----------------------------

namespace
{
    struct PublisherRegistration
    {
        GeneralTopic *topic;
        std::function<void(rcl_timer_t *, int64_t)> callback;
    };

    struct SubscriberRegistration
    {
        GeneralTopic *topic;
        rclc_executor_handle_invocation_t invocation;
        rclc_subscription_callback_with_context_t callback;
        void *context;
    };

    std::vector<PublisherRegistration> g_publisher_regs;
    std::vector<SubscriberRegistration> g_subscriber_regs;
    int g_publisher_register_calls = 0;
    int g_unregister_publisher_calls = 0;
    bool g_fail_subscriber_registration = false;

    void resetTestState()
    {
        g_publisher_regs.clear();
        g_subscriber_regs.clear();
        g_publisher_register_calls = 0;
        g_unregister_publisher_calls = 0;
        g_fail_subscriber_registration = false;
        mock_arduino::reset();
        mock_esp32_servo::reset();
        mock_rcl::reset();
        mock_rmw::reset();
    }
} // namespace

// Test-double definitions of the registry member functions ServoMotor
// calls. The real implementations (lib/CoreComponents/src/MicroRos*.cpp)
// are not compiled in the host test build (see platformio.ini lib_ignore).
MicroRosPublishers::MicroRosPublishers(int max_publishers, rcl_node_t *node, rclc_support_t *support, rcl_allocator_t *allocator, int spintime_ms)
    : current_publishers(0), max_publishers(max_publishers), node(node), support(support), allocator(allocator), spintime_ms(spintime_ms)
{
}

MicroRosPublishers::~MicroRosPublishers()
{
}

int MicroRosPublishers::registerPublisher(GeneralTopic *topic, std::function<void(rcl_timer_t *, int64_t)> timer_callback)
{
    g_publisher_register_calls++;
    g_publisher_regs.push_back(PublisherRegistration{topic, timer_callback});
    this->publishers.push_back(rcl_publisher_t{0});
    this->timers.push_back(rcl_timer_t{0});
    this->current_publishers++;
    const int id = (int)this->publishers.size() - 1;
    if (topic != nullptr)
    {
        topic->setID(id);
    }
    return id;
}

bool MicroRosPublishers::unregisterLastPublisher()
{
    g_unregister_publisher_calls++;
    if (!g_publisher_regs.empty())
    {
        g_publisher_regs.pop_back();
    }
    if (!this->publishers.empty())
    {
        this->publishers.pop_back();
        this->timers.pop_back();
        this->current_publishers--;
    }
    return true;
}

rcl_publisher_t *MicroRosPublishers::getPublisher(int id)
{
    if (id < 0 || (size_t)id >= this->publishers.size())
    {
        return nullptr;
    }
    return &this->publishers[(size_t)id];
}

MicroRosSubscribers::MicroRosSubscribers(int max_subscribers, rcl_node_t *node, rclc_support_t *support, rcl_allocator_t *allocator, int spintime_ms)
    : current_subscriber(0), max_subscribers(max_subscribers), node(node), support(support), allocator(allocator), spintime_ms(spintime_ms)
{
}

MicroRosSubscribers::~MicroRosSubscribers()
{
}

int MicroRosSubscribers::registerSubscriber(GeneralTopic *topic, rclc_executor_handle_invocation_t invocation, rclc_subscription_callback_with_context_t callback, void *context)
{
    if (g_fail_subscriber_registration)
    {
        return -1;
    }
    g_subscriber_regs.push_back(SubscriberRegistration{topic, invocation, callback, context});
    this->subscribers.push_back(rcl_subscription_t{0});
    this->current_subscriber++;
    return (int)this->subscribers.size() - 1;
}

// --- fixture ----------------------------------------------------------------

namespace
{
    // Owns everything one ServoMotor test needs: topic storage, the
    // registry doubles and the component under test.
    struct ServoFixture
    {
        char target_name[64] = "fixture_target";
        char info_name[64] = "fixture_info";
        MicroRosPublishers publishers{4, nullptr, nullptr, nullptr, 10};
        MicroRosSubscribers subscribers{4, nullptr, nullptr, nullptr, 10};
        GeneralTopic *target = nullptr;
        GeneralTopic *info = nullptr;
        ServoMotor *servo = nullptr;

        ~ServoFixture()
        {
            delete servo;
            delete target;
            delete info;
        }

        void createTopics()
        {
            target = new GeneralTopic(
                target_name, strlen(target_name) + 1, sizeof(std_msgs__msg__Float64), 1000,
                *rosidl_typesupport_c__get_message_type_support_handle__std_msgs__msg__Float64());
            info = new GeneralTopic(
                info_name, strlen(info_name) + 1, sizeof(sensor_msgs__msg__JointState), 1000,
                *rosidl_typesupport_c__get_message_type_support_handle__sensor_msgs__msg__JointState(),
                jointStateInit, jointStateFini);
        }

        void create(const std::vector<PinConfiguration> &pins, ServoMotorType type = SG90_180,
                    const char *joint = "fixture_joint", const char *frame = "fixture_frame",
                    double max_speed = 1.0)
        {
            createTopics();
            servo = new ServoMotor(pins, target, info, &publishers, &subscribers, nullptr,
                                   type, joint, frame, max_speed);
        }

        // Deliver a command through the registered subscription callback,
        // exercising SERVOMOTOR_targetCallbackWrapper -> targetCallback.
        void command(double value)
        {
            TEST_ASSERT_EQUAL_UINT(1, g_subscriber_regs.size());
            std_msgs__msg__Float64 msg;
            msg.data = value;
            g_subscriber_regs[0].callback(&msg, g_subscriber_regs[0].context);
        }

        // Fire the registered info timer callback once.
        void fireInfoTimer()
        {
            TEST_ASSERT_EQUAL_UINT(1, g_publisher_regs.size());
            g_publisher_regs[0].callback(nullptr, 0);
        }

        const sensor_msgs__msg__JointState *publishedJointState()
        {
            TEST_ASSERT_EQUAL_UINT(1, mock_rcl::publishes().size());
            return (const sensor_msgs__msg__JointState *)mock_rcl::publishes()[0].second;
        }
    };
} // namespace

// --- Motor base ---------------------------------------------------------------

// Every configured pin is set to its mode and driven to its initial value.
void test_motor_configures_every_pin(void)
{
    resetTestState();
    const std::vector<PinConfiguration> pins = {
        {4, OUTPUT, 0},
        {18, OUTPUT, 1},
    };
    Motor motor(pins, nullptr, nullptr, nullptr, nullptr, nullptr);

    TEST_ASSERT_EQUAL_UINT(2, mock_arduino::pinModeCalls().size());
    TEST_ASSERT_EQUAL_INT(4, mock_arduino::pinModeCalls()[0].first);
    TEST_ASSERT_EQUAL_INT(OUTPUT, mock_arduino::pinModeCalls()[0].second);
    TEST_ASSERT_EQUAL_INT(18, mock_arduino::pinModeCalls()[1].first);
    TEST_ASSERT_EQUAL_INT(OUTPUT, mock_arduino::pinModeCalls()[1].second);

    TEST_ASSERT_EQUAL_UINT(2, mock_arduino::digitalWriteCalls().size());
    TEST_ASSERT_EQUAL_INT(4, mock_arduino::digitalWriteCalls()[0].first);
    TEST_ASSERT_EQUAL_INT(0, mock_arduino::digitalWriteCalls()[0].second);
    TEST_ASSERT_EQUAL_INT(18, mock_arduino::digitalWriteCalls()[1].first);
    TEST_ASSERT_EQUAL_INT(1, mock_arduino::digitalWriteCalls()[1].second);
}

// An empty pin configuration must not touch any pin.
void test_motor_empty_pin_config_is_noop(void)
{
    resetTestState();
    const std::vector<PinConfiguration> pins;
    Motor motor(pins, nullptr, nullptr, nullptr, nullptr, nullptr);

    TEST_ASSERT_EQUAL_UINT(0, mock_arduino::pinModeCalls().size());
    TEST_ASSERT_EQUAL_UINT(0, mock_arduino::digitalWriteCalls().size());
}

// --- ServoMotor construction ---------------------------------------------------

// Without a pin the component must refuse to initialize and never attach a
// servo.
void test_servo_without_pins_is_not_initialized(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.create({});

    TEST_ASSERT_FALSE(fixture.servo->isInitialized());
    TEST_ASSERT_EQUAL_UINT(0, mock_esp32_servo::attachedPins().size());
    TEST_ASSERT_EQUAL_UINT(0, g_publisher_regs.size());
}

// A valid SG90_180 component attaches the servo at 50 Hz, initializes the
// topics (zeroed target, JointState with name/frame_id) and registers one
// publisher timer + one ON_NEW_DATA subscription for the servo.
void test_servo_180_registers_callbacks(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.create({{9, OUTPUT, 0}}, SG90_180, "steer_joint", "steer_link", 1.0);

    TEST_ASSERT_TRUE(fixture.servo->isInitialized());
    TEST_ASSERT_EQUAL_UINT(1, mock_esp32_servo::attachedPins().size());
    TEST_ASSERT_EQUAL_INT(9, mock_esp32_servo::attachedPins()[0]);

    // Target topic storage: Float64 zeroed by initTopics.
    auto *target_msg = (std_msgs__msg__Float64 *)fixture.target->getMsg();
    TEST_ASSERT_NOT_NULL(target_msg);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, (float)target_msg->data);

    // Info topic storage: JointState with the configured joint/frame.
    auto *info_msg = (sensor_msgs__msg__JointState *)fixture.info->getMsg();
    TEST_ASSERT_EQUAL_UINT(1, info_msg->name.size);
    TEST_ASSERT_EQUAL_STRING("steer_joint", info_msg->name.data[0].data);
    TEST_ASSERT_EQUAL_STRING("steer_link", info_msg->header.frame_id.data);
    TEST_ASSERT_EQUAL_UINT(1, info_msg->position.size);
    TEST_ASSERT_EQUAL_UINT(1, info_msg->velocity.size);

    // Registry: publisher timer on the info topic, subscription on the
    // target topic with the servo as context.
    TEST_ASSERT_EQUAL_UINT(1, g_publisher_regs.size());
    TEST_ASSERT_EQUAL_PTR(fixture.info, g_publisher_regs[0].topic);
    TEST_ASSERT_EQUAL_UINT(1, g_subscriber_regs.size());
    TEST_ASSERT_EQUAL_PTR(fixture.target, g_subscriber_regs[0].topic);
    TEST_ASSERT_EQUAL_INT(ON_NEW_DATA, g_subscriber_regs[0].invocation);
    TEST_ASSERT_EQUAL_PTR(fixture.servo, g_subscriber_regs[0].context);
}

// Missing topic storage must fail initialization without registering
// anything.
void test_servo_missing_topics_is_not_initialized(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.servo = new ServoMotor(
        {{9, OUTPUT, 0}}, nullptr, nullptr, &fixture.publishers, &fixture.subscribers,
        nullptr, SG90_180, "j", "f", 1.0);

    TEST_ASSERT_FALSE(fixture.servo->isInitialized());
    TEST_ASSERT_EQUAL_UINT(0, g_publisher_regs.size());
    TEST_ASSERT_EQUAL_UINT(0, g_subscriber_regs.size());
}

// If the subscriber registration fails, the publisher timer registered just
// before it must be rolled back so it can never call into a deleted servo.
void test_servo_subscriber_failure_rolls_back_publisher(void)
{
    resetTestState();
    g_fail_subscriber_registration = true;
    ServoFixture fixture;
    fixture.create({{9, OUTPUT, 0}}, SG90_180, "j", "f", 1.0);

    TEST_ASSERT_FALSE(fixture.servo->isInitialized());
    TEST_ASSERT_EQUAL_INT(1, g_publisher_register_calls);
    TEST_ASSERT_EQUAL_INT(1, g_unregister_publisher_calls);
    TEST_ASSERT_EQUAL_UINT(0, g_publisher_regs.size());
}

// When the subscriber pool is already full, registration must fail BEFORE
// any publisher is created (so no rollback is needed).
void test_servo_capacity_exhausted_never_registers_publisher(void)
{
    resetTestState();
    ServoFixture fixture;
    MicroRosSubscribers full_pool{0, nullptr, nullptr, nullptr, 10};
    fixture.createTopics();
    fixture.servo = new ServoMotor(
        {{9, OUTPUT, 0}}, fixture.target, fixture.info, &fixture.publishers, &full_pool,
        nullptr, SG90_180, "j", "f", 1.0);

    TEST_ASSERT_FALSE(fixture.servo->isInitialized());
    TEST_ASSERT_EQUAL_INT(0, g_publisher_register_calls);
    TEST_ASSERT_EQUAL_INT(0, g_unregister_publisher_calls);
    TEST_ASSERT_EQUAL_UINT(0, g_publisher_regs.size());
}

// --- ServoMotor::targetCallback (SG90_180) -------------------------------------

// Commands are radians and are written to the servo as rounded degrees.
void test_servo_180_converts_radians_to_degrees(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.create({{9, OUTPUT, 0}}, SG90_180, "j", "f", 1.0);

    fixture.command(PI / 2.0); // 90 deg
    fixture.command(1.0);      // 57.2958 deg -> 57
    fixture.command(PI);       // 180 deg, boundary inclusive

    TEST_ASSERT_EQUAL_UINT(3, mock_esp32_servo::writtenAngles().size());
    TEST_ASSERT_EQUAL_INT(90, mock_esp32_servo::writtenAngles()[0]);
    TEST_ASSERT_EQUAL_INT(57, mock_esp32_servo::writtenAngles()[1]);
    TEST_ASSERT_EQUAL_INT(180, mock_esp32_servo::writtenAngles()[2]);
}

// Commands outside [0, 180] deg are rejected: no servo write happens.
void test_servo_180_rejects_out_of_range_commands(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.create({{9, OUTPUT, 0}}, SG90_180, "j", "f", 1.0);

    fixture.command(3.2);        // 183.3 deg
    fixture.command(-0.001);     // -0.06 deg
    TEST_ASSERT_EQUAL_UINT(0, mock_esp32_servo::writtenAngles().size());

    // A valid command afterwards still works (no state was corrupted).
    fixture.command(PI / 2.0);
    TEST_ASSERT_EQUAL_UINT(1, mock_esp32_servo::writtenAngles().size());
    TEST_ASSERT_EQUAL_INT(90, mock_esp32_servo::writtenAngles()[0]);
}

// Non-finite commands (NaN/inf, e.g. from a buggy controller) are ignored.
void test_servo_180_rejects_non_finite_commands(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.create({{9, OUTPUT, 0}}, SG90_180, "j", "f", 1.0);

    fixture.command(NAN);
    fixture.command(INFINITY);
    fixture.command(-INFINITY);
    TEST_ASSERT_EQUAL_UINT(0, mock_esp32_servo::writtenAngles().size());
}

// --- ServoMotor::targetCallback (SG90_360) -------------------------------------

// Continuous-rotation commands are speeds: 0 maps to the neutral pulse
// width 90, full speed in either direction saturates at 0/180.
void test_servo_360_maps_speed_to_pulse_width(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.create({{10, OUTPUT, 0}}, SG90_360, "drive_joint", "base_link", 2.0);

    fixture.command(0.0);  // stop      -> 90
    fixture.command(2.0);  // full fwd  -> 180
    fixture.command(-2.0); // full rev  -> 0
    fixture.command(1.0);  // half fwd  -> 135
    fixture.command(-1.0); // half rev  -> 45
    fixture.command(1.5);  // 157.5 deg -> 158 (round half away from zero)

    TEST_ASSERT_EQUAL_UINT(6, mock_esp32_servo::writtenAngles().size());
    TEST_ASSERT_EQUAL_INT(90, mock_esp32_servo::writtenAngles()[0]);
    TEST_ASSERT_EQUAL_INT(180, mock_esp32_servo::writtenAngles()[1]);
    TEST_ASSERT_EQUAL_INT(0, mock_esp32_servo::writtenAngles()[2]);
    TEST_ASSERT_EQUAL_INT(135, mock_esp32_servo::writtenAngles()[3]);
    TEST_ASSERT_EQUAL_INT(45, mock_esp32_servo::writtenAngles()[4]);
    TEST_ASSERT_EQUAL_INT(158, mock_esp32_servo::writtenAngles()[5]);
}

// Speeds beyond +-maxSpeed are clamped before the pulse mapping.
void test_servo_360_clamps_speed_to_max(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.create({{10, OUTPUT, 0}}, SG90_360, "j", "f", 2.0);

    fixture.command(5.0);  // clamped to +2 -> 180
    fixture.command(-5.0); // clamped to -2 -> 0
    TEST_ASSERT_EQUAL_UINT(2, mock_esp32_servo::writtenAngles().size());
    TEST_ASSERT_EQUAL_INT(180, mock_esp32_servo::writtenAngles()[0]);
    TEST_ASSERT_EQUAL_INT(0, mock_esp32_servo::writtenAngles()[1]);
}

// A non-positive maxSpeed falls back to 1.0 rad/s.
void test_servo_360_non_positive_max_speed_falls_back(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.create({{10, OUTPUT, 0}}, SG90_360, "j", "f", 0.0);

    fixture.command(0.5); // with maxSpeed 1.0 -> 135
    TEST_ASSERT_EQUAL_UINT(1, mock_esp32_servo::writtenAngles().size());
    TEST_ASSERT_EQUAL_INT(135, mock_esp32_servo::writtenAngles()[0]);
}

// Rejected commands must not change the reported velocity either.
void test_servo_360_rejects_non_finite_without_losing_last_command(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.create({{10, OUTPUT, 0}}, SG90_360, "j", "f", 2.0);

    fixture.command(1.0); // accepted, last_command = 1.0
    fixture.command(NAN); // rejected

    fixture.fireInfoTimer();
    const sensor_msgs__msg__JointState *state = fixture.publishedJointState();
    TEST_ASSERT_EQUAL_FLOAT(1.0f, (float)state->velocity.data[0]);
}

// --- ServoMotor::infoCallback ----------------------------------------------------

// SG90_180 reports the servo angle as position in radians; velocity is 0.
// The stamp comes from rmw_uros_epoch_nanos().
void test_servo_180_info_reports_position(void)
{
    resetTestState();
    mock_rmw::epochNanos() = 1700000000123456789LL;
    ServoFixture fixture;
    fixture.create({{9, OUTPUT, 0}}, SG90_180, "steer_joint", "steer_link", 1.0);

    fixture.command(PI / 2.0); // writes 90 deg
    fixture.fireInfoTimer();

    const sensor_msgs__msg__JointState *state = fixture.publishedJointState();
    TEST_ASSERT_EQUAL_FLOAT((float)(PI / 2.0), (float)state->position.data[0]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, (float)state->velocity.data[0]);
    TEST_ASSERT_EQUAL_INT32(1700000000, state->header.stamp.sec);
    TEST_ASSERT_EQUAL_UINT32(123456789, state->header.stamp.nanosec);
    TEST_ASSERT_EQUAL_STRING("steer_joint", state->name.data[0].data);
    TEST_ASSERT_EQUAL_STRING("steer_link", state->header.frame_id.data);
}

// SG90_360 has no absolute position: position stays 0 and velocity reports
// the last commanded (clamped) speed.
void test_servo_360_info_reports_velocity(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.create({{10, OUTPUT, 0}}, SG90_360, "drive_joint", "base_link", 2.0);

    fixture.command(1.0);
    fixture.fireInfoTimer();

    const sensor_msgs__msg__JointState *state = fixture.publishedJointState();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, (float)state->position.data[0]);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, (float)state->velocity.data[0]);
}

// --- ServoMotor drive watchdog ---------------------------------------------------

// A continuous-rotation servo holds its last PWM forever, so once commands
// stop arriving for longer than command_timeout_ms the info timer must force
// the neutral 90 deg pulse and report zero velocity.
void test_servo_360_watchdog_stops_after_command_timeout(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.create({{10, OUTPUT, 0}}, SG90_360, "drive_joint", "base_link", 2.0);

    fixture.command(1.0); // t=0: writes 135, last_command = 1.0
    TEST_ASSERT_EQUAL_UINT(1, mock_esp32_servo::writtenAngles().size());

    // Still inside the 1000 ms timeout: nothing changes.
    mock_arduino::advanceMs(500);
    fixture.fireInfoTimer();
    const sensor_msgs__msg__JointState *fresh = fixture.publishedJointState();
    TEST_ASSERT_EQUAL_FLOAT(1.0f, (float)fresh->velocity.data[0]);
    TEST_ASSERT_EQUAL_UINT(1, mock_esp32_servo::writtenAngles().size());

    // Past the timeout: the watchdog stops the drive and reports 0.
    mock_arduino::advanceMs(600); // t=1100 ms > 1000 ms
    fixture.fireInfoTimer();
    // The second fire appends to the publish log; take the latest record.
    TEST_ASSERT_EQUAL_UINT(2, mock_rcl::publishes().size());
    const sensor_msgs__msg__JointState *stopped =
        (const sensor_msgs__msg__JointState *)mock_rcl::publishes().back().second;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, (float)stopped->velocity.data[0]);
    TEST_ASSERT_EQUAL_UINT(2, mock_esp32_servo::writtenAngles().size());
    TEST_ASSERT_EQUAL_INT(90, mock_esp32_servo::writtenAngles()[1]);

    // A fresh command re-arms the watchdog and drives again.
    fixture.command(0.5);
    TEST_ASSERT_EQUAL_UINT(3, mock_esp32_servo::writtenAngles().size());
    TEST_ASSERT_EQUAL_INT(113, mock_esp32_servo::writtenAngles()[2]); // 90 + 0.25*90
}

// The watchdog must never touch an SG90_180 steering servo: a position
// servo legitimately holds its commanded angle between commands, and
// forcing 90 deg would yank the wheels straight while the car rolls.
void test_servo_180_watchdog_never_touches_steering(void)
{
    resetTestState();
    ServoFixture fixture;
    fixture.create({{9, OUTPUT, 0}}, SG90_180, "steer_joint", "steer_link", 1.0);

    fixture.command(PI / 4.0); // 45 deg
    mock_arduino::advanceMs(10000); // long past any timeout
    fixture.fireInfoTimer();

    TEST_ASSERT_EQUAL_UINT(1, mock_esp32_servo::writtenAngles().size());
    TEST_ASSERT_EQUAL_INT(45, mock_esp32_servo::writtenAngles()[0]);
    const sensor_msgs__msg__JointState *state = fixture.publishedJointState();
    TEST_ASSERT_EQUAL_FLOAT((float)(PI / 4.0), (float)state->position.data[0]);
}

// An unsynced epoch (rmw_uros_epoch_nanos() <= 0) must not produce stamps
// that are billions of seconds off: infoCallback skips the publish.
void test_servo_info_skipped_when_epoch_unsynced(void)
{
    resetTestState();
    mock_rmw::epochNanos() = 0;
    ServoFixture fixture;
    fixture.create({{10, OUTPUT, 0}}, SG90_360, "drive_joint", "base_link", 2.0);

    fixture.command(1.0);
    fixture.fireInfoTimer();

    TEST_ASSERT_EQUAL_UINT(0, mock_rcl::publishes().size());
}

// --- ServoMotor::createFromJsonServo -----------------------------------------------

namespace
{
    // Build a minimal valid component config: one pin, SG90_180, 1000 ms.
    JsonObject makeComponentJson(const char *type = "SG90_180", int update_interval = 1000, int pin = 4)
    {
        JsonObject component;
        component.asObject();
        if (type != nullptr)
        {
            component["config"]["type"] = type;
        }
        component["config"]["topicUpdateInterval"] = update_interval;
        JsonObject pin_obj;
        pin_obj.asObject();
        pin_obj["number"] = pin;
        component["pins"].asArray().pushBack(pin_obj);
        return component;
    }
} // namespace

// A valid config produces an initialized servo plus <name>_target/<name>_info
// topics.
void test_factory_creates_servo_and_topics(void)
{
    resetTestState();
    JsonObject component = makeComponentJson();
    MicroRosPublishers publishers{4, nullptr, nullptr, nullptr, 10};
    MicroRosSubscribers subscribers{4, nullptr, nullptr, nullptr, 10};

    ServoMotor::ServoMotorFactoryResult result =
        ServoMotor::createFromJsonServo("Servo_1", component, &publishers, &subscribers, nullptr);

    TEST_ASSERT_NOT_NULL(result.servo);
    TEST_ASSERT_TRUE(result.servo->isInitialized());
    TEST_ASSERT_NOT_NULL(result.targetTopic);
    TEST_ASSERT_NOT_NULL(result.infoTopic);
    TEST_ASSERT_EQUAL_STRING("Servo_1_target", result.targetTopic->getName());
    TEST_ASSERT_EQUAL_STRING("Servo_1_info", result.infoTopic->getName());
    TEST_ASSERT_EQUAL_UINT(1, mock_esp32_servo::attachedPins().size());
    TEST_ASSERT_EQUAL_INT(4, mock_esp32_servo::attachedPins()[0]);

    delete result.servo;
    delete result.targetTopic;
    delete result.infoTopic;
}

// Unknown or missing motor types are rejected without allocating anything.
void test_factory_rejects_unknown_type(void)
{
    resetTestState();
    MicroRosPublishers publishers{4, nullptr, nullptr, nullptr, 10};
    MicroRosSubscribers subscribers{4, nullptr, nullptr, nullptr, 10};

    JsonObject missing_type;
    missing_type.asObject();
    ServoMotor::ServoMotorFactoryResult r1 =
        ServoMotor::createFromJsonServo("S", missing_type, &publishers, &subscribers, nullptr);
    TEST_ASSERT_NULL(r1.servo);
    TEST_ASSERT_NULL(r1.targetTopic);
    TEST_ASSERT_NULL(r1.infoTopic);

    JsonObject bad_type = makeComponentJson("STEPPER");
    ServoMotor::ServoMotorFactoryResult r2 =
        ServoMotor::createFromJsonServo("S", bad_type, &publishers, &subscribers, nullptr);
    TEST_ASSERT_NULL(r2.servo);
    TEST_ASSERT_NULL(r2.targetTopic);
    TEST_ASSERT_NULL(r2.infoTopic);
}

// A non-positive topicUpdateInterval is rejected.
void test_factory_rejects_non_positive_update_interval(void)
{
    resetTestState();
    MicroRosPublishers publishers{4, nullptr, nullptr, nullptr, 10};
    MicroRosSubscribers subscribers{4, nullptr, nullptr, nullptr, 10};

    JsonObject component = makeComponentJson("SG90_180", 0);
    ServoMotor::ServoMotorFactoryResult result =
        ServoMotor::createFromJsonServo("S", component, &publishers, &subscribers, nullptr);
    TEST_ASSERT_NULL(result.servo);
    TEST_ASSERT_NULL(result.targetTopic);
    TEST_ASSERT_NULL(result.infoTopic);
}

// Anything other than exactly one pin is rejected.
void test_factory_rejects_wrong_pin_count(void)
{
    resetTestState();
    MicroRosPublishers publishers{4, nullptr, nullptr, nullptr, 10};
    MicroRosSubscribers subscribers{4, nullptr, nullptr, nullptr, 10};

    // Zero pins.
    JsonObject no_pins;
    no_pins.asObject();
    no_pins["config"]["type"] = "SG90_180";
    no_pins["config"]["topicUpdateInterval"] = 1000;
    no_pins["pins"].asArray();
    ServoMotor::ServoMotorFactoryResult r1 =
        ServoMotor::createFromJsonServo("S", no_pins, &publishers, &subscribers, nullptr);
    TEST_ASSERT_NULL(r1.servo);

    // Two pins.
    JsonObject two_pins = makeComponentJson();
    JsonObject second_pin;
    second_pin.asObject();
    second_pin["number"] = 5;
    two_pins["pins"].asArray().pushBack(second_pin);
    ServoMotor::ServoMotorFactoryResult r2 =
        ServoMotor::createFromJsonServo("S", two_pins, &publishers, &subscribers, nullptr);
    TEST_ASSERT_NULL(r2.servo);
}

// A missing or negative pin number is rejected.
void test_factory_rejects_invalid_pin_number(void)
{
    resetTestState();
    MicroRosPublishers publishers{4, nullptr, nullptr, nullptr, 10};
    MicroRosSubscribers subscribers{4, nullptr, nullptr, nullptr, 10};

    JsonObject missing_number;
    missing_number.asObject();
    missing_number["config"]["type"] = "SG90_180";
    missing_number["config"]["topicUpdateInterval"] = 1000;
    missing_number["pins"].asArray().pushBack(JsonObject());
    ServoMotor::ServoMotorFactoryResult r1 =
        ServoMotor::createFromJsonServo("S", missing_number, &publishers, &subscribers, nullptr);
    TEST_ASSERT_NULL(r1.servo);

    JsonObject negative = makeComponentJson("SG90_180", 1000, -1);
    ServoMotor::ServoMotorFactoryResult r2 =
        ServoMotor::createFromJsonServo("S", negative, &publishers, &subscribers, nullptr);
    TEST_ASSERT_NULL(r2.servo);
}

// Missing jointName/frameId/maxSpeed fall back to the component name,
// "base_link" and 1.0 rad/s; the fallbacks show up in the published state.
void test_factory_applies_defaults(void)
{
    resetTestState();
    JsonObject component = makeComponentJson("SG90_180");
    MicroRosPublishers publishers{4, nullptr, nullptr, nullptr, 10};
    MicroRosSubscribers subscribers{4, nullptr, nullptr, nullptr, 10};

    ServoMotor::ServoMotorFactoryResult result =
        ServoMotor::createFromJsonServo("Servo_9", component, &publishers, &subscribers, nullptr);
    TEST_ASSERT_NOT_NULL(result.servo);

    // SG90_180 commands are absolute angles: 0.5 rad -> 28.65 deg -> 29.
    std_msgs__msg__Float64 msg;
    msg.data = 0.5;
    result.servo->targetCallback(&msg);
    TEST_ASSERT_EQUAL_UINT(1, mock_esp32_servo::writtenAngles().size());
    TEST_ASSERT_EQUAL_INT(29, mock_esp32_servo::writtenAngles()[0]);

    // maxSpeed defaults to 1.0 for a continuous-rotation servo: with no
    // maxSpeed configured, 0.5 rad/s must map to the half-speed pulse 135.
    JsonObject comp360 = makeComponentJson("SG90_360");
    ServoMotor::ServoMotorFactoryResult r360 =
        ServoMotor::createFromJsonServo("Servo_360", comp360, &publishers, &subscribers, nullptr);
    TEST_ASSERT_NOT_NULL(r360.servo);
    r360.servo->targetCallback(&msg);
    TEST_ASSERT_EQUAL_UINT(2, mock_esp32_servo::writtenAngles().size());
    TEST_ASSERT_EQUAL_INT(135, mock_esp32_servo::writtenAngles()[1]);
    delete r360.servo;
    delete r360.targetTopic;
    delete r360.infoTopic;

    // Fire the info timer and check the joint name/frame fallbacks.
    result.servo->infoCallback(nullptr, 0);
    TEST_ASSERT_EQUAL_UINT(1, mock_rcl::publishes().size());
    const sensor_msgs__msg__JointState *state =
        (const sensor_msgs__msg__JointState *)mock_rcl::publishes()[0].second;
    TEST_ASSERT_EQUAL_STRING("Servo_9", state->name.data[0].data);
    TEST_ASSERT_EQUAL_STRING("base_link", state->header.frame_id.data);

    delete result.servo;
    delete result.targetTopic;
    delete result.infoTopic;
}

// --- runner ---------------------------------------------------------------

int main(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_motor_configures_every_pin);
    RUN_TEST(test_motor_empty_pin_config_is_noop);
    RUN_TEST(test_servo_without_pins_is_not_initialized);
    RUN_TEST(test_servo_180_registers_callbacks);
    RUN_TEST(test_servo_missing_topics_is_not_initialized);
    RUN_TEST(test_servo_subscriber_failure_rolls_back_publisher);
    RUN_TEST(test_servo_capacity_exhausted_never_registers_publisher);
    RUN_TEST(test_servo_180_converts_radians_to_degrees);
    RUN_TEST(test_servo_180_rejects_out_of_range_commands);
    RUN_TEST(test_servo_180_rejects_non_finite_commands);
    RUN_TEST(test_servo_360_maps_speed_to_pulse_width);
    RUN_TEST(test_servo_360_clamps_speed_to_max);
    RUN_TEST(test_servo_360_non_positive_max_speed_falls_back);
    RUN_TEST(test_servo_360_rejects_non_finite_without_losing_last_command);
    RUN_TEST(test_servo_180_info_reports_position);
    RUN_TEST(test_servo_360_info_reports_velocity);
    RUN_TEST(test_servo_360_watchdog_stops_after_command_timeout);
    RUN_TEST(test_servo_180_watchdog_never_touches_steering);
    RUN_TEST(test_servo_info_skipped_when_epoch_unsynced);
    RUN_TEST(test_factory_creates_servo_and_topics);
    RUN_TEST(test_factory_rejects_unknown_type);
    RUN_TEST(test_factory_rejects_non_positive_update_interval);
    RUN_TEST(test_factory_rejects_wrong_pin_count);
    RUN_TEST(test_factory_rejects_invalid_pin_number);
    RUN_TEST(test_factory_applies_defaults);
    return UNITY_END();
}