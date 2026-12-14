#include "ServoMotor.h"
#include <functional>
#include <cmath>

#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>
#include <std_msgs/msg/float64.h>
#include <sensor_msgs/msg/joint_state.h>

namespace
{
    void jointStateInit(void *msg)
    {
        sensor_msgs__msg__JointState__init((sensor_msgs__msg__JointState *)msg);
    }

    void jointStateFini(void *msg)
    {
        sensor_msgs__msg__JointState__fini((sensor_msgs__msg__JointState *)msg);
    }
}

ServoMotor::ServoMotor(const std::vector<PinConfiguration> &pin_config, GeneralTopic *targetTopic, GeneralTopic *infoTopic,
                       MicroRosPublishers *publishers, MicroRosSubscribers *subscribers, MicroRosServices *services,
                       ServoMotorType type, const std::string &jointName, const std::string &frameId, double maxSpeed)
    : Motor(pin_config, targetTopic, infoTopic, publishers, subscribers, services)
{
    this->type = type;
    this->joint_name = jointName;
    this->frame_id = frameId;
    this->max_speed_rad_s = maxSpeed > 0.0 ? maxSpeed : 1.0;

    if (this->pin_config.empty())
    {
        Serial.println("[ServoMotor] No pin configured.");
        return;
    }

    this->myServo.setPeriodHertz(50);
    this->myServo.attach(this->pin_config.at(0).pin);

    if (type == SG90_180)
    {
        this->min_angle = 0;
        this->max_angle = 180;
    }
    else
    {
        // A continuous-rotation servo uses 0..180 as a speed range around 90.
        this->min_angle = 0;
        this->max_angle = 180;
    }

    this->initialized = this->initTopics() && this->registerCallbacks();
}

ServoMotor::~ServoMotor()
{
    this->myServo.detach();
}

bool ServoMotor::initTopics()
{
    if (this->targetTopic == nullptr || this->infoTopic == nullptr)
    {
        Serial.println("[ServoMotor] Missing topic storage.");
        return false;
    }

    auto *target = (std_msgs__msg__Float64 *)this->targetTopic->getMsg();
    auto *info = (sensor_msgs__msg__JointState *)this->infoTopic->getMsg();
    if (target == nullptr || info == nullptr)
    {
        Serial.println("[ServoMotor] Failed to allocate message storage.");
        return false;
    }
    target->data = 0.0;

    if (!rosidl_runtime_c__String__Sequence__init(&info->name, 1))
    {
        Serial.println("[ServoMotor] Failed to allocate JointState name.");
        return false;
    }
    if (!rosidl_runtime_c__String__assign(&info->name.data[0], this->joint_name.c_str()))
    {
        Serial.println("[ServoMotor] Failed to assign joint name.");
        return false;
    }
    if (!rosidl_runtime_c__double__Sequence__init(&info->position, 1) ||
        !rosidl_runtime_c__double__Sequence__init(&info->velocity, 1))
    {
        Serial.println("[ServoMotor] Failed to allocate JointState arrays.");
        return false;
    }

    info->position.data[0] = 0.0;
    info->velocity.data[0] = 0.0;

    if (!rosidl_runtime_c__String__assign(&info->header.frame_id, this->frame_id.c_str()))
    {
        Serial.println("[ServoMotor] Failed to assign frame_id.");
        return false;
    }

    return true;
}

bool ServoMotor::registerCallbacks()
{
    // Check both capacities before registering anything. If only one of the
    // two registrations succeeded we would leave a timer/subscription that
    // points at a component that is about to be deleted.
    if (!this->publishers->canRegisterPublisher() || !this->subscribers->canRegisterSubscriber())
    {
        Serial.println("[ServoMotor] Not enough publisher/subscriber capacity.");
        return false;
    }

    Serial.println("[ServoMotor] Registering publisher and subscriber callbacks");
    if (this->publishers->registerPublisher(this->infoTopic, [this](rcl_timer_t *timer, uint64_t currentTime)
                                            { this->infoCallback(timer, currentTime); }) < 0)
    {
        return false;
    }

    Serial.println("[ServoMotor] Registering subscriber callback");
    if (this->subscribers->registerSubscriber(this->targetTopic, ON_NEW_DATA, SERVOMOTOR_targetCallbackWrapper, this) < 0)
    {
        // The publisher timer captures `this`. Remove it before the factory
        // deletes the ServoMotor, otherwise the next timer tick dereferences
        // freed memory.
        this->publishers->unregisterLastPublisher();
        return false;
    }

    Serial.println("[ServoMotor] Subscriber callback registered");
    return true;
}

void ServoMotor::targetCallback(const void *msgin)
{
    const auto *msg = (const std_msgs__msg__Float64 *)msgin;
    const double value = msg->data;
    if (!std::isfinite(value))
    {
        Serial.println("[ServoMotor] Ignoring non-finite command.");
        return;
    }

    if (this->type == SG90_180)
    {
        const double degrees = value * 180.0 / PI;
        if (degrees < this->min_angle || degrees > this->max_angle)
        {
            Serial.printf("[ServoMotor] Angle %.3f rad is outside [%d, %d] deg.\n", value, this->min_angle, this->max_angle);
            return;
        }
        this->last_command = value;
        this->myServo.write((int)round(degrees));
    }
    else
    {
        double speed = value;
        if (speed > this->max_speed_rad_s)
        {
            speed = this->max_speed_rad_s;
        }
        if (speed < -this->max_speed_rad_s)
        {
            speed = -this->max_speed_rad_s;
        }
        this->last_command = speed;
        this->last_command_ms = millis();

        int pwm = (int)round(90.0 + (speed / this->max_speed_rad_s) * 90.0);
        if (pwm < 0)
        {
            pwm = 0;
        }
        if (pwm > 180)
        {
            pwm = 180;
        }
        this->myServo.write(pwm);
    }
}

void ServoMotor::infoCallback(rcl_timer_t *timer, int64_t last_call_time)
{
    // Get corrected epoch time
    int64_t time_ns = rmw_uros_epoch_nanos();
    if (time_ns <= 0)
    {
        // Unsynced epoch: stamps would be billions of seconds off and get
        // dropped host-side. Skip until the next successful time sync.
        static bool warned_unsynced = false;
        if (!warned_unsynced)
        {
            warned_unsynced = true;
            Serial.printf("[ServoMotor] %s: epoch not synchronized; skipping info publishes until the next successful time sync.\n",
                          this->joint_name.c_str());
        }
        return;
    }
    auto *msg = (sensor_msgs__msg__JointState *)this->infoTopic->getMsg();
    msg->header.stamp.sec = (int32_t)(time_ns / 1000000000);
    msg->header.stamp.nanosec = (uint32_t)(time_ns % 1000000000);

    if (this->type == SG90_180)
    {
        msg->position.data[0] = this->myServo.read() * PI / 180.0;
        msg->velocity.data[0] = 0.0;
    }
    else
    {
        // Watchdog: a continuous-rotation servo holds whatever PWM it last
        // received, so if commands stop arriving (Wi-Fi drop, agent crash,
        // host shutdown) the drive would keep turning forever. Force the
        // neutral 90 deg pulse instead.
        if (this->last_command != 0.0 && this->command_timeout_ms > 0 &&
            (uint32_t)(millis() - this->last_command_ms) > this->command_timeout_ms)
        {
            Serial.printf("[ServoMotor] %s: no command for >%u ms; stopping the drive.\n",
                          this->joint_name.c_str(), (unsigned)this->command_timeout_ms);
            this->last_command = 0.0;
            this->myServo.write(90);
        }
        // A continuous-rotation servo has no absolute position. Report the
        // commanded velocity and leave position at zero.
        msg->position.data[0] = 0.0;
        msg->velocity.data[0] = this->last_command;
    }

    // No need to call setMsg if getMsg() returns the buffer used for publishing
    RCSOFTCHECK(rcl_publish(this->publishers->getPublisher(this->infoTopic->getID()), msg, NULL));
}

ServoMotor::ServoMotorFactoryResult ServoMotor::createFromJsonServo(const char *name, JsonObject &component, MicroRosPublishers *publishers, MicroRosSubscribers *subscribers, MicroRosServices *services)
{
    ServoMotorFactoryResult result = {nullptr, nullptr, nullptr};

    Serial.printf("[createComponentServo] Called for name: %s\n", name);
    std::string targetTopicName = std::string(name) + "_target";
    std::string infoTopicName = std::string(name) + "_info";
    Serial.printf("[createComponentServo] targetTopicName: %s, infoTopicName: %s\n", targetTopicName.c_str(), infoTopicName.c_str());

    // Extract the update interval
    int updateInterval = component["config"]["topicUpdateInterval"] | 1000;
    Serial.printf("[createComponentServo] updateInterval: %d\n", updateInterval);
    if (updateInterval <= 0)
    {
        Serial.println("[createComponentServo] topicUpdateInterval must be positive.");
        return result;
    }

    // Device-definition metadata. These fields are optional and default to
    // values that work with the current URDF.
    const char *jointNameValue = component["config"]["jointName"] | name;
    const char *frameIdValue = component["config"]["frameId"] | "base_link";
    double maxSpeed = component["config"]["maxSpeed"] | 1.0;
    std::string jointName = jointNameValue != nullptr ? jointNameValue : name;
    std::string frameId = frameIdValue != nullptr ? frameIdValue : "base_link";

    // Get the motor type
    const char *motorTypeStr = component["config"]["type"];
    Serial.printf("[createComponentServo] motorTypeStr: %s\n", motorTypeStr != nullptr ? motorTypeStr : "<missing>");
    ServoMotorType motorType;
    if (motorTypeStr != nullptr && strcmp(motorTypeStr, "SG90_180") == 0)
    {
        motorType = SG90_180;
        Serial.println("[createComponentServo] Motor type: SG90_180");
    }
    else if (motorTypeStr != nullptr && strcmp(motorTypeStr, "SG90_360") == 0)
    {
        motorType = SG90_360;
        Serial.println("[createComponentServo] Motor type: SG90_360");
    }
    else
    {
        Serial.printf("[createComponentServo] Unknown motor type: %s\n", motorTypeStr != nullptr ? motorTypeStr : "<missing>");
        return result;
    }

    // Extract pin configuration
    JsonArray pinArray = component["pins"];
    Serial.printf("[createComponentServo] pinArray size: %d\n", pinArray.size());
    if (pinArray.size() != 1)
    {
        Serial.println("[createComponentServo] Exactly one pin is required.");
        return result;
    }

    std::vector<PinConfiguration> pin_config;
    PinConfiguration pin;
    pin.pin = pinArray[0]["number"] | -1;
    pin.mode = OUTPUT;
    pin.value = 0;
    if (pin.pin < 0)
    {
        Serial.println("[createComponentServo] Invalid pin number.");
        return result;
    }
    pin_config.push_back(pin);

    // Initialize topics. The servo command is std_msgs/Float64 and the state
    // is sensor_msgs/JointState, so any ROS 2 tool can consume them.
    Serial.println("[createComponentServo] Initializing topics...");
    result.targetTopic = new GeneralTopic(
        const_cast<char *>(targetTopicName.c_str()), targetTopicName.size() + 1, sizeof(std_msgs__msg__Float64), updateInterval, *rosidl_typesupport_c__get_message_type_support_handle__std_msgs__msg__Float64());
    result.infoTopic = new GeneralTopic(
        const_cast<char *>(infoTopicName.c_str()), infoTopicName.size() + 1, sizeof(sensor_msgs__msg__JointState), updateInterval, *rosidl_typesupport_c__get_message_type_support_handle__sensor_msgs__msg__JointState(), jointStateInit, jointStateFini);
    Serial.println("[createComponentServo] Topics initialized.");

    // Create and initialize the ServoMotor
    Serial.println("[createComponentServo] Creating ServoMotor instance...");
    result.servo = new ServoMotor(pin_config, result.targetTopic, result.infoTopic, publishers, subscribers, services, motorType, jointName, frameId, maxSpeed);
    if (!result.servo->isInitialized())
    {
        delete result.servo;
        delete result.targetTopic;
        delete result.infoTopic;
        result = {nullptr, nullptr, nullptr};
        return result;
    }

    Serial.printf("[createComponentServo] ServoMotor '%s' initialized.\n", name);
    return result;
}

void SERVOMOTOR_targetCallbackWrapper(const void *msgin, void *motor)
{
    ((ServoMotor *)motor)->targetCallback(msgin);
}
