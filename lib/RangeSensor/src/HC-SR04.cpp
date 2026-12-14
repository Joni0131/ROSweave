#include "HC-SR04.h"

#include <math.h>
#include <rosidl_runtime_c/string_functions.h>

namespace
{
    void rangeInit(void *msg)
    {
        sensor_msgs__msg__Range__init((sensor_msgs__msg__Range *)msg);
    }

    void rangeFini(void *msg)
    {
        sensor_msgs__msg__Range__fini((sensor_msgs__msg__Range *)msg);
    }
}

HC_SR04::HC_SR04(const std::vector<PinConfiguration> &pin_config, GeneralTopic *infoTopic, MicroRosPublishers *publishers,
                 const std::string &frameId, double minRange, double maxRange, double variance, double fieldOfView)
    : infoTopic(infoTopic), publishers(publishers), frame_id(frameId),
      min_range(minRange), max_range(maxRange), variance(variance), field_of_view(fieldOfView)
{
    // Initialize the sonar sensor with the pin configuration
    if (pin_config.size() < 2 || pin_config[0].pin < 0 || pin_config[1].pin < 0)
    {
        Serial.println("Pin configuration for HC-SR04 is invalid. At least 2 pins are required.");
        return;
    }

    if (pin_config[0].mode != OUTPUT || pin_config[1].mode != INPUT)
    {
        Serial.println("Pin modes for HC-SR04 are invalid. Trigger pin must be OUTPUT and Echo pin must be INPUT.");
        return;
    }

    if (pin_config[0].pin == pin_config[1].pin)
    {
        Serial.println("Pin configuration for HC-SR04 is invalid. Trigger pin and Echo pin must be different.");
        return;
    }

    // Create the sonar object with the trigger and echo pins. NewPing expects
    // the maximum distance in centimetres.
    this->sonar = new NewPing(pin_config[0].pin, pin_config[1].pin, (unsigned int)(this->max_range * 100.0));

    // Initialize topics and register the publisher
    this->initialized = this->initTopics() && this->registerCallbacks();
}

HC_SR04::~HC_SR04()
{
    if (sonar)
    {
        delete sonar;
        sonar = nullptr;
    }
}

bool HC_SR04::initTopics()
{
    if (this->infoTopic == nullptr)
    {
        Serial.println("[HC_SR04] Missing topic storage.");
        return false;
    }

    sensor_msgs__msg__Range *range_msg = (sensor_msgs__msg__Range *)this->infoTopic->getMsg();
    if (range_msg == nullptr)
    {
        Serial.println("[HC_SR04] Failed to allocate message storage.");
        return false;
    }

    range_msg->radiation_type = 0; // ULTRASOUND
    range_msg->field_of_view = (float)this->field_of_view;
    range_msg->min_range = (float)this->min_range;
    range_msg->max_range = (float)this->max_range;
    range_msg->variance = (float)this->variance;
    range_msg->range = (float)this->max_range;

    if (!rosidl_runtime_c__String__assign(&range_msg->header.frame_id, this->frame_id.c_str()))
    {
        Serial.println("[HC_SR04] Failed to assign frame_id.");
        return false;
    }

    range_msg->header.stamp.sec = 0;
    range_msg->header.stamp.nanosec = 0;
    return true;
}

void HC_SR04::infoCallback(rcl_timer_t *timer, int64_t last_call_time)
{
    // Get corrected epoch time
    int64_t time_ns = rmw_uros_epoch_nanos();
    if (time_ns <= 0)
    {
        // Unsynced epoch: skip instead of publishing unusable stamps.
        static bool warned_unsynced = false;
        if (!warned_unsynced)
        {
            warned_unsynced = true;
            Serial.println("[HC-SR04] Epoch not synchronized; skipping info publishes until the next successful time sync.");
        }
        return;
    }
    sensor_msgs__msg__Range *msg = (sensor_msgs__msg__Range *)this->infoTopic->getMsg();
    msg->header.stamp.sec = (int32_t)(time_ns / 1000000000);
    msg->header.stamp.nanosec = (uint32_t)(time_ns % 1000000000);

    // Perform a ping and get the distance in centimeters
    unsigned long distance_cm = this->sonar != nullptr ? this->sonar->ping_cm() : 0;

    if (distance_cm == 0)
    {
        // NewPing returns zero when there is no echo. +INFINITY is the
        // standard "no return" value (REP 103 convention for range scans);
        // publishing max_range instead would tell consumers there is an
        // obstacle exactly at the maximum range.
        msg->range = INFINITY;
    }
    else
    {
        float range = distance_cm / 100.0f;
        if (range < this->min_range)
        {
            range = (float)this->min_range;
        }
        if (range > this->max_range)
        {
            range = (float)this->max_range;
        }
        msg->range = range;
    }

    // No need to call setMsg if getMsg() returns the buffer used for publishing
    RCSOFTCHECK(rcl_publish(this->publishers->getPublisher(this->infoTopic->getID()), msg, NULL));
}

bool HC_SR04::registerCallbacks()
{
    if (!this->publishers->canRegisterPublisher())
    {
        Serial.println("[HC_SR04] Not enough publisher capacity.");
        return false;
    }

    Serial.println("[HC_SR04] Registering publisher callback");
    return this->publishers->registerPublisher(this->infoTopic, [this](rcl_timer_t *timer, uint64_t currentTime)
                                               { this->infoCallback(timer, currentTime); }) >= 0;
}

HC_SR04::HC_SR04FactoryResult HC_SR04::createFromJsonHC_SR04(
    const char *name,
    JsonObject &component,
    MicroRosPublishers *publishers)
{
    HC_SR04FactoryResult result = {nullptr, nullptr};

    Serial.printf("[createComponentHC-SR04] Called for name: %s\n", name);

    // Extract the update interval and sensor metadata. These fields are
    // optional so existing configurations keep working.
    int updateInterval = component["config"]["topicUpdateInterval"] | 1000;
    double minRange = component["config"]["minRange"] | 0.02;
    double maxRange = component["config"]["maxRange"] | 4.0;
    double variance = component["config"]["variance"] | 0.01;
    double fieldOfView = component["config"]["fieldOfView"] | 0.5235987756; // 30 degrees
    const char *frameIdValue = component["config"]["frameId"] | "base_link";

    Serial.printf("[createComponentHC-SR04] updateInterval: %d, range: %.2f..%.2f m, frame: %s\n",
                  updateInterval, minRange, maxRange, frameIdValue != nullptr ? frameIdValue : "<missing>");

    if (updateInterval <= 0 || minRange <= 0.0 || maxRange <= minRange || maxRange > 5.0 || variance < 0.0 || fieldOfView <= 0.0)
    {
        Serial.println("[createComponentHC-SR04] Invalid range or timing configuration.");
        return result;
    }

    // Extract pin configuration. Prefer explicit trigger/echo roles; fall back
    // to the historical order (trigger first, echo second) for old configs.
    JsonArray pinArray = component["pins"];
    Serial.printf("[createComponentHC-SR04] pinArray size: %d\n", pinArray.size());
    if (pinArray.size() != 2)
    {
        Serial.println("[createComponentHC-SR04] Exactly two pins are required.");
        return result;
    }

    int triggerPin = -1;
    int echoPin = -1;
    for (int i = 0; i < pinArray.size(); i++)
    {
        const char *capability = pinArray[i]["capability"];
        int number = pinArray[i]["number"] | -1;
        if (capability != nullptr && strcmp(capability, "trigger") == 0)
        {
            triggerPin = number;
        }
        else if (capability != nullptr && strcmp(capability, "echo") == 0)
        {
            echoPin = number;
        }
    }

    if (triggerPin < 0 || echoPin < 0)
    {
        triggerPin = pinArray[0]["number"] | -1;
        echoPin = pinArray[1]["number"] | -1;
    }

    if (triggerPin < 0 || echoPin < 0 || triggerPin == echoPin)
    {
        Serial.println("[createComponentHC-SR04] Trigger and echo must be two different valid pins.");
        return result;
    }

    std::vector<PinConfiguration> pin_config = {
        {triggerPin, OUTPUT, 0},
        {echoPin, INPUT, 0}};

    // Initialize the topic with the generated init/fini functions so the
    // std_msgs/Header frame_id string is managed correctly.
    std::string infoTopicName = std::string(name) + "_info";
    Serial.printf("[createComponentHC-SR04] infoTopicName: %s\n", infoTopicName.c_str());
    result.infoTopic = new GeneralTopic(
        const_cast<char *>(infoTopicName.c_str()), infoTopicName.size() + 1, sizeof(sensor_msgs__msg__Range), updateInterval, *rosidl_typesupport_c__get_message_type_support_handle__sensor_msgs__msg__Range(), rangeInit, rangeFini);

    // Create and initialize the HC_SR04
    Serial.println("[createComponentHC-SR04] Creating HC_SR04 instance...");
    result.sensor = new HC_SR04(pin_config, result.infoTopic, publishers, frameIdValue != nullptr ? frameIdValue : "base_link", minRange, maxRange, variance, fieldOfView);
    if (!result.sensor->isInitialized())
    {
        delete result.sensor;
        delete result.infoTopic;
        result = {nullptr, nullptr};
        return result;
    }

    Serial.printf("[createComponentHC-SR04] HC_SR04 '%s' initialized.\n", name);
    return result;
}
