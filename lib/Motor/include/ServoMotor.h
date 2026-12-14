#ifndef SERVOMOTOR_H
#define SERVOMOTOR_H

#include <Arduino.h>
#include <ESP32Servo.h>
#include <ArduinoJson.h>
#include <map>
#include <string>
#include <vector>

#include "Motor.h"

enum ServoMotorType
{
    SG90_180,
    SG90_360
};

class ServoMotor : public Motor
{
private:
    /* data */
    Servo myServo;
    ServoMotorType type;
    int min_angle = 0;   // hardware limit in degrees
    int max_angle = 180; // hardware limit in degrees
    double max_speed_rad_s = 1.0;
    std::string joint_name;
    std::string frame_id;
    double last_command = 0.0; // radians for SG90_180, radians/s for SG90_360
    uint32_t last_command_ms = 0;
    // Continuous-rotation drives stop when no new command arrives within
    // this window (Wi-Fi drop, agent crash, host shutdown): the PWM would
    // otherwise hold the last commanded velocity indefinitely.
    uint32_t command_timeout_ms = 1000;
    bool initialized = false;

    bool initTopics();
    bool registerCallbacks();

public:
    struct ServoMotorFactoryResult {
        ServoMotor* servo;
        GeneralTopic* targetTopic;
        GeneralTopic* infoTopic;
    };

    ServoMotor(const std::vector<PinConfiguration> &pin_config, GeneralTopic *targetTopic, GeneralTopic *infoTopic,
               MicroRosPublishers *publishers, MicroRosSubscribers *subscribers, MicroRosServices *services,
               ServoMotorType type, const std::string &jointName, const std::string &frameId, double maxSpeed);
    ~ServoMotor();

    void targetCallback(const void *msgin);
    void infoCallback(rcl_timer_t *timer, int64_t last_call_time);
    bool isInitialized() const { return initialized; }

    static ServoMotorFactoryResult createFromJsonServo(
        const char* name,
        JsonObject& component,
        MicroRosPublishers* publishers,
        MicroRosSubscribers* subscribers,
        MicroRosServices* services
    );
};

void SERVOMOTOR_targetCallbackWrapper(const void *msgin, void *motor);
#endif
