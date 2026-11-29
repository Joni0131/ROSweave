#ifndef HC_SR04_H
#define HC_SR04_H

#include <Arduino.h>
#include <ArduinoJson.h>
#include <map>
#include <string>
#include <vector>

#include "NewPing.h"
#include "GeneralTopic.h"
#include "PinConfiguration.h"
#include "MicroRosPublishers.h"
#include "MicroRosSubscribers.h"
#include "MicroRosServices.h"

#include "sensor_msgs/msg/range.h"

class HC_SR04
{
private:
    /* data */
    NewPing *sonar = nullptr;
    GeneralTopic *infoTopic;
    MicroRosPublishers *publishers;
    std::string frame_id;
    double min_range;
    double max_range;
    double variance;
    double field_of_view;
    bool initialized = false;

    bool initTopics();
    bool registerCallbacks();

public:

    struct HC_SR04FactoryResult {
        HC_SR04 *sensor;
        GeneralTopic *infoTopic;
    };

    HC_SR04(const std::vector<PinConfiguration> &pin_config, GeneralTopic *infoTopic, MicroRosPublishers *publishers,
            const std::string &frameId, double minRange, double maxRange, double variance, double fieldOfView);
    ~HC_SR04();

    void infoCallback(rcl_timer_t *timer, int64_t last_call_time);
    bool isInitialized() const { return initialized; }

    static HC_SR04FactoryResult createFromJsonHC_SR04(
        const char *name,
        JsonObject &component,
        MicroRosPublishers *publishers
    );
};


#endif // HC_SR04_H
