#ifndef MICROROSPUBLISHERS_H
#define MICROROSPUBLISHERS_H

#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <rmw_microros/rmw_microros.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <vector>
#include <map>

#include "GeneralRosDefinitions.h"
#include "GeneralTopic.h"

class MicroRosPublishers
{
private:
    /* data */
    rclc_executor_t executor_pub;
    int current_publishers;
    int max_publishers;
    std::vector<rcl_publisher_t> publishers;
    std::vector<rcl_timer_t> timers;
    rcl_node_t *node;
    rclc_support_t *support;
    rcl_allocator_t *allocator;
    int spintime_ms;
    const int timeout_ms = 1000;

    // micro-ROS only establishes the clock epoch when rmw_uros_sync_session()
    // is called. A single sync at boot is not enough: the ESP32 timer drifts
    // against the agent, and the host clock can also be stepped by NTP. Either
    // way the sensor stamps (rmw_uros_epoch_nanos()) end up ahead of the host
    // TF, so tf2 cannot transform them yet and slam_toolbox/RViz message
    // filters overflow ("queue is full"). Re-sync periodically to keep the
    // stamps inside the TF buffer.
    static const uint32_t kTimeSyncIntervalMs = 10000;
    static const uint32_t kTimeSyncRetryMs = 1000;
    static const uint32_t kTimeSyncTimeoutMs = 100;
    uint32_t last_time_sync_ms = 0;
    void syncTimeIfDue();

    bool createPublisher(rosidl_message_type_support_t type_support, char *topic_name);

    /// @brief Create a timer
    /// @param time_out Timeout duration in milliseconds
    /// @param timer_callback Callback function to be called on timer expiration
    bool createTimer(int time_out, std::function<void(rcl_timer_t *,int64_t)> timer_callback);
    void createExecutor();
    bool addPublisherToExecutor(int id);

    // Static wrapper function for timer callbacks
    static void timerCallbackWrapper(rcl_timer_t *timer, int64_t last_call_time);


public:
    MicroRosPublishers(int max_publishers, rcl_node_t *node, rclc_support_t *support, rcl_allocator_t *allocator, int spintime_ms); 
    ~MicroRosPublishers();

    /*returns a pub id that can be used in the callback*/
    int registerPublisher(GeneralTopic *topic, std::function<void(rcl_timer_t *,int64_t)> timer_callback);
    rcl_publisher_t *getPublisher(int id);
    void spinPub();

    int getPublisherCount();
    bool canRegisterPublisher() const { return this->current_publishers < this->max_publishers; }

    /// Remove the most recently registered publisher and its timer. Used to
    /// roll back a component whose second registration failed, so a timer can
    /// never keep calling into a deleted component.
    bool unregisterLastPublisher();
};

#endif