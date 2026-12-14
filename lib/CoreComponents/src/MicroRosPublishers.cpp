#include "MicroRosPublishers.h"

// Map to store timer callbacks
std::map<rcl_timer_t *, std::function<void(rcl_timer_t *, int64_t)>> timer_callbacks;

MicroRosPublishers::MicroRosPublishers(int max_publishers, rcl_node_t *node, rclc_support_t *support, rcl_allocator_t *allocator, int spintime_ms)
{
    Serial.println("[MicroRosPublishers] Constructor called");
    this->max_publishers = max_publishers;
    this->current_publishers = 0;
    this->node = node;
    this->support = support;
    this->allocator = allocator;
    this->publishers.reserve(max_publishers);
    this->timers.reserve(max_publishers);
    this->spintime_ms = spintime_ms;
    Serial.println("[MicroRosPublishers] Creating executor...");
    createExecutor();
    Serial.println("[MicroRosPublishers] Executor created");
    // Synchronize time with the agent. This is refreshed periodically from
    // spinPub(); see syncTimeIfDue().
    Serial.println("[MicroRosPublishers] Synchronizing time with agent...");
    // A failed boot sync leaves rmw_uros_epoch_nanos() unusable until the
    // next successful syncTimeIfDue(); say so instead of claiming success.
    if (rmw_uros_sync_session(timeout_ms) != RMW_RET_OK)
    {
        log_w("Boot time sync failed; periodic resync will keep trying.");
    }
    this->last_time_sync_ms = millis();
    Serial.println("[MicroRosPublishers] Time synchronization attempted");
}

MicroRosPublishers::~MicroRosPublishers()
{
    Serial.println("[MicroRosPublishers] Destructor called");
    this->publishers.clear();
    this->timers.clear();
    timer_callbacks.clear();
    rclc_executor_fini(&(this->executor_pub));
    Serial.println("[MicroRosPublishers] Cleaned up");
}

void MicroRosPublishers::createExecutor()
{
    Serial.println("[MicroRosPublishers] Initializing executor...");
    RCCHECK(rclc_executor_init(&(this->executor_pub), &(this->support->context), this->max_publishers, this->allocator));
    Serial.println("[MicroRosPublishers] Executor initialized");
}

bool MicroRosPublishers::createPublisher(rosidl_message_type_support_t type_support, char *topic_name)
{
    Serial.printf("[MicroRosPublishers] Creating publisher for topic: %s\n", topic_name);
    rcl_publisher_t publisher = rcl_get_zero_initialized_publisher();
    rcl_ret_t rc = rclc_publisher_init_default(&publisher, this->node, &type_support, topic_name);
    if (rc != RCL_RET_OK)
    {
        log_e("rclc_publisher_init_default(%s) failed: %d", topic_name, rc);
        return false;
    }
    this->publishers.push_back(publisher);
    Serial.println("[MicroRosPublishers] Publisher created and added to vector");
    return true;
}

bool MicroRosPublishers::createTimer(int time_out, std::function<void(rcl_timer_t *,int64_t)> timer_callback)
{
    Serial.printf("[MicroRosPublishers] Creating timer with timeout: %d\n", time_out);
    rcl_timer_t timer = rcl_get_zero_initialized_timer();
    rcl_ret_t rc = rclc_timer_init_default(&timer, this->support, time_out * 1000000ULL, MicroRosPublishers::timerCallbackWrapper);
    if (rc != RCL_RET_OK)
    {
        log_e("rclc_timer_init_default failed: %d", rc);
        return false;
    }
    this->timers.push_back(timer);
    rcl_timer_t* timer_ptr = &this->timers.back();
    timer_callbacks[timer_ptr] = timer_callback;
    Serial.println("[MicroRosPublishers] Timer callback stored in map");
    Serial.println("[MicroRosPublishers] Timer added to vector");
    return true;
}

int MicroRosPublishers::registerPublisher(GeneralTopic *topic, std::function<void(rcl_timer_t *,int64_t)> timer_callback)
{
    Serial.printf("[MicroRosPublishers] Registering publisher for topic: %s\n", topic->getName());
    if (this->current_publishers >= this->max_publishers)
    {
        Serial.println("[MicroRosPublishers] Max publishers reached, cannot register more");
        return -1;
    }

    if (!createPublisher(topic->getMsgTypeSupport(), topic->getName()))
    {
        return -1;
    }
    if (!createTimer(topic->getTimeout(), timer_callback))
    {
        RCSOFTCHECK(rcl_publisher_fini(&this->publishers.back(), this->node));
        this->publishers.pop_back();
        return -1;
    }
    if (!addPublisherToExecutor(this->current_publishers))
    {
        timer_callbacks.erase(&this->timers.back());
        RCSOFTCHECK(rcl_timer_fini(&this->timers.back()));
        this->timers.pop_back();
        RCSOFTCHECK(rcl_publisher_fini(&this->publishers.back(), this->node));
        this->publishers.pop_back();
        return -1;
    }

    topic->setID(this->current_publishers);
    this->current_publishers++;
    Serial.printf("[MicroRosPublishers] Publisher registered with ID: %d\n", this->current_publishers - 1);
    return this->current_publishers - 1;
}

bool MicroRosPublishers::addPublisherToExecutor(int id)
{
    Serial.printf("[MicroRosPublishers] Adding timer to executor, id: %d\n", id);
    rcl_ret_t rc = rclc_executor_add_timer(&(this->executor_pub), &(this->timers[id]));
    if (rc != RCL_RET_OK)
    {
        log_e("rclc_executor_add_timer failed: %d", rc);
        return false;
    }
    Serial.println("[MicroRosPublishers] Timer added to executor");
    return true;
}

bool MicroRosPublishers::unregisterLastPublisher()
{
    if (this->current_publishers <= 0)
    {
        return false;
    }

    const int id = this->current_publishers - 1;
    rcl_ret_t rc = rclc_executor_remove_timer(&(this->executor_pub), &(this->timers[id]));
    if (rc != RCL_RET_OK)
    {
        log_w("rclc_executor_remove_timer failed: %d", rc);
    }
    timer_callbacks.erase(&this->timers[id]);
    RCSOFTCHECK(rcl_timer_fini(&this->timers[id]));
    RCSOFTCHECK(rcl_publisher_fini(&this->publishers[id], this->node));
    this->timers.pop_back();
    this->publishers.pop_back();
    this->current_publishers--;
    return true;
}

rcl_publisher_t *MicroRosPublishers::getPublisher(int id)
{
    return &(this->publishers[id]);
}

void MicroRosPublishers::syncTimeIfDue()
{
    const uint32_t now_ms = millis();
    if ((uint32_t)(now_ms - this->last_time_sync_ms) < kTimeSyncIntervalMs)
    {
        return;
    }

    // Bound the blocking time. 100 ms of no UART draining is ~1.6 kB at the
    // N10's 16.3 kB/s, well inside the 16 kB driver ring buffer, so a resync
    // cannot lose lidar bytes. On failure retry sooner than the full period.
    // rmw_uros_sync_session() returns RMW_RET_OK (0) on success; the old
    // truthiness test inverted this, so failures waited the full period and
    // successes retried every second with a blocking sync call.
    if (rmw_uros_sync_session(kTimeSyncTimeoutMs) == RMW_RET_OK)
    {
        this->last_time_sync_ms = millis();
    }
    else
    {
        log_w("rmw_uros_sync_session() failed; retrying in %u ms",
              (unsigned)kTimeSyncRetryMs);
        this->last_time_sync_ms = millis() - (kTimeSyncIntervalMs - kTimeSyncRetryMs);
    }
}

void MicroRosPublishers::spinPub()
{
    // Keep the micro-ROS epoch aligned with the host so sensor stamps stay in
    // the TF history window (a one-shot boot sync drifts/gets stale).
    this->syncTimeIfDue();

    // RCL_RET_TIMEOUT is the normal result when no entity became ready within
    // the spin slice; it must not be logged as an error.
    rcl_ret_t rc = rclc_executor_spin_some(&(this->executor_pub),
                                           RCL_MS_TO_NS(this->spintime_ms));
    if (rc != RCL_RET_OK && rc != RCL_RET_TIMEOUT)
    {
        log_w("rclc_executor_spin_some(pub) failed: %d", rc);
    }
}

int MicroRosPublishers::getPublisherCount()
{
    return this->current_publishers;
}

void MicroRosPublishers::timerCallbackWrapper(rcl_timer_t *timer, int64_t last_call_time)
{
    if (timer_callbacks.find(timer) != timer_callbacks.end())
    {
        timer_callbacks[timer](timer, last_call_time);
    }
    else
    {
        Serial.println("[MicroRosPublishers] Timer callback not found in map");
    }
}