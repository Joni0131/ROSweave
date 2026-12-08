#include "MicroRosSubscribers.h"

MicroRosSubscribers::MicroRosSubscribers(int max_subscribers, rcl_node_t *node, rclc_support_t *support, rcl_allocator_t *allocator, int spintime_ms)
{
    Serial.println("[MicroRosSubscribers] Constructor called");
    this->max_subscribers = max_subscribers;
    this->node = node;
    this->support = support;
    this->allocator = allocator;
    this->spintime_ms = spintime_ms;
    this->current_subscriber = 0;
    this->subscribers = std::vector<rcl_subscription_t>(max_subscribers);
    createExecutor();
}

MicroRosSubscribers::~MicroRosSubscribers()
{
    Serial.println("[MicroRosSubscribers] Destructor called");
    RCCHECK(rclc_executor_fini(&(this->executor_sub)));
    Serial.println("[MicroRosSubscribers] Executor finalized");
}

void MicroRosSubscribers::createExecutor()
{
    Serial.println("[MicroRosSubscribers] Initializing executor...");
    RCCHECK(rclc_executor_init(&(this->executor_sub), &(this->support->context), this->max_subscribers, this->allocator));
    Serial.println("[MicroRosSubscribers] Executor initialized");
}

bool MicroRosSubscribers::addSubscriberToExecutor(int id, GeneralTopic *topic, rclc_subscription_callback_with_context_t callback, rclc_executor_handle_invocation_t executerHandle, void *context)
{
    Serial.printf("[MicroRosSubscribers] Adding subscriber to executor, id: %d, topic: %s\n", id, topic->getName());
    Serial.printf("[MicroRosSubscribers] Callback address: %p, Context: %p\n", (void*)callback, context);
    rcl_ret_t rc = rclc_executor_add_subscription_with_context(&(this->executor_sub), this->getSubscriber(id), topic->getMsg(), callback, context, executerHandle);
    if (rc != RCL_RET_OK)
    {
        log_e("rclc_executor_add_subscription_with_context failed: %d", rc);
        return false;
    }
    Serial.println("[MicroRosSubscribers] Subscriber added to executor");
    return true;
}

int MicroRosSubscribers::registerSubscriber(GeneralTopic *topic, rclc_executor_handle_invocation_t executerHandle, rclc_subscription_callback_with_context_t callback, void *context)
{
    Serial.printf("[MicroRosSubscribers] Registering subscriber for topic: %s\n", topic->getName());
    if (current_subscriber >= max_subscribers)
    {
        Serial.println("[MicroRosSubscribers] Max subscribers reached, cannot register more");
        return -1;
    }
    if (!createSubscriber(topic->getMsgTypeSupport(), topic->getName()))
    {
        return -1;
    }
    if (!addSubscriberToExecutor(current_subscriber, topic, callback, executerHandle, context))
    {
        RCSOFTCHECK(rcl_subscription_fini(&subscribers[current_subscriber], node));
        return -1;
    }
    topic->setID(current_subscriber);
    current_subscriber++;
    Serial.printf("[MicroRosSubscribers] Subscriber registered with ID: %d\n", current_subscriber - 1);
    return current_subscriber - 1;
}

bool MicroRosSubscribers::createSubscriber(rosidl_message_type_support_t type_support, char *topic_name)
{
    Serial.printf("[MicroRosSubscribers] Creating subscriber for topic: %s\n", topic_name);
    this->subscribers[current_subscriber] = rcl_get_zero_initialized_subscription();
    rcl_ret_t rc = rclc_subscription_init_default(&subscribers[current_subscriber], node, &type_support, topic_name);
    if (rc != RCL_RET_OK)
    {
        log_e("rclc_subscription_init_default(%s) failed: %d", topic_name, rc);
        return false;
    }
    Serial.println("[MicroRosSubscribers] Subscriber created and added to vector");
    return true;
}

bool MicroRosSubscribers::unregisterLastSubscriber()
{
    if (current_subscriber <= 0)
    {
        return false;
    }

    const int id = current_subscriber - 1;
    rcl_ret_t rc = rclc_executor_remove_subscription(&(this->executor_sub), &subscribers[id]);
    if (rc != RCL_RET_OK)
    {
        log_w("rclc_executor_remove_subscription failed: %d", rc);
    }
    RCSOFTCHECK(rcl_subscription_fini(&subscribers[id], node));
    current_subscriber--;
    return true;
}

rcl_subscription_t *MicroRosSubscribers::getSubscriber(int id)
{
    Serial.printf("[MicroRosSubscribers] Getting subscriber with id: %d\n", id);
    return &subscribers[id];
}

void MicroRosSubscribers::spinSub()
{
    // RCL_RET_TIMEOUT means "no message within the slice", not a failure.
    rcl_ret_t rc = rclc_executor_spin_some(&(this->executor_sub),
                                           RCL_MS_TO_NS(this->spintime_ms));
    if (rc != RCL_RET_OK && rc != RCL_RET_TIMEOUT)
    {
        log_w("rclc_executor_spin_some(sub) failed: %d", rc);
    }
}

int MicroRosSubscribers::getSubscriberCount()
{
    Serial.printf("[MicroRosSubscribers] Current subscriber count: %d\n", current_subscriber);
    return current_subscriber;
}
