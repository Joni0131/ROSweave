#include "GeneralTopic.h"
#include <cstring>
#include <cstdlib>

GeneralTopic::GeneralTopic(char *name, size_t name_size, size_t msg_size, int timeout,
                           rosidl_message_type_support_t msg_type_support,
                           void (*msg_init)(void *), void (*msg_fini)(void *))
    : msg_type_support(msg_type_support), timeout(timeout), is_service(false),
      msg_init(msg_init), msg_fini(msg_fini)
{
    this->name = (char *)malloc(name_size);
    if (this->name != nullptr && name_size > 0)
    {
        strncpy(this->name, name, name_size - 1);
        this->name[name_size - 1] = '\0'; // Ensure null termination
    }

    // calloc() gives every message field a deterministic zero value. This is
    // important for standard messages that contain a std_msgs/Header, because
    // an uninitialised frame_id string would otherwise be published as garbage.
    this->msg = calloc(1, msg_size);
    if (this->msg != nullptr && this->msg_init != nullptr)
    {
        this->msg_init(this->msg);
    }
}

GeneralTopic::GeneralTopic(char *name, size_t name_size, size_t req_size, size_t res_size, int timeout, rosidl_service_type_support_t srv_type_support)
    : srv_type_support(srv_type_support), timeout(timeout), is_service(true)
{
    this->name = (char *)malloc(name_size);
    if (this->name != nullptr && name_size > 0)
    {
        strncpy(this->name, name, name_size - 1);
        this->name[name_size - 1] = '\0'; // Ensure null termination
    }
    this->service.request = calloc(1, req_size);
    this->service.response = calloc(1, res_size);
}

GeneralTopic::~GeneralTopic()
{
    free(this->name);
    if (is_service)
    {
        free(this->service.request);
        free(this->service.response);
    }
    else
    {
        if (this->msg != nullptr && this->msg_fini != nullptr)
        {
            this->msg_fini(this->msg);
        }
        free(this->msg);
    }
}

int GeneralTopic::getID()
{
    return this->id;
}

int GeneralTopic::getTimeout()
{
    return this->timeout;
}

char* GeneralTopic::getName()
{
    return this->name;
}

void* GeneralTopic::getMsg()
{
    return this->msg;
}

srv_msg* GeneralTopic::getService()
{
    return &this->service;
}

rosidl_message_type_support_t GeneralTopic::getMsgTypeSupport()
{
    return this->msg_type_support;
}

rosidl_service_type_support_t GeneralTopic::getSrvTypeSupport()
{
    return this->srv_type_support;
}

bool GeneralTopic::isService()
{
    return this->is_service;
}

void GeneralTopic::setID(int id)
{
    this->id = id;
}
