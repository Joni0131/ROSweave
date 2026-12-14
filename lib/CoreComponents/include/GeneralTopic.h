#ifndef GENERALTOPIC_H
#define GENERALTOPIC_H

#include <rosidl_runtime_c/message_type_support_struct.h>
#include <rosidl_runtime_c/service_type_support_struct.h>
#include <cstddef>

typedef struct srv_msg
{
    void *request;
    void *response;
} srv_msg;

class GeneralTopic
{
private:
    char *name;
    void *msg = nullptr;
    srv_msg service{};
    rosidl_message_type_support_t msg_type_support{};
    rosidl_service_type_support_t srv_type_support{};
    int timeout; // in ms (createTimer() converts to ns)
    int id = -1;
    bool is_service;
    void (*msg_init)(void *) = nullptr;
    void (*msg_fini)(void *) = nullptr;

public:
    GeneralTopic(char *name, size_t name_size, size_t msg_size, int timeout,
                 rosidl_message_type_support_t msg_type_support,
                 void (*msg_init)(void *) = nullptr,
                 void (*msg_fini)(void *) = nullptr);
    GeneralTopic(char *name, size_t name_size, size_t req_size, size_t res_size, int timeout, rosidl_service_type_support_t srv_type_support);
    ~GeneralTopic();

    // Topics are always stored and passed by pointer; a copy would share
    // the same msg buffer and double-free it in both destructors.
    GeneralTopic(const GeneralTopic &) = delete;
    GeneralTopic &operator=(const GeneralTopic &) = delete;

    int getID();
    int getTimeout();
    char* getName();
    void* getMsg();
    srv_msg* getService();
    rosidl_message_type_support_t getMsgTypeSupport();
    rosidl_service_type_support_t getSrvTypeSupport();
    bool isService();

    void setID(int id);
};

#endif // GENERALTOPIC_H
