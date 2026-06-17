#include "os.hpp"

#include "os_config.hpp"
#include "os_rtos_c.h"

#include <climits>
#include <cstdint>

extern "C" {
#include "om.h"
}

extern "C" void os_rtos_bind_msg_pool(void* pool);

namespace {

alignas(8) uint8_t g_msg_pool_buf[OS_MSG_POOL_SIZE];
os::BytePool g_msg_pool;

} // namespace

namespace os {

struct Topic {
    ::om_topic_t* handle = nullptr;
};

struct Subscriber {
    ::om_suber_t* handle = nullptr;
};

Status init() {
    if (byte_pool_create(&g_msg_pool, "MsgPool", g_msg_pool_buf, sizeof(g_msg_pool_buf)) !=
        Status::Ok) {
        return Status::Error;
    }
    os_rtos_bind_msg_pool(g_msg_pool.storage);
    return (::om_init() == OM_OK) ? Status::Ok : Status::Error;
}

Topic* find_topic(const char* name) {
    if (name == nullptr) {
        return nullptr;
    }
    ::om_topic_t* topic = ::om_find_topic(name, 0);
    if (topic == nullptr) {
        return nullptr;
    }
    auto* wrapper = static_cast<Topic*>(byte_pool_alloc(sizeof(Topic)));
    if (wrapper == nullptr) {
        return nullptr;
    }
    wrapper->handle = topic;
    return wrapper;
}

Topic* create_topic(const char* name, size_t buffer_size) {
    if (name == nullptr || buffer_size == 0) {
        return nullptr;
    }
    ::om_topic_t* topic = ::om_find_topic(name, 0);
    if (topic != nullptr) {
        auto* wrapper = static_cast<Topic*>(byte_pool_alloc(sizeof(Topic)));
        if (wrapper == nullptr) {
            return nullptr;
        }
        wrapper->handle = topic;
        return wrapper;
    }
    topic = ::om_create_topic(const_cast<char*>(name), static_cast<uint32_t>(buffer_size));
    if (topic == nullptr) {
        return nullptr;
    }
    if (::om_add_topic(topic) != OM_OK) {
        return nullptr;
    }
    auto* wrapper = static_cast<Topic*>(byte_pool_alloc(sizeof(Topic)));
    if (wrapper == nullptr) {
        return nullptr;
    }
    wrapper->handle = topic;
    return wrapper;
}

Subscriber* subscribe_topic(Topic* topic) {
    if (topic == nullptr || topic->handle == nullptr) {
        return nullptr;
    }
    ::om_suber_t* sub = ::om_subscribe(topic->handle);
    if (sub == nullptr) {
        return nullptr;
    }
    auto* wrapper = static_cast<Subscriber*>(byte_pool_alloc(sizeof(Subscriber)));
    if (wrapper == nullptr) {
        return nullptr;
    }
    wrapper->handle = sub;
    return wrapper;
}

Status publish(Topic* topic, const void* data, size_t size, PublishOpts opts) {
    if (topic == nullptr || topic->handle == nullptr || data == nullptr || size == 0) {
        return Status::InvalidArg;
    }
    return (::om_publish(topic->handle, const_cast<void*>(data), static_cast<uint32_t>(size),
                         opts.block, opts.from_isr) == OM_OK)
               ? Status::Ok
               : Status::Error;
}

bool subscriber_available(Subscriber* sub) {
    if (sub == nullptr || sub->handle == nullptr) {
        return false;
    }
    return ::om_suber_available(sub->handle);
}

Status subscriber_read(Subscriber* sub, void* buf) {
    if (sub == nullptr || sub->handle == nullptr || buf == nullptr) {
        return Status::InvalidArg;
    }
    return (::om_suber_export(sub->handle, buf, in_isr()) == OM_OK) ? Status::Ok : Status::Error;
}

} // namespace os
