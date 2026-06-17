#pragma once

#include <cstddef>
#include <cstdint>

namespace os {

enum class Status : uint8_t {
    Ok = 0,
    Error,
    Timeout,
    WouldBlock,
    NotFound,
    NotConfigured,
    InvalidArg,
};

enum class Wait : uint32_t {
    NoWait = 0,
    Forever = 0xFFFFFFFFu,
};

struct PublishOpts {
    bool block = true;
    bool from_isr = false;
};

struct Thread {
    static constexpr size_t kTxStorageSize = 200;
    alignas(8) uint8_t tx_storage[kTxStorageSize]{};
    void (*entry)(uint32_t) = nullptr;
    uint32_t user_arg = 0;
};

struct Semaphore {
    static constexpr size_t kStorageSize = 32;
    alignas(4) uint8_t storage[kStorageSize]{};
};

struct Mutex {
    static constexpr size_t kStorageSize = 64;
    alignas(8) uint8_t storage[kStorageSize]{};
};

struct BytePool {
    static constexpr size_t kStorageSize = 64;
    alignas(8) uint8_t storage[kStorageSize]{};
};

struct Topic;
struct Subscriber;

using ThreadEntry = void (*)(uint32_t arg);

Status init();

Status thread_create(Thread* thread, const char* name, ThreadEntry entry,
                     uint32_t arg, void* stack, size_t stack_size,
                     uint32_t priority);
void thread_sleep(uint32_t ticks);

Status sem_create(Semaphore* sem, const char* name, uint32_t initial_count);
Status sem_take(Semaphore* sem, Wait wait = Wait::Forever);
Status sem_give(Semaphore* sem);

Status mutex_create(Mutex* mutex, const char* name);
Status mutex_lock(Mutex* mutex, Wait wait = Wait::Forever);
Status mutex_unlock(Mutex* mutex);

Status byte_pool_create(BytePool* pool, const char* name, void* memory, size_t size);
void* byte_pool_alloc(size_t size);
void byte_pool_free(void* ptr);

uint32_t tick_get();
bool in_isr();

Topic* find_topic(const char* name);
Topic* create_topic(const char* name, size_t buffer_size = 256);
Subscriber* subscribe_topic(Topic* topic);
Status publish(Topic* topic, const void* data, size_t size, PublishOpts opts = {});
bool subscriber_available(Subscriber* sub);
Status subscriber_read(Subscriber* sub, void* buf);

} // namespace os
