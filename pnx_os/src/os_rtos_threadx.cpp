#include "os.hpp"

#include "tx_api.h"

#include "stm32h7xx.h"
#include "os_rtos_c.h"

#include <cstring>

static_assert(sizeof(TX_MUTEX) <= OS_MUTEX_STORAGE_SIZE, "Increase OS_MUTEX_STORAGE_SIZE");

namespace {

TX_BYTE_POOL* g_msg_pool = nullptr;

TX_MUTEX* to_mutex(os_mutex_storage_t* m) {
    return reinterpret_cast<TX_MUTEX*>(m->data);
}

} // namespace

extern "C" void os_rtos_bind_msg_pool(void* pool) {
    g_msg_pool = static_cast<TX_BYTE_POOL*>(pool);
}

extern "C" int os_rtos_mutex_create(os_mutex_storage_t* mutex, const char* name) {
    if (mutex == nullptr || name == nullptr) {
        return OS_RTOS_ERROR;
    }
    return tx_mutex_create(to_mutex(mutex), const_cast<CHAR*>(name), TX_NO_INHERIT) == TX_SUCCESS
               ? OS_RTOS_OK
               : OS_RTOS_ERROR;
}

extern "C" int os_rtos_mutex_lock(os_mutex_storage_t* mutex) {
    return tx_mutex_get(to_mutex(mutex), TX_WAIT_FOREVER) == TX_SUCCESS ? OS_RTOS_OK
                                                                        : OS_RTOS_ERROR;
}

extern "C" int os_rtos_mutex_trylock(os_mutex_storage_t* mutex) {
    return tx_mutex_get(to_mutex(mutex), TX_NO_WAIT) == TX_SUCCESS ? OS_RTOS_OK : OS_RTOS_ERROR;
}

extern "C" int os_rtos_mutex_unlock(os_mutex_storage_t* mutex) {
    return tx_mutex_put(to_mutex(mutex)) == TX_SUCCESS ? OS_RTOS_OK : OS_RTOS_ERROR;
}

extern "C" int os_rtos_mutex_lock_isr(os_mutex_storage_t* mutex) {
    return tx_mutex_get(to_mutex(mutex), TX_NO_WAIT) == TX_SUCCESS ? OS_RTOS_OK : OS_RTOS_ERROR;
}

extern "C" int os_rtos_mutex_unlock_isr(os_mutex_storage_t* mutex) {
    return tx_mutex_put(to_mutex(mutex)) == TX_SUCCESS ? OS_RTOS_OK : OS_RTOS_ERROR;
}

extern "C" void os_rtos_mutex_delete(os_mutex_storage_t* mutex) {
    tx_mutex_delete(to_mutex(mutex));
}

extern "C" void os_rtos_thread_sleep(uint32_t ticks) {
    tx_thread_sleep(ticks);
}

extern "C" void os_rtos_time_get(os_time_t* time) {
    if (time != nullptr) {
        *time = tx_time_get();
    }
}

extern "C" void* os_rtos_byte_pool_alloc(size_t size) {
    if (g_msg_pool == nullptr || size == 0) {
        return nullptr;
    }
    void* address = nullptr;
    if (tx_byte_allocate(g_msg_pool, &address, size, TX_NO_WAIT) != TX_SUCCESS) {
        return nullptr;
    }
    return address;
}

extern "C" void os_rtos_byte_pool_free(void* ptr) {
    if (ptr != nullptr) {
        tx_byte_release(ptr);
    }
}

// ── C++ os:: API ──

#include "os.hpp"

namespace {

static_assert(sizeof(TX_THREAD) <= os::Thread::kTxStorageSize, "Thread storage too small");
static_assert(sizeof(TX_SEMAPHORE) <= os::Semaphore::kStorageSize, "Semaphore storage too small");
static_assert(sizeof(TX_MUTEX) <= os::Mutex::kStorageSize, "Mutex storage too small");
static_assert(sizeof(TX_BYTE_POOL) <= os::BytePool::kStorageSize, "BytePool storage too small");

TX_THREAD* to_thread(os::Thread* t) {
    return reinterpret_cast<TX_THREAD*>(t->tx_storage);
}

TX_SEMAPHORE* to_sem(os::Semaphore* s) {
    return reinterpret_cast<TX_SEMAPHORE*>(s->storage);
}

TX_MUTEX* to_mutex_cpp(os::Mutex* m) {
    return reinterpret_cast<TX_MUTEX*>(m->storage);
}

TX_BYTE_POOL* to_pool(os::BytePool* p) {
    return reinterpret_cast<TX_BYTE_POOL*>(p->storage);
}

void thread_trampoline(ULONG input) {
    auto* thread = reinterpret_cast<os::Thread*>(input);
    if (thread != nullptr && thread->entry != nullptr) {
        thread->entry(thread->user_arg);
    }
}

os::Status from_tx(UINT tx_status) {
    return tx_status == TX_SUCCESS ? os::Status::Ok : os::Status::Error;
}

} // namespace

namespace os {

Status thread_create(Thread* thread, const char* name, ThreadEntry entry, uint32_t arg,
                     void* stack, size_t stack_size, uint32_t priority) {
    if (thread == nullptr || name == nullptr || entry == nullptr || stack == nullptr ||
        stack_size == 0) {
        return Status::InvalidArg;
    }
    thread->entry = entry;
    thread->user_arg = arg;
    return from_tx(tx_thread_create(to_thread(thread), const_cast<CHAR*>(name), thread_trampoline,
                                    reinterpret_cast<ULONG>(thread), stack, stack_size, priority,
                                    priority, TX_NO_TIME_SLICE, TX_AUTO_START));
}

void thread_sleep(uint32_t ticks) {
    tx_thread_sleep(ticks);
}

Status sem_create(Semaphore* sem, const char* name, uint32_t initial_count) {
    if (sem == nullptr || name == nullptr) {
        return Status::InvalidArg;
    }
    return from_tx(
        tx_semaphore_create(to_sem(sem), const_cast<CHAR*>(name), initial_count));
}

Status sem_take(Semaphore* sem, Wait wait) {
    if (sem == nullptr) {
        return Status::InvalidArg;
    }
    ULONG ticks = (wait == Wait::Forever) ? TX_WAIT_FOREVER : static_cast<ULONG>(wait);
    UINT res = tx_semaphore_get(to_sem(sem), ticks);
    if (res == TX_SUCCESS) {
        return Status::Ok;
    }
    if (res == TX_NO_INSTANCE) {
        return Status::Timeout;
    }
    return Status::Error;
}

Status sem_give(Semaphore* sem) {
    if (sem == nullptr) {
        return Status::InvalidArg;
    }
    return from_tx(tx_semaphore_put(to_sem(sem)));
}

Status mutex_create(Mutex* mutex, const char* name) {
    if (mutex == nullptr || name == nullptr) {
        return Status::InvalidArg;
    }
    return from_tx(tx_mutex_create(to_mutex_cpp(mutex), const_cast<CHAR*>(name), TX_NO_INHERIT));
}

Status mutex_lock(Mutex* mutex, Wait wait) {
    if (mutex == nullptr) {
        return Status::InvalidArg;
    }
    ULONG ticks = (wait == Wait::Forever) ? TX_WAIT_FOREVER : static_cast<ULONG>(wait);
    return from_tx(tx_mutex_get(to_mutex_cpp(mutex), ticks));
}

Status mutex_unlock(Mutex* mutex) {
    if (mutex == nullptr) {
        return Status::InvalidArg;
    }
    return from_tx(tx_mutex_put(to_mutex_cpp(mutex)));
}

Status byte_pool_create(BytePool* pool, const char* name, void* memory, size_t size) {
    if (pool == nullptr || name == nullptr || memory == nullptr || size == 0) {
        return Status::InvalidArg;
    }
    return from_tx(tx_byte_pool_create(to_pool(pool), const_cast<CHAR*>(name), memory,
                                       static_cast<ULONG>(size)));
}

void* byte_pool_alloc(size_t size) {
    return os_rtos_byte_pool_alloc(size);
}

void byte_pool_free(void* ptr) {
    os_rtos_byte_pool_free(ptr);
}

uint32_t tick_get() {
    return tx_time_get();
}

bool in_isr() {
    return (__get_IPSR() != 0U);
}

} // namespace os
