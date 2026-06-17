#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OS_MUTEX_STORAGE_SIZE 64

typedef struct {
    uint8_t data[OS_MUTEX_STORAGE_SIZE];
} os_mutex_storage_t;

typedef uint32_t os_time_t;

#define OS_RTOS_OK 0
#define OS_RTOS_ERROR 1

void os_rtos_bind_msg_pool(void* pool);

int os_rtos_mutex_create(os_mutex_storage_t* mutex, const char* name);
int os_rtos_mutex_lock(os_mutex_storage_t* mutex);
int os_rtos_mutex_trylock(os_mutex_storage_t* mutex);
int os_rtos_mutex_unlock(os_mutex_storage_t* mutex);
int os_rtos_mutex_lock_isr(os_mutex_storage_t* mutex);
int os_rtos_mutex_unlock_isr(os_mutex_storage_t* mutex);
void os_rtos_mutex_delete(os_mutex_storage_t* mutex);

void os_rtos_thread_sleep(uint32_t ticks);
void os_rtos_time_get(os_time_t* time);

void* os_rtos_byte_pool_alloc(size_t size);
void os_rtos_byte_pool_free(void* ptr);

#ifdef __cplusplus
}
#endif
