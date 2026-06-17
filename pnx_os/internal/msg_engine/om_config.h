#pragma once

#include "os_rtos_c.h"

#define OM_DEBUG (1)
#define OM_USE_USER_MALLOC (1)

void* user_malloc(size_t size);

#if OM_USE_USER_MALLOC
#define om_malloc user_malloc
#define om_free os_rtos_byte_pool_free
#endif

#define om_delay_ms(arg) os_rtos_thread_sleep(arg)

#define om_mutex_t os_mutex_storage_t
#define om_mutex_init(arg, name) os_rtos_mutex_create((arg), (name))
#define om_mutex_lock(arg) \
    (os_rtos_mutex_lock((arg)) == OS_RTOS_OK ? OM_OK : OM_ERROR)
#define om_mutex_trylock(arg) \
    (os_rtos_mutex_trylock((arg)) == OS_RTOS_OK ? OM_OK : OM_ERROR)
#define om_mutex_unlock(arg) \
    (os_rtos_mutex_unlock((arg)) == OS_RTOS_OK ? OM_OK : OM_ERROR)
#define om_mutex_lock_isr(arg) \
    (os_rtos_mutex_lock_isr((arg)) == OS_RTOS_OK ? OM_OK : OM_ERROR)
#define om_mutex_unlock_isr(arg) \
    (os_rtos_mutex_unlock_isr((arg)) == OS_RTOS_OK ? OM_OK : OM_ERROR)
#define om_mutex_delete(arg) os_rtos_mutex_delete((arg))

#define OM_TIME (1)

#if OM_TIME
#define om_time_t os_time_t
#define om_time_get(_time) os_rtos_time_get(_time)
#endif

#define OM_LOG_OUTPUT (1)

#if OM_LOG_OUTPUT
#define OM_LOG_COLORFUL (1)
#define OM_LOG_MAX_LEN (60)
#define OM_LOG_LEVEL (1)
#endif

#define OM_TOPIC_MAX_NAME_LEN (15)
