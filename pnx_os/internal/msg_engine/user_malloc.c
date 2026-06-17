#include "om_config.h"

void* user_malloc(size_t size) {
    return os_rtos_byte_pool_alloc(size);
}
