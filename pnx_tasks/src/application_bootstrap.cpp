#include "application_bootstrap.h"

#include "tasks.hpp"

extern "C" void pnx_application_bootstrap(void) {
  tasks::service_bootstrap();
  tasks::task_bootstrap();
}
