#include "tasks.hpp"

namespace tasks {

void task_bootstrap() {
  // start_gimbal_control_task();
  // start_vision_tx_task();
  // start_wheel_legged_task();
  start_hardware_smoke_test_task();//TODO
}

}  // namespace tasks
