#pragma once

namespace tasks {

void service_bootstrap();
void task_bootstrap();
void start_hardware_smoke_test_task();//TODO

void start_gimbal_control_task();
void start_vision_tx_task();
void start_wheel_legged_task();

}  // namespace tasks
