#pragma once

#include "bsp_can.hpp"
#include "motor.hpp"

namespace configs {

struct HipMotorLayout {
  bsp::CanBus bus = bsp::CanBus::Bus1;
  bsp::CanType can_type = bsp::CanType::FD;
  uint32_t can_id = 0;
};

struct WheelMotorLayout {
  bsp::CanBus bus = bsp::CanBus::Bus2;
  bsp::CanType can_type = bsp::CanType::Classic;
  uint32_t can_id = 0;
  devices::GearBox gear_box = devices::GearBox::XRoll;
};

struct WheelLeggedMotorLayout {
  HipMotorLayout left_joint1{.bus = bsp::CanBus::Bus1, .can_id = 0x02};
  HipMotorLayout left_joint4{.bus = bsp::CanBus::Bus1, .can_id = 0x01};
  HipMotorLayout right_joint1{.bus = bsp::CanBus::Bus1, .can_id = 0x04};
  HipMotorLayout right_joint4{.bus = bsp::CanBus::Bus1, .can_id = 0x03};
  WheelMotorLayout left_wheel{.bus = bsp::CanBus::Bus2, .can_id = 0x201};
  WheelMotorLayout right_wheel{.bus = bsp::CanBus::Bus2, .can_id = 0x202};
};

struct GimbalMotorLayout {
  WheelMotorLayout pitch{.bus = bsp::CanBus::Bus1, .can_id = 0x205,
                         .gear_box = devices::GearBox::None};
  WheelMotorLayout left_fric{.bus = bsp::CanBus::Bus1, .can_id = 0x201,
                             .gear_box = devices::GearBox::None};
  WheelMotorLayout right_fric{.bus = bsp::CanBus::Bus1, .can_id = 0x202,
                              .gear_box = devices::GearBox::None};
};

}  // namespace configs
