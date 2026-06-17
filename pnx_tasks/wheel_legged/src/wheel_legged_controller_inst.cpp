#include "wheel_legged_controller_impl.hpp"

#include "dji_m3508.hpp"
#include "dm8009p.hpp"

namespace {

using HipMotor = devices::Dm8009p;
using WheelMotor = devices::DjiM3508;

}  // namespace

template class application::WheelLeggedController<HipMotor, WheelMotor>;
