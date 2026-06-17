#include "tasks.hpp"

#include "ahrs.hpp"
#include "application.hpp"
#include "dm8009p.hpp"
#include "dmmotorhandler.hpp"
#include "dji_m3508.hpp"
#include "djimotorhandler.hpp"
#include "messages.hpp"
#include "motor_layout.hpp"
#include "os.hpp"
#include "wheel_legged_controller.hpp"

namespace {

using HipMotor = devices::Dm8009p;
using WheelMotor = devices::DjiM3508;
using WheelLeggedApp = application::WheelLeggedController<HipMotor, WheelMotor>;

constexpr configs::WheelLeggedMotorLayout kLayout{};

alignas(8) uint8_t g_stack[6144]{};
os::Thread g_thread{};
os::Semaphore g_heartbeat_sem{};

WheelLeggedApp g_app{};

HipMotor g_left_joint1{{.bus = kLayout.left_joint1.bus,
                        .can_type = kLayout.left_joint1.can_type,
                        .can_id = kLayout.left_joint1.can_id}};
HipMotor g_left_joint4{{.bus = kLayout.left_joint4.bus,
                        .can_type = kLayout.left_joint4.can_type,
                        .can_id = kLayout.left_joint4.can_id}};
HipMotor g_right_joint1{{.bus = kLayout.right_joint1.bus,
                         .can_type = kLayout.right_joint1.can_type,
                         .can_id = kLayout.right_joint1.can_id}};
HipMotor g_right_joint4{{.bus = kLayout.right_joint4.bus,
                         .can_type = kLayout.right_joint4.can_type,
                         .can_id = kLayout.right_joint4.can_id}};
WheelMotor g_left_wheel{{.bus = kLayout.left_wheel.bus,
                         .can_type = kLayout.left_wheel.can_type,
                         .can_id = kLayout.left_wheel.can_id}};
WheelMotor g_right_wheel{{.bus = kLayout.right_wheel.bus,
                          .can_type = kLayout.right_wheel.can_type,
                          .can_id = kLayout.right_wheel.can_id}};

os::Topic* g_ahrs_topic = nullptr;
os::Topic* g_cmd_topic = nullptr;
os::Topic* g_wheel_legged_topic = nullptr;
os::Subscriber* g_ahrs_sub = nullptr;
os::Subscriber* g_cmd_sub = nullptr;

application::WheelLeggedInput make_input(const modules::MsgAhrs& ahrs, const modules::MsgCmd& cmd,
                                         bool imu_alive) {
  application::WheelLeggedInput input{};
  input.pitch = ahrs.pitch;
  input.dpitch = ahrs.gyro_p;
  input.yaw = ahrs.total_yaw;
  input.dyaw = ahrs.gyro_y;
  input.roll = ahrs.roll;
  input.gyro_r = ahrs.gyro_r;
  for (int i = 0; i < 4; ++i) {
    input.quaternion[i] = ahrs.quaternion[i];
  }
  for (int i = 0; i < 3; ++i) {
    input.accel[i] = ahrs.accel[i];
  }
  input.cmd_x = cmd.x;
  input.cmd_v = cmd.v;
  input.cmd_len = cmd.len;
  input.cmd_yaw = cmd.yaw;
  input.cmd_dyaw = cmd.dyaw;
  input.move = cmd.move;
  input.spin = cmd.spin;
  input.ifjump = cmd.ifjump;
  input.iffly = cmd.iffly;
  input.gostair = cmd.gostair;
  input.imu_alive = imu_alive;
  return input;
}

modules::MsgWheelLegged to_msg(const application::WheelLeggedOutput& out) {
  modules::MsgWheelLegged msg{};
  msg.N = out.N;
  msg.x = out.x;
  msg.v = out.v;
  msg.len = out.len;
  msg.pitch = out.pitch;
  msg.lalpha = out.lalpha;
  msg.ralpha = out.ralpha;
  msg.flying = out.flying;
  msg.normal = out.normal;
  msg.recovered = out.recovered;
  msg.stairing = out.stairing;
  msg.spinning = out.spinning;
  return msg;
}

void register_motors() {
  g_left_wheel.gear_box_ = kLayout.left_wheel.gear_box;
  g_right_wheel.gear_box_ = kLayout.right_wheel.gear_box;

  devices::DjiMotorHandler::instance().register_motor(&g_left_wheel);
  devices::DjiMotorHandler::instance().register_motor(&g_right_wheel);

  g_left_joint1.control_mode = devices::ActuatorMode::Mit;
  g_left_joint4.control_mode = devices::ActuatorMode::Mit;
  g_right_joint1.control_mode = devices::ActuatorMode::Mit;
  g_right_joint4.control_mode = devices::ActuatorMode::Mit;

  devices::DmMotorHandler::instance().register_motor(&g_left_joint4);
  devices::DmMotorHandler::instance().register_motor(&g_left_joint1);
  devices::DmMotorHandler::instance().register_motor(&g_right_joint4);
  devices::DmMotorHandler::instance().register_motor(&g_right_joint1);

  devices::DmMotorHandler::instance().enable_motor_block(&g_left_joint4);
  devices::DmMotorHandler::instance().enable_motor_block(&g_left_joint1);
  devices::DmMotorHandler::instance().enable_motor_block(&g_right_joint4);
  devices::DmMotorHandler::instance().enable_motor_block(&g_right_joint1);
}

void wheel_legged_thread(uint32_t) {
  register_motors();
  g_app.bind_motors(&g_left_joint1, &g_left_joint4, &g_left_wheel, &g_right_joint1,
                    &g_right_joint4, &g_right_wheel);

  g_ahrs_topic = os::find_topic("ahrs");
  g_cmd_topic = os::find_topic("cmd");
  if (g_ahrs_topic == nullptr) {
    g_ahrs_topic = os::create_topic("ahrs", sizeof(modules::MsgAhrs));
  }
  if (g_cmd_topic == nullptr) {
    g_cmd_topic = os::create_topic("cmd", sizeof(modules::MsgCmd));
  }
  g_wheel_legged_topic = os::create_topic("wheel_legged", sizeof(modules::MsgWheelLegged));
  g_ahrs_sub = os::subscribe_topic(g_ahrs_topic);
  g_cmd_sub = os::subscribe_topic(g_cmd_topic);

  modules::MsgAhrs ahrs{};
  modules::MsgCmd cmd{};

  for (;;) {
    os::subscriber_read(g_ahrs_sub, &ahrs);
    os::subscriber_read(g_cmd_sub, &cmd);

    const bool imu_alive =
        os::sem_take(modules::Ahrs::instance().heartbeat_sem(), os::Wait::NoWait) ==
        os::Status::Ok;

    const auto input = make_input(ahrs, cmd, imu_alive);
    g_app.update(input);

    if (g_app.output().request_motor_output) {
      devices::DmMotorHandler::instance().send_control_data();
      devices::DjiMotorHandler::instance().send_control_data();
    }

    const auto msg = to_msg(g_app.output());
    os::publish(g_wheel_legged_topic, &msg, sizeof(msg));
    os::sem_give(&g_heartbeat_sem);
    os::thread_sleep(1);
  }
}

}  // namespace

namespace tasks {

void start_wheel_legged_task() {
  os::sem_create(&g_heartbeat_sem, "wheel_legged", 0);
  os::thread_create(&g_thread, "wheel_legged", wheel_legged_thread, 0, g_stack, sizeof(g_stack),
                    5);
}

}  // namespace tasks
