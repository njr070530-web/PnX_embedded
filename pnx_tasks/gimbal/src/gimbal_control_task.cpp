#include "tasks.hpp"

#include "ahrs.hpp"
#include "application.hpp"
#include "dji_gm6020.hpp"
#include "dji_m3508.hpp"
#include "djimotorhandler.hpp"
#include "gimbal_control.hpp"
#include "messages.hpp"
#include "motor_layout.hpp"
#include "os.hpp"
#include "vision_processor.hpp"

namespace {

using PitchMotor = devices::DjiGm6020;
using FrictionMotor = devices::DjiM3508;
using GimbalApp = application::GimbalControl<PitchMotor, FrictionMotor>;

constexpr configs::GimbalMotorLayout kGimbalLayout{};

alignas(8) uint8_t g_stack[4096]{};
os::Thread g_thread{};
os::Semaphore g_heartbeat_sem{};

GimbalApp g_app{};
application::VisionProcessor g_vision_processor{};

PitchMotor g_pitch{{.bus = kGimbalLayout.pitch.bus,
                    .can_type = kGimbalLayout.pitch.can_type,
                    .can_id = kGimbalLayout.pitch.can_id}};
FrictionMotor g_left_fric{{.bus = kGimbalLayout.left_fric.bus,
                           .can_type = kGimbalLayout.left_fric.can_type,
                           .can_id = kGimbalLayout.left_fric.can_id}};
FrictionMotor g_right_fric{{.bus = kGimbalLayout.right_fric.bus,
                            .can_type = kGimbalLayout.right_fric.can_type,
                            .can_id = kGimbalLayout.right_fric.can_id}};

os::Topic* g_ahrs_topic = nullptr;
os::Topic* g_cmd_topic = nullptr;
os::Topic* g_visionrx_topic = nullptr;
os::Topic* g_motor_topic = nullptr;
os::Subscriber* g_ahrs_sub = nullptr;//HINT
os::Subscriber* g_cmd_sub = nullptr;
os::Subscriber* g_visionrx_sub = nullptr;

application::GimbalInput make_input(const modules::MsgAhrs& ahrs, const modules::MsgCmd& cmd,
                                    const application::VisionInput& vision, bool imu_alive) {
  application::GimbalInput input{};
  input.ahrs.roll = ahrs.roll;
  input.ahrs.pitch = ahrs.pitch;
  input.ahrs.yaw = ahrs.yaw;
  input.ahrs.total_yaw = ahrs.total_yaw;
  input.ahrs.gyro_r = ahrs.gyro_r;
  input.ahrs.gyro_p = ahrs.gyro_p;
  input.ahrs.gyro_y = ahrs.gyro_y;

  input.cmd.dyaw = cmd.dyaw;
  input.cmd.dpitch = cmd.dpitch;
  input.cmd.move = cmd.move;
  input.cmd.shoot = cmd.shoot;
  input.cmd.fire = cmd.fire;
  input.cmd.auto_aim = cmd.auto_aim;
  input.cmd.auto_shoot = cmd.auto_shoot;
  input.cmd.shoot_check = cmd.shoot_check;
  input.cmd.aim_rune = cmd.aim_rune;
  input.cmd.ifturn = cmd.ifturn;
  input.cmd.ifreverse = cmd.ifreverse;
  input.cmd.ifgimbalonly = cmd.ifgimbalonly;
  input.cmd.bullet_freq = cmd.bullet_freq == modules::BulletFreq::Low
                              ? application::BulletFreq::Low
                              : application::BulletFreq::High;
  input.vision = vision;
  input.imu_alive = imu_alive;
  return input;
}

void register_motors() {
  g_pitch.gear_box_ = kGimbalLayout.pitch.gear_box;
  g_left_fric.gear_box_ = kGimbalLayout.left_fric.gear_box;
  g_right_fric.gear_box_ = kGimbalLayout.right_fric.gear_box;

  devices::DjiMotorHandler::instance().register_motor(&g_pitch);
  devices::DjiMotorHandler::instance().register_motor(&g_left_fric);
  devices::DjiMotorHandler::instance().register_motor(&g_right_fric);
}

void gimbal_control_thread(uint32_t) {
  register_motors();
  g_app.bind(&g_pitch, &g_left_fric, &g_right_fric);

  g_ahrs_topic = os::find_topic("ahrs");
  g_cmd_topic = os::find_topic("cmd");
  if (g_ahrs_topic == nullptr) {
    g_ahrs_topic = os::create_topic("ahrs", sizeof(modules::MsgAhrs));
  }
  if (g_cmd_topic == nullptr) {
    g_cmd_topic = os::create_topic("cmd", sizeof(modules::MsgCmd));
  }
  g_motor_topic = os::create_topic("motor", sizeof(modules::MsgMotor));
  g_visionrx_topic = os::find_topic("visionrx");
  if (g_visionrx_topic == nullptr) {
    g_visionrx_topic = os::create_topic("visionrx", sizeof(modules::MsgVisionRx));
  }
  g_ahrs_sub = os::subscribe_topic(g_ahrs_topic);
  g_cmd_sub = os::subscribe_topic(g_cmd_topic);
  g_visionrx_sub = os::subscribe_topic(g_visionrx_topic);

  modules::MsgAhrs ahrs{};
  modules::MsgCmd cmd{};
  modules::MsgVisionRx vision_rx{};

  for (;;) {
    os::subscriber_read(g_ahrs_sub, &ahrs);
    os::subscriber_read(g_cmd_sub, &cmd);
    os::subscriber_read(g_visionrx_sub, &vision_rx);

    const bool imu_alive =
        os::sem_take(modules::Ahrs::instance().heartbeat_sem(), os::Wait::NoWait) ==
        os::Status::Ok;

    const auto vision = g_vision_processor.process(vision_rx);
    const auto input = make_input(ahrs, cmd, vision, imu_alive);
    g_app.update(input);
    g_app.apply_output();

    modules::MsgMotor motor_msg{};
    motor_msg.yaw_current = g_app.output().yaw_current;
    motor_msg.trigger_speed = g_app.output().trigger_speed;
    os::publish(g_motor_topic, &motor_msg, sizeof(motor_msg));

    os::sem_give(&g_heartbeat_sem);
    os::thread_sleep(1);
  }
}

}  // namespace

namespace tasks {

void start_gimbal_control_task() {
  os::sem_create(&g_heartbeat_sem, "gimbal_ctrl", 0);
  os::thread_create(&g_thread, "gimbal_ctrl", gimbal_control_thread, 0, g_stack,
                    sizeof(g_stack), 1);
}

}  // namespace tasks
