#include "ahrs.hpp"
#include "bsp_can.hpp"
#include "bsp_usart.hpp"
#include "dji_gm6020.hpp"
#include "djimotorhandler.hpp"
#include "messages.hpp"
#include "motor_layout.hpp"
#include "os.hpp"
#include "usart.h"

#include <cstdio>
#include <cstring>

//HINT:debug
modules::MsgAhrs debug_ahrs{};
modules::MsgRemoter debug_remoter{};

extern "C" volatile uint16_t debug_dr16_ch0;
extern "C" volatile uint16_t debug_dr16_ch1;
extern "C" volatile uint16_t debug_dr16_ch2;
extern "C" volatile uint16_t debug_dr16_ch3;
extern "C" volatile uint16_t debug_dr16_s1;
extern "C" volatile uint16_t debug_dr16_s2;
extern "C" volatile uint32_t debug_dr16_rx_count;
extern "C" volatile uint32_t debug_dr16_timeout_count;
extern "C" volatile uint32_t debug_dr16_last_rx_size;

namespace {
alignas(8) uint8_t g_stack[4096]{};
os::Thread g_thread{};

uint32_t g_can_rx_count = 0;
[[maybe_unused]] uint8_t g_uart_rx[64]{};

devices::DjiGm6020 g_motor{{
    .bus = bsp::CanBus::Bus1,
    .can_type = bsp::CanType::Classic,
    .can_id = 0x206,
}};

void uart_print(const char* s) {
  auto* data = const_cast<uint8_t*>(reinterpret_cast<const uint8_t*>(s));
  HAL_UART_Transmit(&huart1, data, static_cast<uint16_t>(std::strlen(s)), 100);
}

[[maybe_unused]] void can_rx_cb(bsp::CanBus, uint32_t id, const uint8_t*, uint8_t len, void*) {
  ++g_can_rx_count;
  char buf[64];
  std::snprintf(buf, sizeof(buf), "CAN rx id=0x%03lx len=%u cnt=%lu\r\n",
                static_cast<unsigned long>(id), len,
                static_cast<unsigned long>(g_can_rx_count));
  uart_print(buf);
}

void smoke_thread(uint32_t) {
  uart_print("\r\n[smoke] start\r\n");

  // H7 DMA cannot access the current DTCMRAM-backed test buffers reliably.
  // Keep RX disabled here until the buffer is placed in DMA-accessible SRAM.
  // bsp::usart_start_rx_to_idle(bsp::UartPort::Usart1, g_uart_rx, sizeof(g_uart_rx),
  //                             nullptr, nullptr, nullptr);

  // Keep this bring-up step focused on UART text output. Re-enable CAN below
  // when testing the bus separately.
  bsp::can_init(bsp::CanBus::Bus1, bsp::CanType::Classic);
  bsp::can_register_rx_callback(bsp::CanBus::Bus1, can_rx_cb, nullptr);

  devices::DjiMotorHandler::instance().register_motor(&g_motor);
  g_motor.gear_box_ = devices::GearBox::None;
  g_motor.speed_pid_.tuning(500.0f, 0.0f, 0.0f);
  g_motor.speed_set = 3.0f;
  g_motor.max_current = 3000;
  g_motor.control_mode = devices::ActuatorMode::Speed;

  os::Topic* ahrs_topic = os::find_topic("ahrs");

  os::Topic* remoter_topic = os::find_topic("remoter");
  os::Subscriber* ahrs_sub = ahrs_topic ? os::subscribe_topic(ahrs_topic) : nullptr;
  os::Subscriber* remoter_sub = remoter_topic ? os::subscribe_topic(remoter_topic) : nullptr;

  modules::MsgAhrs ahrs{};
  modules::MsgRemoter remoter{};

  uint32_t tick = 0;

  for (;;) {
    const bool print_now = (tick % 500U) == 0U;
    if (print_now) {
      uint8_t can_tx[8] = {0x11, 0x22, 0x33, 0x44, 0, 0, 0, 0};
      bsp::can_transmit(bsp::CanBus::Bus1, 0x123, can_tx, 8);
    }

    const bool ahrs_read_ok =
        ahrs_sub != nullptr && os::subscriber_read(ahrs_sub, &ahrs) == os::Status::Ok;
    const bool remoter_read_ok =
        remoter_sub != nullptr && os::subscriber_read(remoter_sub, &remoter) == os::Status::Ok;

    memcpy(&debug_ahrs, &ahrs, sizeof(debug_ahrs));
    memcpy(&debug_remoter, &remoter, sizeof(debug_remoter));

    devices::DjiMotorHandler::instance().send_control_data();
    const bool motor_online = g_motor.alive_check() == devices::State::Online;

    if (print_now) {
      char buf[320];
      std::snprintf(buf, sizeof(buf),
                    "[%lu] can=%lu ahrs=%u/%u imu_rpy=%ld,%ld,%ld rem=%u/%u off=%u ctrl=%u lx=%ld ly=%ld rx=%ld ry=%ld raw=%u,%u,%u,%u sw=%u,%u drx=%lu dto=%lu dsz=%lu motor=%u spd=%ld cur=%d\r\n",
                    static_cast<unsigned long>(tick),
                    static_cast<unsigned long>(g_can_rx_count),
                    ahrs_sub != nullptr ? 1u : 0u,
                    ahrs_read_ok ? 1u : 0u,
                    static_cast<long>(ahrs.roll * 1000),
                    static_cast<long>(ahrs.pitch * 1000),
                    static_cast<long>(ahrs.yaw * 1000),
                    remoter_sub != nullptr ? 1u : 0u,
                    remoter_read_ok ? 1u : 0u,
                    remoter.offline ? 1u : 0u,
                    static_cast<unsigned>(remoter.ctrl_sw),
                    static_cast<long>(remoter.left_x * 1000),
                    static_cast<long>(remoter.left_y * 1000),
                    static_cast<long>(remoter.right_x * 1000),
                    static_cast<long>(remoter.right_y * 1000),
                    static_cast<unsigned>(debug_dr16_ch0),
                    static_cast<unsigned>(debug_dr16_ch1),
                    static_cast<unsigned>(debug_dr16_ch2),
                    static_cast<unsigned>(debug_dr16_ch3),
                    static_cast<unsigned>(debug_dr16_s1),
                    static_cast<unsigned>(debug_dr16_s2),
                    static_cast<unsigned long>(debug_dr16_rx_count),
                    static_cast<unsigned long>(debug_dr16_timeout_count),
                    static_cast<unsigned long>(debug_dr16_last_rx_size),
                    motor_online ? 1u : 0u,
                    static_cast<long>(g_motor.feedback.speed_fdb * 1000),
                    static_cast<int>(g_motor.current_set));
      uart_print(buf);
    }

    ++tick;
    os::thread_sleep(1);
  }
}
}  // namespace

namespace tasks {
void start_hardware_smoke_test_task() {
  os::thread_create(&g_thread, "hw_smoke", smoke_thread, 0,
                    g_stack, sizeof(g_stack), 8);
}
}  // namespace tasks
