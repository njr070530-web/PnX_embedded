#include "tasks.hpp"

#include "ahrs.hpp"
#include "messages.hpp"
#include "os.hpp"
#include "vision_tx_builder.hpp"

namespace {

alignas(8) uint8_t g_stack[2048]{};
os::Thread g_thread{};

os::Topic* g_ahrs_topic = nullptr;
os::Topic* g_cmd_topic = nullptr;
os::Topic* g_visiontx_topic = nullptr;
os::Subscriber* g_ahrs_sub = nullptr;
os::Subscriber* g_cmd_sub = nullptr;

application::VisionTxBuilder g_builder{};

void vision_tx_thread(uint32_t) {
  g_ahrs_topic = os::find_topic("ahrs");
  g_cmd_topic = os::find_topic("cmd");
  if (g_ahrs_topic == nullptr) {
    g_ahrs_topic = os::create_topic("ahrs", sizeof(modules::MsgAhrs));
  }
  if (g_cmd_topic == nullptr) {
    g_cmd_topic = os::create_topic("cmd", sizeof(modules::MsgCmd));
  }
  g_visiontx_topic = os::find_topic("visiontx");
  if (g_visiontx_topic == nullptr) {
    g_visiontx_topic = os::create_topic("visiontx", sizeof(modules::MsgVisionTx));
  }

  g_ahrs_sub = os::subscribe_topic(g_ahrs_topic);
  g_cmd_sub = os::subscribe_topic(g_cmd_topic);

  modules::MsgAhrs ahrs{};
  modules::MsgCmd cmd{};

  for (;;) {
    os::subscriber_read(g_ahrs_sub, &ahrs);
    os::subscriber_read(g_cmd_sub, &cmd);

    const auto tx = g_builder.build(ahrs, cmd, 0);
    os::publish(g_visiontx_topic, &tx, sizeof(tx));
    os::thread_sleep(2);
  }
}

}  // namespace

namespace tasks {

void start_vision_tx_task() {
  os::thread_create(&g_thread, "vision_tx", vision_tx_thread, 0, g_stack, sizeof(g_stack), 6);
}

}  // namespace tasks
