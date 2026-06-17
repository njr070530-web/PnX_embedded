#include "tasks.hpp"

#include "ahrs.hpp"
#include "bsp.hpp"
#include "os.hpp"
#include "usb_gateway.h"
#include "vt03_remoter.hpp"
#include "dr16_remoter.hpp"

namespace tasks {

void register_usb_messages();

void service_bootstrap() {
  os::init();
  bsp::init();

  pnx_usb_gateway_init();
  register_usb_messages();

  modules::Ahrs::instance().init();
  modules::Dr16Remoter::instance().init();//TODO:Vt03Remoter
}

}  // namespace tasks
