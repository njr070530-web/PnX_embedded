#include "tasks.hpp"

#include "messages.hpp"
#include "usb_gateway.h"

namespace tasks {

namespace {

static const UsbMessageDesc kVisionRx{
    .topic_name = "visionrx",
    .wire_size = sizeof(modules::MsgVisionRx),
    .rx_header = 0xA5,
    .tx_header = 0,
    .use_crc16 = 1,
    .direction = PNX_USB_MSG_RX,
};

static const UsbMessageDesc kVisionTx{
    .topic_name = "visiontx",
    .wire_size = sizeof(modules::MsgVisionTx),
    .rx_header = 0,
    .tx_header = 0x5A,
    .use_crc16 = 1,
    .direction = PNX_USB_MSG_TX,
};

}  // namespace

void register_usb_messages() {
  pnx_usb_gateway_register(&kVisionRx);
  pnx_usb_gateway_register(&kVisionTx);
}

}  // namespace tasks
