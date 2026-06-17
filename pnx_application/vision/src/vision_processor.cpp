#include "vision_processor.hpp"

#include "crc.hpp"

#include <cmath>

namespace application {

VisionInput VisionProcessor::process(const modules::MsgVisionRx& rx) const {
  VisionInput out{};

  if (rx.header != 0xA5) {
    return out;
  }
  if (crc::verify_crc16_checksum(reinterpret_cast<const uint8_t*>(&rx), sizeof(rx)) != 0) {
    return out;
  }
  if (std::isnan(rx.yaw) || std::isnan(rx.yaw_vel) || std::isnan(rx.yaw_acc) ||
      std::isnan(rx.pitch) || std::isnan(rx.pitch_vel) || std::isnan(rx.pitch_acc)) {
    return out;
  }

  out.yaw = rx.yaw;
  out.pitch = rx.pitch;
  out.tracking = rx.tracking != 0;
  out.fire = rx.fire != 0;
  out.valid = true;
  return out;
}

}  // namespace application
