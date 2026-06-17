#include "vision_tx_builder.hpp"

namespace application {

modules::MsgVisionTx VisionTxBuilder::build(const modules::MsgAhrs& ahrs,
                                            const modules::MsgCmd& cmd,
                                            uint8_t team_color) const {
  modules::MsgVisionTx tx{};
  tx.header = 0x5A;
  tx.detect_color = static_cast<uint8_t>(1 - (team_color & 0x01U));
  tx.reset_tracker = 0;
  tx.set_target = cmd.aim_rune ? static_cast<uint8_t>(0x08) : static_cast<uint8_t>(0x00);
  tx.q1 = ahrs.quaternion[0];
  tx.q2 = ahrs.quaternion[1];
  tx.q3 = ahrs.quaternion[2];
  tx.q4 = ahrs.quaternion[3];
  tx.gyro_yaw = ahrs.gyro_y;
  tx.gyro_pitch = ahrs.gyro_p;
  tx.checksum = 0;
  return tx;
}

}  // namespace application
