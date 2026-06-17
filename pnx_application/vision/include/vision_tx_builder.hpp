#pragma once

#include "messages.hpp"

namespace application {

class VisionTxBuilder {
 public:
  modules::MsgVisionTx build(const modules::MsgAhrs& ahrs, const modules::MsgCmd& cmd,
                             uint8_t team_color) const;
};

}  // namespace application
