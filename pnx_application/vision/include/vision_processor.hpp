#pragma once

#include "gimbal_types.hpp"
#include "messages.hpp"

namespace application {

class VisionProcessor {
 public:
  VisionInput process(const modules::MsgVisionRx& rx) const;
};

}  // namespace application
