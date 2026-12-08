#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace rcs_location {

struct FieldPose {
  double x;    // m, field frame
  double y;    // m, field frame
  double yaw;  // rad, counterclockwise about +Z
};

class FieldPoseDecoder {
 public:
  std::vector<FieldPose> consume(const std::uint8_t *bytes, std::size_t size);
  void reset() { pending_.clear(); }

 private:
  std::vector<std::uint8_t> pending_;
};

}  // namespace rcs_location
