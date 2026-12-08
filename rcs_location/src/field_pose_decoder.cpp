#include "rcs_location/field_pose_decoder.hpp"

#include <algorithm>
#include <array>

namespace rcs_location {
namespace {

constexpr std::array<std::uint8_t, 2> kPrefix{0x39, 0x99};
constexpr std::uint8_t kTail = 0xff;
constexpr std::size_t kFrameSize = 10;
constexpr double kRadiansPerCentidegree = 3.14159265358979323846 / 18000.0;

int signed_le16(const std::uint8_t *bytes) {
  const int value = bytes[0] | (static_cast<int>(bytes[1]) << 8);
  return value >= 0x8000 ? value - 0x10000 : value;
}

bool valid_frame(const std::uint8_t *frame) {
  std::uint8_t checksum = 0;
  for (std::size_t i = 1; i < 8; ++i) {
    checksum ^= frame[i];
  }
  return frame[8] == checksum && frame[9] == kTail;
}

}  // namespace

std::vector<FieldPose> FieldPoseDecoder::consume(const std::uint8_t *bytes, std::size_t size) {
  pending_.insert(pending_.end(), bytes, bytes + size);
  std::vector<FieldPose> poses;
  auto cursor = pending_.cbegin();
  const auto end = pending_.cend();
  while (cursor != end) {
    const auto start = std::search(cursor, end, kPrefix.begin(), kPrefix.end());
    if (start == end) {
      // Keep a trailing header byte in case the function code arrives on the next read.
      cursor = pending_.back() == kPrefix.front() ? end - 1 : end;
      break;
    }
    cursor = start;
    if (end - cursor < static_cast<std::ptrdiff_t>(kFrameSize)) {
      break;
    }
    const auto *frame = &*cursor;
    const int heading = signed_le16(frame + 6);
    if (!valid_frame(frame) || heading < -18000 || heading > 18000) {
      ++cursor;
      continue;
    }
    poses.push_back({signed_le16(frame + 2) / 1000.0,
                     signed_le16(frame + 4) / 1000.0,
                     heading * kRadiansPerCentidegree});
    cursor += kFrameSize;
  }
  pending_.erase(pending_.cbegin(), cursor);
  return poses;
}

}  // namespace rcs_location
