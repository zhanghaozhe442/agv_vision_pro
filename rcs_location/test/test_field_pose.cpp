#include "rcs_location/field_pose_decoder.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::array<std::uint8_t, 10> kPositive{0x39, 0x99, 0xe2, 0x04, 0x0c, 0xfe, 0x28, 0x23, 0x86, 0xff};
constexpr std::array<std::uint8_t, 10> kNegative{0x39, 0x99, 0x00, 0x80, 0xff, 0x7f, 0x6c, 0xee, 0x1b, 0xff};
constexpr std::array<std::uint8_t, 10> kInvalidYaw{0x39, 0x99, 0x00, 0x00, 0x00, 0x00, 0x51, 0x46, 0x8e, 0xff};

void check(bool condition, const char *description) {
  if (!condition) {
    throw std::runtime_error(description);
  }
}

bool near(double actual, double expected) {
  return std::abs(actual - expected) < 1e-9;
}

}  // namespace

int main() {
  try {
    for (std::size_t split = 1; split < kPositive.size(); ++split) {
      rcs_location::FieldPoseDecoder decoder;
      check(decoder.consume(kPositive.data(), split).empty(), "partial frame ignored");
      const auto poses = decoder.consume(kPositive.data() + split, kPositive.size() - split);
      check(poses.size() == 1, "split frame recovered");
      check(near(poses[0].x, 1.25) && near(poses[0].y, -0.5) && near(poses[0].yaw, kPi / 2),
            "field position and positive CCW heading");
    }

    rcs_location::FieldPoseDecoder decoder;
    auto bad_checksum = kPositive;
    bad_checksum[8] ^= 0x01;
    auto bad_tail = kPositive;
    bad_tail[9] = 0x00;
    std::vector<std::uint8_t> stream{0x39, 0x66, 0x39};
    for (const auto &frame : {bad_checksum, bad_tail, kInvalidYaw, kNegative, kPositive}) {
      stream.insert(stream.end(), frame.begin(), frame.end());
    }
    const auto poses = decoder.consume(stream.data(), stream.size());
    check(poses.size() == 2, "bad frames rejected and consecutive good frames decoded");
    check(near(poses[0].x, -32.768) && near(poses[0].y, 32.767) && near(poses[0].yaw, -kPi / 4),
          "signed little-endian positions and negative CW heading");

    check(decoder.consume(kPositive.data(), 2).empty(), "partial prefix retained");
    decoder.reset();
    check(decoder.consume(kPositive.data() + 2, kPositive.size() - 2).empty(),
          "reconnect drops previous session bytes");
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
