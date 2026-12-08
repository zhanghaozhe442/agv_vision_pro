#include "rcs_location/field_pose_decoder.hpp"

#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <stdexcept>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <geometry_msgs/msg/pose2_d.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

namespace rcs_location {
namespace {

using namespace std::chrono_literals;

speed_t serial_speed(int baudrate) {
  switch (baudrate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw std::invalid_argument("unsupported baudrate");
  }
}

int configure_serial(int fd, speed_t speed) {
  termios settings{};
  if (tcgetattr(fd, &settings) < 0) {
    return -1;
  }
  cfmakeraw(&settings);
  settings.c_cflag &= ~(CSTOPB | CRTSCTS);
  settings.c_cflag |= CLOCAL | CREAD;
  settings.c_iflag &= ~(IXON | IXOFF | IXANY);
  settings.c_cc[VMIN] = 1;
  settings.c_cc[VTIME] = 0;
  if (cfsetispeed(&settings, speed) < 0 || cfsetospeed(&settings, speed) < 0) {
    return -1;
  }
  return tcsetattr(fd, TCSANOW, &settings);
}

}  // namespace

class FieldLocationNode : public rclcpp::Node {
 public:
  FieldLocationNode() : Node("rcs_location") {
    port_ = declare_parameter("port", "/dev/ttyTHS0");
    baudrate_ = declare_parameter("baudrate", 115200);
    speed_ = serial_speed(baudrate_);
    frame_id_ = declare_parameter("frame_id", "map");
    if (port_.empty() || frame_id_.empty()) {
      throw std::invalid_argument("port and frame_id must not be empty");
    }
    pose_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/pose", 10);
    planar_pose_ = create_publisher<geometry_msgs::msg::Pose2D>("~/pose2d", 10);
    timer_ = create_wall_timer(10ms, [this] { receive(); });
  }

  ~FieldLocationNode() override { close_serial(); }

 private:
  void close_serial() {
    if (fd_ >= 0) {
      close(fd_);
      fd_ = -1;
    }
    decoder_.reset();
  }

  bool connect() {
    const auto now = std::chrono::steady_clock::now();
    if (now < next_connect_) {
      return false;
    }
    next_connect_ = now + 1s;
    fd_ = open(port_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0 || configure_serial(fd_, speed_) < 0) {
      const int error = errno;
      close_serial();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Cannot open or configure %s: %s", port_.c_str(), std::strerror(error));
      return false;
    }
    RCLCPP_INFO(get_logger(), "Receiving field pose 0x99 on %s at %d baud", port_.c_str(), baudrate_);
    return true;
  }

  void receive() {
    if (fd_ < 0 && !connect()) {
      return;
    }
    std::array<std::uint8_t, 512> bytes;
    for (int read_count = 0; read_count < 8; ++read_count) {
      const auto size = read(fd_, bytes.data(), bytes.size());
      if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
        return;
      }
      if (size <= 0) {
        RCLCPP_WARN(get_logger(), "Serial input lost on %s: %s", port_.c_str(),
                    size == 0 ? "end of stream" : std::strerror(errno));
        close_serial();
        return;
      }
      for (const auto &sample : decoder_.consume(bytes.data(), static_cast<std::size_t>(size))) {
        publish(sample);
      }
    }
  }

  void publish(const FieldPose &sample) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = now();
    pose.header.frame_id = frame_id_;
    pose.pose.position.x = sample.x;
    pose.pose.position.y = sample.y;
    pose.pose.orientation.z = std::sin(sample.yaw / 2);
    pose.pose.orientation.w = std::cos(sample.yaw / 2);
    pose_->publish(pose);

    geometry_msgs::msg::Pose2D planar;
    planar.x = sample.x;
    planar.y = sample.y;
    planar.theta = sample.yaw;
    planar_pose_->publish(planar);
  }

  int fd_{-1};
  int baudrate_;
  speed_t speed_;
  std::string port_;
  std::string frame_id_;
  std::chrono::steady_clock::time_point next_connect_{};
  FieldPoseDecoder decoder_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_;
  rclcpp::Publisher<geometry_msgs::msg::Pose2D>::SharedPtr planar_pose_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rcs_location

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<rcs_location::FieldLocationNode>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("rcs_location"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
