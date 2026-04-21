#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace {
constexpr double kPi = 3.14159265358979323846;
}

class AutoExploreNode : public rclcpp::Node {
 public:
  AutoExploreNode() : Node("auto_explore_node") {
    declare_parameter<int>("explore_duration_sec", 240);
    declare_parameter<double>("initial_wait_sec", 3.0);
    declare_parameter<double>("linear_speed", 0.40);
    declare_parameter<double>("max_angular_speed", 1.00);
    declare_parameter<double>("k_linear", 0.90);
    declare_parameter<double>("k_angular", 1.0);
    declare_parameter<double>("position_tolerance", 0.35);
    declare_parameter<double>("heading_tolerance_rad", 0.60);
    declare_parameter<double>("safe_front_distance", 0.35);
    declare_parameter<double>("turn_speed_on_obstacle", 0.45);
    declare_parameter<double>("control_rate_hz", 12.0);
    declare_parameter<std::vector<double>>(
        "waypoints_xy",
        std::vector<double>{
            0.0, 0.0, 10.0, 0.0, 10.0, 12.0, 3.0, 12.0, 3.0, 8.0,
            -3.0, 8.0, -3.0, 12.0, -10.0, 12.0, -10.0, 0.0, 0.0, 0.0});

    explore_duration_sec_ = get_parameter("explore_duration_sec").as_int();
    initial_wait_sec_ = get_parameter("initial_wait_sec").as_double();
    linear_speed_ = get_parameter("linear_speed").as_double();
    max_angular_speed_ = get_parameter("max_angular_speed").as_double();
    k_linear_ = get_parameter("k_linear").as_double();
    k_angular_ = get_parameter("k_angular").as_double();
    position_tolerance_ = get_parameter("position_tolerance").as_double();
    heading_tolerance_rad_ = get_parameter("heading_tolerance_rad").as_double();
    safe_front_distance_ = get_parameter("safe_front_distance").as_double();
    turn_speed_on_obstacle_ = get_parameter("turn_speed_on_obstacle").as_double();
    control_rate_hz_ = get_parameter("control_rate_hz").as_double();
    const auto flat = get_parameter("waypoints_xy").as_double_array();

    if (explore_duration_sec_ < 1) {
      explore_duration_sec_ = 1;
    }
    if (control_rate_hz_ <= 0.0) {
      control_rate_hz_ = 10.0;
    }

    if (flat.size() < 2 || (flat.size() % 2) != 0) {
      RCLCPP_ERROR(get_logger(),
                   "Parameter 'waypoints_xy' must contain x,y pairs. "
                   "Falling back to simple two-point route.");
      waypoints_ = {{0.0, 0.0}, {2.0, 0.0}, {0.0, 0.0}};
    } else {
      for (size_t i = 0; i < flat.size(); i += 2) {
        waypoints_.emplace_back(flat[i], flat[i + 1]);
      }
    }

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", 20,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { odom_ = msg; });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { scan_ = msg; });

    const int period_ms =
        std::max(50, static_cast<int>(1000.0 / control_rate_hz_));
    timer_ = create_wall_timer(std::chrono::milliseconds(period_ms),
                               [this]() { onTimer(); });

    start_time_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(get_logger(),
                "Auto-explore path tracking started: %zu waypoints, duration=%d sec",
                waypoints_.size(), explore_duration_sec_);
  }

  ~AutoExploreNode() override { publishCmd(0.0, 0.0); }

 private:
  static double normalizeAngle(double angle) {
    while (angle > kPi) {
      angle -= 2.0 * kPi;
    }
    while (angle < -kPi) {
      angle += 2.0 * kPi;
    }
    return angle;
  }

  static double clamp(double value, double low, double high) {
    return std::max(low, std::min(high, value));
  }

  static double yawFromQuat(double x, double y, double z, double w) {
    const double siny_cosp = 2.0 * (w * z + x * y);
    const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  double frontMinRange() const {
    if (!scan_) {
      return std::numeric_limits<double>::infinity();
    }

    double best = std::numeric_limits<double>::infinity();
    const double min_rad = -25.0 * kPi / 180.0;
    const double max_rad = 25.0 * kPi / 180.0;

    for (size_t i = 0; i < scan_->ranges.size(); ++i) {
      const double angle =
          scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
      if (angle < min_rad || angle > max_rad) {
        continue;
      }
      const float r = scan_->ranges[i];
      if (!std::isfinite(r) || r < scan_->range_min || r > scan_->range_max) {
        continue;
      }
      if (r < 0.25f) {
        // Ignore very short returns that can come from robot self-reflection.
        continue;
      }
      best = std::min(best, static_cast<double>(r));
    }
    return best;
  }

  void publishCmd(double linear_x, double angular_z) const {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = linear_x;
    cmd.angular.z = angular_z;
    cmd_pub_->publish(cmd);
  }

  void onTimer() {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed =
        std::chrono::duration<double>(now - start_time_).count();

    if (finished_) {
      publishCmd(0.0, 0.0);
      return;
    }

    if (elapsed < initial_wait_sec_) {
      publishCmd(0.0, 0.0);
      return;
    }

    if (elapsed >= static_cast<double>(explore_duration_sec_)) {
      finished_ = true;
      publishCmd(0.0, 0.0);
      RCLCPP_INFO(get_logger(), "Auto-explore finished by duration.");
      return;
    }

    if (!odom_) {
      publishCmd(0.0, 0.0);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                           "Waiting for /odom...");
      return;
    }

    if (waypoint_index_ >= waypoints_.size()) {
      finished_ = true;
      publishCmd(0.0, 0.0);
      RCLCPP_INFO(get_logger(), "Auto-explore finished all waypoints.");
      return;
    }

    const double current_x = odom_->pose.pose.position.x;
    const double current_y = odom_->pose.pose.position.y;
    const auto& q = odom_->pose.pose.orientation;
    const double current_yaw = yawFromQuat(q.x, q.y, q.z, q.w);

    const auto& goal = waypoints_[waypoint_index_];
    const double dx = goal.first - current_x;
    const double dy = goal.second - current_y;
    const double distance = std::hypot(dx, dy);

    if (distance < position_tolerance_) {
      RCLCPP_INFO(get_logger(), "Reached waypoint %zu/%zu (%.2f, %.2f)",
                  waypoint_index_ + 1, waypoints_.size(), goal.first,
                  goal.second);
      waypoint_index_++;
      publishCmd(0.0, 0.0);
      return;
    }

    const double target_yaw = std::atan2(dy, dx);
    const double yaw_error = normalizeAngle(target_yaw - current_yaw);
    const double front = frontMinRange();

    if (front < safe_front_distance_) {
      const double turn_direction = (yaw_error >= 0.0) ? 1.0 : -1.0;
      publishCmd(0.0, turn_direction * turn_speed_on_obstacle_);
      return;
    }

    double angular = clamp(k_angular_ * yaw_error, -max_angular_speed_,
                           max_angular_speed_);
    double linear = clamp(k_linear_ * distance, 0.0, linear_speed_);

    if (std::fabs(yaw_error) > heading_tolerance_rad_) {
      linear = 0.0;
    }

    publishCmd(linear, angular);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  nav_msgs::msg::Odometry::SharedPtr odom_;
  sensor_msgs::msg::LaserScan::SharedPtr scan_;

  std::vector<std::pair<double, double>> waypoints_;
  size_t waypoint_index_{0};
  std::chrono::steady_clock::time_point start_time_;
  bool finished_{false};

  int explore_duration_sec_{240};
  double initial_wait_sec_{3.0};
  double linear_speed_{0.40};
  double max_angular_speed_{1.00};
  double k_linear_{0.90};
  double k_angular_{1.0};
  double position_tolerance_{0.35};
  double heading_tolerance_rad_{0.60};
  double safe_front_distance_{0.35};
  double turn_speed_on_obstacle_{0.45};
  double control_rate_hz_{12.0};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AutoExploreNode>());
  rclcpp::shutdown();
  return 0;
}
