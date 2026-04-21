#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <atomic>
#include <deque>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

using NavigateToPose = nav2_msgs::action::NavigateToPose;

struct GoalPose {
  double x;
  double y;
  double yaw_deg;
};

class DeliveryNode : public rclcpp::Node {
 public:
  DeliveryNode() : Node("delivery_node"), wait_seconds_(5) {
    client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    event_pub_ = create_publisher<std_msgs::msg::String>("delivery_events", 10);
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    declare_parameter<int>("wait_seconds", 5);
    declare_parameter<int>("startup_wait_seconds", 20);
    declare_parameter<int>("odom_wait_timeout_seconds", 30);
    declare_parameter<int>("nav_server_timeout_seconds", 40);
    declare_parameter<int>("max_goal_retries", 5);
    declare_parameter<int>("retry_wait_seconds", 3);
    declare_parameter<bool>("use_nav2_action", false);
    declare_parameter<double>("pickup_skip_tolerance_m", 0.75);
    declare_parameter<bool>("park_after_pickup_drop", false);
    declare_parameter<std::string>("pickup_location", "");
    declare_parameter<std::string>("drop_location", "");
    declare_parameter<std::string>("route_csv", "house_a");
    declare_parameter<std::vector<double>>("depot", {0.0, 0.0, 0.0});
    declare_parameter<std::vector<double>>("park", {0.0, -5.5, 0.0});
    declare_parameter<std::vector<double>>("house_a", {10.0, 7.0, 90.0});
    declare_parameter<std::vector<double>>("house_b", {-10.0, 7.0, 90.0});
    declare_parameter<std::vector<double>>("house_c", {10.0, 0.0, 90.0});
    declare_parameter<std::vector<double>>("house_d", {-10.0, 0.0, 90.0});
    declare_parameter<std::vector<double>>("house_e", {10.0, -4.0, 90.0});
    declare_parameter<std::vector<double>>("house_f", {-10.0, -4.0, 90.0});

    config_ok_ = loadLocation("depot") && loadLocation("park") &&
                 loadLocation("house_a") && loadLocation("house_b") &&
                 loadLocation("house_c") && loadLocation("house_d") &&
                 loadLocation("house_e") && loadLocation("house_f");
    wait_seconds_ = get_parameter("wait_seconds").as_int();
    startup_wait_seconds_ = get_parameter("startup_wait_seconds").as_int();
    odom_wait_timeout_seconds_ = get_parameter("odom_wait_timeout_seconds").as_int();
    nav_server_timeout_seconds_ = get_parameter("nav_server_timeout_seconds").as_int();
    max_goal_retries_ = get_parameter("max_goal_retries").as_int();
    retry_wait_seconds_ = get_parameter("retry_wait_seconds").as_int();
    use_nav2_action_ = get_parameter("use_nav2_action").as_bool();
    pickup_skip_tolerance_m_ = get_parameter("pickup_skip_tolerance_m").as_double();
    park_after_pickup_drop_ = get_parameter("park_after_pickup_drop").as_bool();
    pickup_location_ = normalizeKey(get_parameter("pickup_location").as_string());
    drop_location_ = normalizeKey(get_parameter("drop_location").as_string());

    if (wait_seconds_ < 0) {
      RCLCPP_ERROR(get_logger(), "Parameter 'wait_seconds' must be >= 0.");
      config_ok_ = false;
    }
    if (startup_wait_seconds_ < 0) {
      RCLCPP_ERROR(get_logger(), "Parameter 'startup_wait_seconds' must be >= 0.");
      config_ok_ = false;
    }
    if (odom_wait_timeout_seconds_ <= 0) {
      RCLCPP_ERROR(get_logger(),
                   "Parameter 'odom_wait_timeout_seconds' must be > 0.");
      config_ok_ = false;
    }
    if (retry_wait_seconds_ < 0) {
      RCLCPP_ERROR(get_logger(), "Parameter 'retry_wait_seconds' must be >= 0.");
      config_ok_ = false;
    }
    if (nav_server_timeout_seconds_ <= 0) {
      RCLCPP_ERROR(get_logger(), "Parameter 'nav_server_timeout_seconds' must be > 0.");
      config_ok_ = false;
    }
    if (max_goal_retries_ <= 0) {
      RCLCPP_ERROR(get_logger(), "Parameter 'max_goal_retries' must be > 0.");
      config_ok_ = false;
    }
    if (pickup_skip_tolerance_m_ < 0.0) {
      RCLCPP_ERROR(get_logger(),
                   "Parameter 'pickup_skip_tolerance_m' must be >= 0.");
      config_ok_ = false;
    }
    if (!hasPickupDropMission()) {
      route_ = parseRoute(get_parameter("route_csv").as_string());

      if (route_.empty()) {
        RCLCPP_ERROR(
            get_logger(),
            "Parameter 'route_csv' produced an empty route. "
            "Use comma-separated addresses like house_a,house_b,house_c.");
        config_ok_ = false;
      }
    }

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", 20,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          odom_received_ = true;
          last_odom_ = msg;
        });
  }

  void runDelivery() {
    if (!config_ok_) {
      publishEvent("mission_aborted:invalid_configuration");
      RCLCPP_ERROR(get_logger(), "Mission aborted due to invalid configuration.");
      return;
    }

    RCLCPP_INFO(get_logger(), "=============================");
    RCLCPP_INFO(get_logger(), "  DELIVERY MISSION STARTED   ");
    if (hasPickupDropMission()) {
      if (!validatePickupDropMission()) {
        publishEvent("mission_aborted:invalid_pickup_drop");
        RCLCPP_ERROR(get_logger(), "Mission aborted due to invalid pickup/drop input.");
        return;
      }
      RCLCPP_INFO(get_logger(), "  Pickup: %s", pickup_location_.c_str());
      RCLCPP_INFO(get_logger(), "  Drop:   %s", drop_location_.c_str());
    } else {
      if (!validateRoute()) {
        publishEvent("mission_aborted:invalid_route");
        RCLCPP_ERROR(get_logger(), "Mission aborted due to invalid route input.");
        return;
      }
      RCLCPP_INFO(get_logger(), "  Route: %s", joinRoute(route_).c_str());
    }
    RCLCPP_INFO(get_logger(), "=============================");
    publishEvent("mission_started");
    if (startup_wait_seconds_ > 0) {
      RCLCPP_INFO(get_logger(), "Waiting %d seconds for Nav2/TF stabilization...",
                  startup_wait_seconds_);
      rclcpp::sleep_for(std::chrono::seconds(startup_wait_seconds_));
    }

    if (!waitForOdom()) {
      publishEvent("mission_aborted:no_odom");
      RCLCPP_ERROR(get_logger(),
                   "Mission aborted: odometry was not received within timeout.");
      return;
    }

    if (hasPickupDropMission()) {
      publishEvent("package_at:" + pickup_location_);
      const auto& pickup_pose = locations_.at(pickup_location_);
      if (!navigateRoadConstrained(pickup_location_, pickup_pose)) {
        if (!isNearLocation(pickup_pose, 1.2)) {
          publishEvent("mission_aborted:navigate_pickup_failed");
          return;
        }
        RCLCPP_WARN(get_logger(),
                    "Pickup navigation reported failure but robot is near pickup. Continuing.");
      }

      publishEvent("pickup:" + pickup_location_);
      RCLCPP_INFO(get_logger(), "robot is at %s to pickup", pickup_location_.c_str());
      RCLCPP_INFO(get_logger(), "item picked to delivery");
      rclcpp::sleep_for(std::chrono::seconds(wait_seconds_));

      const auto& drop_pose = locations_.at(drop_location_);
      if (!navigateRoadConstrained(drop_location_, drop_pose)) {
        if (!isNearLocation(drop_pose, 1.2)) {
          publishEvent("mission_aborted:navigate_drop_failed");
          return;
        }
        RCLCPP_WARN(get_logger(),
                    "Drop navigation reported failure but robot is near drop. Continuing.");
      }

      publishEvent("dropoff:" + drop_location_);
      RCLCPP_INFO(get_logger(), "delivery location at %s reached", drop_location_.c_str());
      publishEvent("destination_reached:" + drop_location_);
    } else {
      for (size_t i = 0; i < route_.size(); ++i) {
        const std::string& address = route_[i];

        if (i > 0) {
          if (!navigateRoadConstrained("depot", locations_.at("depot"))) {
            publishEvent("mission_aborted:navigate_depot_failed");
            return;
          }
        } else {
          RCLCPP_INFO(get_logger(), "Starting from depot for first delivery.");
        }

        publishEvent("depot_ready");
        RCLCPP_INFO(get_logger(), "Loading parcel for %s...", address.c_str());
        rclcpp::sleep_for(std::chrono::seconds(wait_seconds_));

        publishEvent("pickup:" + address);
        if (!navigateRoadConstrained(address, locations_.at(address))) {
          publishEvent("mission_aborted:navigate_" + address + "_failed");
          return;
        }

        publishEvent("dropoff:" + address);
        RCLCPP_INFO(get_logger(), "Delivered at %s.", address.c_str());
        rclcpp::sleep_for(std::chrono::seconds(wait_seconds_));
        RCLCPP_INFO(get_logger(), "[%zu/%zu] Delivery complete.", i + 1, route_.size());
      }
    }

    bool parked = false;
    if (!hasPickupDropMission() || park_after_pickup_drop_) {
      if (!navigateRoadConstrained("park", locations_.at("park"))) {
        publishEvent("mission_aborted:navigate_park_failed");
        return;
      }
      parked = true;
    }

    publishEvent("mission_complete");
    RCLCPP_INFO(get_logger(), "=============================");
    if (parked) {
      RCLCPP_INFO(get_logger(), "  MISSION COMPLETE. PARKED.  ");
    } else {
      RCLCPP_INFO(get_logger(), " MISSION COMPLETE. DELIVERY DONE ");
    }
    RCLCPP_INFO(get_logger(), "=============================");
  }

 private:
  static std::string normalizeKey(std::string value) {
    const auto left = std::find_if(
        value.begin(), value.end(),
        [](unsigned char c) { return !std::isspace(c); });
    value.erase(value.begin(), left);

    const auto right = std::find_if(
        value.rbegin(), value.rend(),
        [](unsigned char c) { return !std::isspace(c); });
    value.erase(right.base(), value.end());

    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
  }

  static std::vector<std::string> parseRoute(const std::string& csv) {
    std::vector<std::string> out;
    std::stringstream ss(csv);
    std::string token;
    while (std::getline(ss, token, ',')) {
      token = normalizeKey(token);
      if (!token.empty()) {
        out.push_back(token);
      }
    }
    return out;
  }

  static std::string joinRoute(const std::vector<std::string>& route) {
    std::ostringstream oss;
    for (size_t i = 0; i < route.size(); ++i) {
      if (i != 0) {
        oss << " -> ";
      }
      oss << route[i];
    }
    return oss.str();
  }

  bool loadLocation(const std::string& name) {
    const auto values = get_parameter(name).as_double_array();
    if (values.size() != 3) {
      RCLCPP_ERROR(get_logger(),
                   "Parameter '%s' must be [x, y, yaw_deg], but got %zu values.",
                   name.c_str(), values.size());
      return false;
    }

    locations_[name] = GoalPose{values[0], values[1], values[2]};
    return true;
  }

  bool validateRoute() {
    for (const auto& address : route_) {
      if (address == "depot" || address == "park") {
        RCLCPP_ERROR(get_logger(),
                     "Route entry '%s' is reserved. Use house_a..house_f.",
                     address.c_str());
        return false;
      }

      if (locations_.find(address) == locations_.end()) {
        RCLCPP_ERROR(get_logger(),
                     "Unknown address '%s'. Valid addresses: house_a, house_b, house_c, house_d, house_e, house_f.",
                     address.c_str());
        return false;
      }
    }
    return true;
  }

  bool hasPickupDropMission() const {
    return !pickup_location_.empty() || !drop_location_.empty();
  }

  bool validatePickupDropMission() {
    if (pickup_location_.empty() || drop_location_.empty()) {
      RCLCPP_ERROR(
          get_logger(),
          "Both pickup_location and drop_location must be set together.");
      return false;
    }

    if (pickup_location_ == drop_location_) {
      RCLCPP_ERROR(get_logger(),
                   "pickup_location and drop_location must be different.");
      return false;
    }

    if (locations_.find(pickup_location_) == locations_.end()) {
      RCLCPP_ERROR(get_logger(),
                   "Unknown pickup_location '%s'. Valid: house_a, house_b, house_c, house_d, house_e, house_f, depot, park.",
                   pickup_location_.c_str());
      return false;
    }

    if (locations_.find(drop_location_) == locations_.end()) {
      RCLCPP_ERROR(get_logger(),
                   "Unknown drop_location '%s'. Valid: house_a, house_b, house_c, house_d, house_e, house_f, depot, park.",
                   drop_location_.c_str());
      return false;
    }

    return true;
  }

  bool navigateTo(const std::string& label, const GoalPose& pose) {
    if (!waitForOdom()) {
      RCLCPP_ERROR(get_logger(), "No odometry available before goal %s.",
                   label.c_str());
      return false;
    }

    if (!client_->wait_for_action_server(
            std::chrono::seconds(nav_server_timeout_seconds_))) {
      RCLCPP_ERROR(get_logger(), "Nav2 action server not available within %d seconds.",
                   nav_server_timeout_seconds_);
      return false;
    }

    auto goal = NavigateToPose::Goal();
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = pose.x;
    goal.pose.pose.position.y = pose.y;

    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double yaw = pose.yaw_deg * kDegToRad;
    goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(yaw / 2.0);

    RCLCPP_INFO(get_logger(), "Navigating to %s at (%.2f, %.2f, %.1fdeg)...",
                label.c_str(), pose.x, pose.y, pose.yaw_deg);

    auto send_future = client_->async_send_goal(goal);
    if (rclcpp::spin_until_future_complete(shared_from_this(), send_future) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Failed to send goal to %s.", label.c_str());
      return false;
    }

    const auto goal_handle = send_future.get();
    if (!goal_handle) {
      RCLCPP_ERROR(get_logger(), "Goal to %s was rejected.", label.c_str());
      return false;
    }

    auto result_future = client_->async_get_result(goal_handle);
    if (rclcpp::spin_until_future_complete(shared_from_this(), result_future) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Failed waiting for result to %s.", label.c_str());
      return false;
    }

    const auto result = result_future.get();
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_ERROR(get_logger(), "Navigation to %s failed with code %d.", label.c_str(),
                   static_cast<int>(result.code));
      return false;
    }

    RCLCPP_INFO(get_logger(), "Reached %s.", label.c_str());
    publishEvent("arrived:" + label);
    return true;
  }

  bool waitForOdom() {
    if (odom_received_) {
      return true;
    }

    RCLCPP_INFO(get_logger(), "Waiting up to %d sec for /odom...",
                odom_wait_timeout_seconds_);
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::seconds(odom_wait_timeout_seconds_);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(shared_from_this());
      if (odom_received_) {
        return true;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(200));
    }
    return odom_received_;
  }

  bool isNearLocation(const GoalPose& pose, double tolerance_m) {
    if (!waitForOdom() || !last_odom_) {
      return false;
    }

    const double x = last_odom_->pose.pose.position.x;
    const double y = last_odom_->pose.pose.position.y;
    const double distance = std::hypot(pose.x - x, pose.y - y);
    return distance <= tolerance_m;
  }

  static double normalizeAngle(double a) {
    constexpr double kPi = 3.14159265358979323846;
    while (a > kPi) {
      a -= 2.0 * kPi;
    }
    while (a < -kPi) {
      a += 2.0 * kPi;
    }
    return a;
  }

  double currentYawRad() const {
    if (!last_odom_) {
      return 0.0;
    }
    const auto& q = last_odom_->pose.pose.orientation;
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  void publishStop() {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = 0.0;
    cmd.angular.z = 0.0;
    cmd_pub_->publish(cmd);
  }

  bool driveToGoalOdometry(const std::string& label, const GoalPose& pose) {
    if (!waitForOdom()) {
      return false;
    }

    RCLCPP_INFO(get_logger(),
                "Direct drive to %s using odom at (%.2f, %.2f)",
                label.c_str(), pose.x, pose.y);

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(240);
    auto last_progress = std::chrono::steady_clock::now();
    double best_distance = std::numeric_limits<double>::max();
    const bool is_house_goal = (label.rfind("house_", 0) == 0);
    const bool is_via_goal = (label.rfind("via_", 0) == 0);
    const double goal_tolerance = is_house_goal ? 0.90 : 0.55;

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(shared_from_this());
      if (!last_odom_) {
        rclcpp::sleep_for(std::chrono::milliseconds(100));
        continue;
      }

      const double x = last_odom_->pose.pose.position.x;
      const double y = last_odom_->pose.pose.position.y;
      const double dx = pose.x - x;
      const double dy = pose.y - y;
      const double distance = std::hypot(dx, dy);

      if (distance + 0.02 < best_distance) {
        best_distance = distance;
        last_progress = std::chrono::steady_clock::now();
      }

      if (distance < goal_tolerance) {
        publishStop();
        RCLCPP_INFO(get_logger(), "Reached %s with direct drive.", label.c_str());
        publishEvent("arrived:" + label);
        return true;
      }

      const double yaw = currentYawRad();
      const double target_yaw = std::atan2(dy, dx);
      const double heading_error = normalizeAngle(target_yaw - yaw);

      const auto stalled_for =
          std::chrono::duration_cast<std::chrono::seconds>(
              std::chrono::steady_clock::now() - last_progress)
              .count();

      if (is_house_goal && stalled_for > 10 && distance < 1.2) {
        publishStop();
        RCLCPP_INFO(get_logger(), "Reached %s with near-goal stall completion.",
                    label.c_str());
        publishEvent("arrived:" + label);
        return true;
      }

      if (is_via_goal && stalled_for > 12 && distance < 2.0) {
        publishStop();
        RCLCPP_INFO(get_logger(), "Reached %s with via-node stall completion.",
                    label.c_str());
        publishEvent("arrived:" + label);
        return true;
      }

      geometry_msgs::msg::Twist cmd;
      if (stalled_for > 8) {
        // Recovery: rotate in place to break out of poor heading alignment.
        cmd.linear.x = 0.0;
        cmd.angular.z = heading_error >= 0.0 ? 0.8 : -0.8;
      } else {
        cmd.angular.z = std::clamp(2.0 * heading_error, -1.2, 1.2);
        if (std::fabs(heading_error) > 0.55) {
          cmd.linear.x = 0.0;
        } else {
          cmd.linear.x = std::clamp(0.35 * distance, 0.12, 0.35);
        }
      }

      cmd_pub_->publish(cmd);
      rclcpp::sleep_for(std::chrono::milliseconds(100));
    }

    publishStop();
    RCLCPP_ERROR(get_logger(), "Direct drive timeout to %s.", label.c_str());
    return false;
  }

  bool navigateWithRetry(const std::string& label, const GoalPose& pose) {
    if (!use_nav2_action_) {
      return driveToGoalOdometry(label, pose);
    }

    for (int attempt = 1; attempt <= max_goal_retries_; ++attempt) {
      if (navigateTo(label, pose)) {
        return true;
      }

      if (attempt < max_goal_retries_) {
        publishEvent("retry:" + label + ":" + std::to_string(attempt));
        RCLCPP_WARN(get_logger(),
                    "Navigation to %s failed (attempt %d/%d). Retrying after %d sec...",
                    label.c_str(), attempt, max_goal_retries_, retry_wait_seconds_);
        rclcpp::sleep_for(std::chrono::seconds(retry_wait_seconds_));
      }
    }
    return false;
  }

  bool navigateRoadConstrained(const std::string& label, const GoalPose& target_pose) {
    if (!waitForOdom() || !last_odom_) {
      return navigateWithRetry(label, target_pose);
    }

    struct RoadNode {
      std::string id;
      double x;
      double y;
    };

    const std::vector<RoadNode> nodes = {
      {"nw", -10.0, 7.0}, {"n", 0.0, 7.0}, {"ne", 10.0, 7.0},
        {"w", -10.0, 0.0}, {"c", 0.0, 0.0}, {"e", 10.0, 0.0},
        {"sw", -10.0, -4.0}, {"s", 0.0, -4.0}, {"se", 10.0, -4.0}};

    auto nearestNodeIndex = [&](double x, double y) {
      size_t best_idx = 0;
      double best_dist = std::numeric_limits<double>::max();
      for (size_t i = 0; i < nodes.size(); ++i) {
        const double d = std::hypot(nodes[i].x - x, nodes[i].y - y);
        if (d < best_dist) {
          best_dist = d;
          best_idx = i;
        }
      }
      return best_idx;
    };

    const auto src_idx = nearestNodeIndex(last_odom_->pose.pose.position.x,
                                          last_odom_->pose.pose.position.y);
    const auto dst_idx = nearestNodeIndex(target_pose.x, target_pose.y);

    const std::map<std::string, std::vector<std::string>> adj = {
        {"nw", {"n", "w"}}, {"n", {"nw", "ne", "c"}}, {"ne", {"n", "e"}},
        {"w", {"nw", "c", "sw"}}, {"c", {"n", "w", "e", "s"}}, {"e", {"ne", "c", "se"}},
        {"sw", {"w", "s"}}, {"s", {"sw", "c", "se"}}, {"se", {"s", "e"}}};

    const std::string src_id = nodes[src_idx].id;
    const std::string dst_id = nodes[dst_idx].id;

    std::map<std::string, std::string> parent;
    std::set<std::string> visited;
    std::deque<std::string> q;
    q.push_back(src_id);
    visited.insert(src_id);

    while (!q.empty()) {
      const auto cur = q.front();
      q.pop_front();
      if (cur == dst_id) {
        break;
      }
      for (const auto& nb : adj.at(cur)) {
        if (visited.find(nb) != visited.end()) {
          continue;
        }
        visited.insert(nb);
        parent[nb] = cur;
        q.push_back(nb);
      }
    }

    if (visited.find(dst_id) == visited.end()) {
      return navigateWithRetry(label, target_pose);
    }

    std::vector<std::string> path_ids;
    std::string cur = dst_id;
    path_ids.push_back(cur);
    while (cur != src_id) {
      cur = parent[cur];
      path_ids.push_back(cur);
    }
    std::reverse(path_ids.begin(), path_ids.end());

    auto nodePose = [&](const std::string& id) {
      for (const auto& n : nodes) {
        if (n.id == id) {
          return GoalPose{n.x, n.y, 0.0};
        }
      }
      return GoalPose{target_pose.x, target_pose.y, target_pose.yaw_deg};
    };

    for (size_t i = 1; i < path_ids.size(); ++i) {
      const auto via = nodePose(path_ids[i]);
      if (!navigateWithRetry("via_" + path_ids[i], via)) {
        return false;
      }
    }

    return navigateWithRetry(label, target_pose);
  }

  void publishEvent(const std::string& event) {
    std_msgs::msg::String msg;
    msg.data = event;
    event_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "Event: %s", event.c_str());
  }

  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  std::atomic_bool odom_received_{false};
  nav_msgs::msg::Odometry::SharedPtr last_odom_;
  std::map<std::string, GoalPose> locations_;
  std::vector<std::string> route_;
  std::string pickup_location_;
  std::string drop_location_;
  int wait_seconds_;
  int startup_wait_seconds_;
  int odom_wait_timeout_seconds_;
  int nav_server_timeout_seconds_;
  int max_goal_retries_;
  int retry_wait_seconds_;
  bool use_nav2_action_;
  double pickup_skip_tolerance_m_;
  bool park_after_pickup_drop_;
  bool config_ok_{false};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DeliveryNode>();
  node->runDelivery();
  rclcpp::shutdown();
  return 0;
}
