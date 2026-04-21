#include <algorithm>
#include <cctype>
#include <chrono>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "gazebo_msgs/srv/delete_entity.hpp"
#include "gazebo_msgs/srv/spawn_entity.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

struct ParcelPoint {
  double x;
  double y;
};

class ParcelNode : public rclcpp::Node {
 public:
  ParcelNode() : Node("parcel_node") {
    sub_ = create_subscription<std_msgs::msg::String>(
        "delivery_events", 20,
        [this](const std_msgs::msg::String::SharedPtr msg) { onEvent(msg->data); });

    spawn_client_ = create_client<gazebo_msgs::srv::SpawnEntity>("/spawn_entity");
    delete_client_ = create_client<gazebo_msgs::srv::DeleteEntity>("/delete_entity");

    declare_parameter<std::vector<double>>("house_a", {10.0, 8.0, 90.0});
    declare_parameter<std::vector<double>>("house_b", {-10.0, 8.0, 90.0});
    declare_parameter<std::vector<double>>("house_c", {10.0, 3.0, 90.0});
    declare_parameter<std::vector<double>>("house_d", {-10.0, 3.0, 90.0});
    declare_parameter<std::vector<double>>("house_e", {10.0, -5.0, 90.0});
    declare_parameter<std::vector<double>>("house_f", {-10.0, -5.0, 90.0});
    declare_parameter<double>("parcel_z", 0.15);

    ok_ = loadPoint("house_a") && loadPoint("house_b") && loadPoint("house_c") &&
          loadPoint("house_d") && loadPoint("house_e") && loadPoint("house_f");
    parcel_z_ = get_parameter("parcel_z").as_double();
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

  bool loadPoint(const std::string& name) {
    const auto values = get_parameter(name).as_double_array();
    if (values.size() < 2) {
      RCLCPP_ERROR(get_logger(), "Parameter '%s' requires at least [x, y].", name.c_str());
      return false;
    }
    points_[name] = ParcelPoint{values[0], values[1]};
    return true;
  }

  std::string parcelSdf(float r, float g, float b) const {
    std::ostringstream ss;
    ss << "<?xml version='1.0'?>"
       << "<sdf version='1.6'>"
       << "  <model name='parcel_model'>"
       << "    <static>true</static>"
       << "    <link name='link'>"
       << "      <visual name='visual'>"
       << "        <geometry><box><size>0.22 0.22 0.22</size></box></geometry>"
       << "        <material><ambient>" << r << " " << g << " " << b
       << " 1</ambient><diffuse>" << r << " " << g << " " << b << " 1</diffuse></material>"
       << "      </visual>"
       << "    </link>"
       << "  </model>"
       << "</sdf>";
    return ss.str();
  }

  void deleteEntity(const std::string& name) {
    if (!delete_client_->wait_for_service(std::chrono::seconds(2))) {
      return;
    }
    auto req = std::make_shared<gazebo_msgs::srv::DeleteEntity::Request>();
    req->name = name;
    delete_client_->async_send_request(req);
  }

  void spawnEntity(const std::string& name, const ParcelPoint& p, float r, float g,
                   float b) {
    if (!spawn_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_WARN(get_logger(), "spawn_entity service not ready.");
      return;
    }

    deleteEntity(name);

    auto req = std::make_shared<gazebo_msgs::srv::SpawnEntity::Request>();
    req->name = name;
    req->xml = parcelSdf(r, g, b);
    req->robot_namespace = "";
    req->reference_frame = "world";
    req->initial_pose.position.x = p.x;
    req->initial_pose.position.y = p.y;
    req->initial_pose.position.z = parcel_z_;
    req->initial_pose.orientation.w = 1.0;
    spawn_client_->async_send_request(req);
  }

  void onEvent(const std::string& raw_event) {
    if (!ok_) {
      return;
    }

    const std::string event = normalizeKey(raw_event);
    if (event.rfind("package_at:", 0) == 0) {
      const std::string key = normalizeKey(event.substr(11));
      if (points_.count(key)) {
        spawnEntity("pickup_parcel", points_.at(key), 0.95f, 0.78f, 0.20f);
        deleteEntity("drop_parcel");
        RCLCPP_INFO(get_logger(), "Parcel visible at pickup location: %s", key.c_str());
      }
      return;
    }

    if (event.rfind("pickup:", 0) == 0) {
      deleteEntity("pickup_parcel");
      RCLCPP_INFO(get_logger(), "Parcel picked up and removed from pickup location.");
      return;
    }

    if (event.rfind("dropoff:", 0) == 0) {
      const std::string key = normalizeKey(event.substr(8));
      if (points_.count(key)) {
        spawnEntity("drop_parcel", points_.at(key), 0.20f, 0.85f, 0.25f);
        RCLCPP_INFO(get_logger(), "Parcel dropped at destination: %s", key.c_str());
      }
      return;
    }
  }

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::Client<gazebo_msgs::srv::SpawnEntity>::SharedPtr spawn_client_;
  rclcpp::Client<gazebo_msgs::srv::DeleteEntity>::SharedPtr delete_client_;
  std::map<std::string, ParcelPoint> points_;
  double parcel_z_{0.15};
  bool ok_{false};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ParcelNode>());
  rclcpp::shutdown();
  return 0;
}
