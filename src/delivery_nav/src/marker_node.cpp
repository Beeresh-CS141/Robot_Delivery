#include <algorithm>
#include <cctype>
#include <chrono>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

struct XYPoint {
  double x;
  double y;
};

class MarkerNode : public rclcpp::Node {
 public:
  MarkerNode() : Node("marker_node") {
    pub_ = create_publisher<visualization_msgs::msg::Marker>("delivery_marker", 10);
  scene_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "delivery_scene_markers", 10);
    sub_ = create_subscription<std_msgs::msg::String>(
        "delivery_events", 20,
        std::bind(&MarkerNode::onEvent, this, std::placeholders::_1));

    declare_parameter<std::vector<double>>("depot", {0.0, 0.0, 0.0});
    declare_parameter<std::vector<double>>("house_a", {10.0, 7.0, 90.0});
    declare_parameter<std::vector<double>>("house_b", {-10.0, 7.0, 90.0});
    declare_parameter<std::vector<double>>("house_c", {10.0, 0.0, 90.0});
    declare_parameter<std::vector<double>>("house_d", {-10.0, 0.0, 90.0});
    declare_parameter<std::vector<double>>("house_e", {10.0, -4.0, 90.0});
    declare_parameter<std::vector<double>>("house_f", {-10.0, -4.0, 90.0});
    declare_parameter<double>("marker_scale", 0.3);
    declare_parameter<double>("marker_z", 0.3);
    declare_parameter<bool>("landmarks_only", false);

    config_ok_ = loadLocation("depot") && loadLocation("house_a") &&
                 loadLocation("house_b") && loadLocation("house_c") &&
                 loadLocation("house_d") && loadLocation("house_e") &&
                 loadLocation("house_f");
    marker_scale_ = get_parameter("marker_scale").as_double();
    marker_z_ = get_parameter("marker_z").as_double();
    landmarks_only_ = get_parameter("landmarks_only").as_bool();

    timer_ = create_wall_timer(std::chrono::seconds(2), [this]() {
      if (config_ok_) {
        showMarkerAt("depot");
      }
      timer_->cancel();
    });

    // Re-publish static scene markers so RViz sees houses/roads like Gazebo.
    scene_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
      if (config_ok_) {
        publishSceneMarkers();
      }
    });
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

  bool loadLocation(const std::string& name) {
    const auto values = get_parameter(name).as_double_array();
    if (values.size() < 2) {
      RCLCPP_ERROR(get_logger(),
                   "Parameter '%s' must include at least [x, y, ...].",
                   name.c_str());
      return false;
    }

    locations_[name] = XYPoint{values[0], values[1]};
    return true;
  }

  void onEvent(const std_msgs::msg::String::SharedPtr msg) {
    const std::string event = normalizeKey(msg->data);

    if (event.rfind("package_at:", 0) == 0) {
      const std::string address = normalizeKey(event.substr(11));
      showMarkerAt(address);
      return;
    }

    if (event == "depot_ready") {
      showMarkerAt("depot");
      return;
    }

    if (event.rfind("pickup:", 0) == 0) {
      hideMarker();
      return;
    }

    if (event.rfind("dropoff:", 0) == 0) {
      const std::string address = normalizeKey(event.substr(8));
      showMarkerAt(address);
      return;
    }

    if (event == "mission_complete") {
      RCLCPP_INFO(get_logger(), "Mission complete event received.");
      return;
    }

    if (event == "mission_started" || event.rfind("retry:", 0) == 0 ||
        event.rfind("mission_aborted:", 0) == 0 ||
        event.rfind("arrived:", 0) == 0 ||
        event.rfind("destination_reached:", 0) == 0) {
      return;
    }

    RCLCPP_WARN(get_logger(), "Unknown delivery event: %s", event.c_str());
  }

  void showMarkerAt(const std::string& location_key) {
    const auto it = locations_.find(location_key);
    if (it == locations_.end()) {
      RCLCPP_ERROR(get_logger(), "Unknown marker location '%s'.",
                   location_key.c_str());
      return;
    }

    const auto& p = it->second;

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp = now();
    marker.ns = "delivery";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = p.x;
    marker.pose.position.y = p.y;
    marker.pose.position.z = marker_z_;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = marker_scale_;
    marker.scale.y = marker_scale_;
    marker.scale.z = marker_scale_;
    marker.color.r = 0.1f;
    marker.color.g = 0.3f;
    marker.color.b = 1.0f;
    marker.color.a = 1.0f;
    pub_->publish(marker);

    RCLCPP_INFO(get_logger(), "Marker shown at %s (%.2f, %.2f).",
                location_key.c_str(), p.x, p.y);
  }

  void hideMarker() {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp = now();
    marker.ns = "delivery";
    marker.id = 0;
    marker.action = visualization_msgs::msg::Marker::DELETE;
    pub_->publish(marker);
    RCLCPP_INFO(get_logger(), "Marker hidden (picked up).");
  }

  visualization_msgs::msg::Marker makeBoxMarker(
      int id, const std::string& ns, double x, double y, double z, double sx,
      double sy, double sz, float r, float g, float b, float a) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp = now();
    marker.ns = ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = x;
    marker.pose.position.y = y;
    marker.pose.position.z = z;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = sx;
    marker.scale.y = sy;
    marker.scale.z = sz;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = a;
    return marker;
  }

  visualization_msgs::msg::Marker makeTextMarker(
      int id, const std::string& ns, double x, double y, double z,
      const std::string& text, float r, float g, float b, float a,
      double text_height = 0.9) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp = now();
    marker.ns = ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = x;
    marker.pose.position.y = y;
    marker.pose.position.z = z;
    marker.pose.orientation.w = 1.0;
    marker.scale.z = text_height;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = a;
    marker.text = text;
    return marker;
  }

  void publishSceneMarkers() {
    visualization_msgs::msg::MarkerArray scene;
    int id = 1;

    if (!landmarks_only_) {
      // Roads (exact layout and color as in Gazebo neighborhood.world)
      // North road
      scene.markers.push_back(makeBoxMarker(id++, "roads", 0.0, 8.0, 0.02, 34.0, 4.0, 0.04, 0.15f, 0.15f, 0.15f, 1.0f));
      // South road
      scene.markers.push_back(makeBoxMarker(id++, "roads", 0.0, 0.0, 0.02, 34.0, 4.0, 0.04, 0.15f, 0.15f, 0.15f, 1.0f));
      // Lower road
      scene.markers.push_back(makeBoxMarker(id++, "roads", 0.0, -4.0, 0.02, 34.0, 4.0, 0.04, 0.15f, 0.15f, 0.15f, 1.0f));
      // Center vertical
      scene.markers.push_back(makeBoxMarker(id++, "roads", 0.0, 4.0, 0.02, 4.0, 24.0, 0.04, 0.15f, 0.15f, 0.15f, 1.0f));
      // West vertical
      scene.markers.push_back(makeBoxMarker(id++, "roads", -10.0, 4.0, 0.02, 4.0, 24.0, 0.04, 0.15f, 0.15f, 0.15f, 1.0f));
      // East vertical
      scene.markers.push_back(makeBoxMarker(id++, "roads", 10.0, 4.0, 0.02, 4.0, 24.0, 0.04, 0.15f, 0.15f, 0.15f, 1.0f));
    }

    // Houses (same centers/footprints as neighborhood.world main blocks).
    scene.markers.push_back(makeBoxMarker(id++, "houses", 10.0, 11.0, 1.4, 5.0,
                                          3.8, 2.8, 0.86f, 0.78f, 0.68f, 0.60f));
    scene.markers.push_back(makeBoxMarker(id++, "houses", -10.0, 11.0, 1.35,
                                          4.8, 3.6, 2.7, 0.70f, 0.78f, 0.86f,
                                          0.60f));
    scene.markers.push_back(makeBoxMarker(id++, "houses", 10.0, 3.0, 1.30, 4.6,
                                          3.4, 2.6, 0.72f, 0.84f, 0.68f, 0.60f));
    scene.markers.push_back(makeBoxMarker(id++, "houses", -10.0, 3.0, 1.30, 4.6,
                                          3.4, 2.6, 0.84f, 0.76f, 0.68f, 0.60f));
    scene.markers.push_back(makeBoxMarker(id++, "houses", 10.0, -5.0, 1.25,
                                          4.2, 3.2, 2.5, 0.74f, 0.88f, 0.76f,
                                          0.60f));
    scene.markers.push_back(makeBoxMarker(id++, "houses", -10.0, -5.0, 1.25,
                                          4.2, 3.2, 2.5, 0.70f, 0.78f, 0.90f,
                                          0.60f));

    scene.markers.push_back(makeTextMarker(id++, "labels", 10.0, 11.0, 3.2,
                         "HOUSE_A", 1.0f, 1.0f, 1.0f, 0.95f));
    scene.markers.push_back(makeTextMarker(id++, "labels", -10.0, 11.0, 3.2,
                         "HOUSE_B", 1.0f, 1.0f, 1.0f, 0.95f));
    scene.markers.push_back(makeTextMarker(id++, "labels", 10.0, 3.0, 3.0,
                         "HOUSE_C", 1.0f, 1.0f, 1.0f, 0.95f));
    scene.markers.push_back(makeTextMarker(id++, "labels", -10.0, 3.0, 3.0,
                         "HOUSE_D", 1.0f, 1.0f, 1.0f, 0.95f));
    scene.markers.push_back(makeTextMarker(id++, "labels", 10.0, -5.0, 2.9,
                         "HOUSE_E", 1.0f, 1.0f, 1.0f, 0.95f));
    scene.markers.push_back(makeTextMarker(id++, "labels", -10.0, -5.0, 2.9,
                         "HOUSE_F", 1.0f, 1.0f, 1.0f, 0.95f));

    // Trees.
    scene.markers.push_back(makeBoxMarker(id++, "trees", -4.0, 13.0, 1.0, 0.5,
                        0.5, 2.0, 0.35f, 0.22f, 0.10f, 0.85f));
    scene.markers.push_back(makeBoxMarker(id++, "trees", 4.0, 13.0, 1.0, 0.5,
                        0.5, 2.0, 0.35f, 0.22f, 0.10f, 0.85f));
    scene.markers.push_back(makeBoxMarker(id++, "trees", -4.0, 13.0, 2.5, 1.8,
                        1.8, 1.8, 0.16f, 0.48f, 0.16f, 0.55f));
    scene.markers.push_back(makeBoxMarker(id++, "trees", 4.0, 13.0, 2.5, 1.8,
                        1.8, 1.8, 0.16f, 0.48f, 0.16f, 0.55f));

    // Street lights.
    scene.markers.push_back(makeBoxMarker(id++, "street_lights", -6.0, 10.8,
                        1.45, 0.15, 0.15, 2.9, 0.45f, 0.45f,
                        0.45f, 0.95f));
    scene.markers.push_back(makeBoxMarker(id++, "street_lights", 6.0, 10.8,
                        1.45, 0.15, 0.15, 2.9, 0.45f, 0.45f,
                        0.45f, 0.95f));
    scene.markers.push_back(makeBoxMarker(id++, "street_lights", -6.0, 10.8,
                        2.95, 0.30, 0.30, 0.30, 0.95f, 0.95f,
                        0.75f, 0.95f));
    scene.markers.push_back(makeBoxMarker(id++, "street_lights", 6.0, 10.8,
                        2.95, 0.30, 0.30, 0.30, 0.95f, 0.95f,
                        0.75f, 0.95f));

    scene_pub_->publish(scene);
  }

  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr scene_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr scene_timer_;
  std::map<std::string, XYPoint> locations_;
  double marker_scale_{0.3};
  double marker_z_{0.3};
  bool landmarks_only_{false};
  bool config_ok_{false};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MarkerNode>());
  rclcpp::shutdown();
}
