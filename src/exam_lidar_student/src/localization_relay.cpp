#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

namespace exam_lidar
{

class LocalizationRelay : public rclcpp::Node
{
public:
  LocalizationRelay()
  : rclcpp::Node("exam_localization_relay")
  {
    if (!this->has_parameter("use_sim_time")) {
      this->declare_parameter<bool>("use_sim_time", true);
    }
    use_sim_time_ = this->get_parameter("use_sim_time").as_bool();

    pose_in_topic_ = this->declare_parameter<std::string>("pose_in_topic", "/pose");
    pose_out_topic_ =
      this->declare_parameter<std::string>("pose_out_topic", "/exam/localization/pose");
    path_out_topic_ =
      this->declare_parameter<std::string>("path_out_topic", "/exam/localization/path");
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    min_path_distance_ = this->declare_parameter<double>("min_path_distance", 0.02);
    max_path_poses_ = this->declare_parameter<int>("max_path_poses", 20000);

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();

    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      pose_in_topic_, qos,
      std::bind(&LocalizationRelay::on_pose, this, std::placeholders::_1));

    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(pose_out_topic_, qos);
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>(path_out_topic_, qos);

    path_.header.frame_id = map_frame_;
    path_.header.stamp = this->now();

    RCLCPP_INFO(
      this->get_logger(),
      "localization relay: use_sim_time=%s in=%s pose=%s path=%s frame=%s",
      use_sim_time_ ? "true" : "false",
      pose_in_topic_.c_str(), pose_out_topic_.c_str(), path_out_topic_.c_str(), map_frame_.c_str());
  }

private:
  void on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    geometry_msgs::msg::PoseStamped out = *msg;
    if (out.header.frame_id.empty()) {
      out.header.frame_id = map_frame_;
    }
    if (out.header.stamp.sec == 0 && out.header.stamp.nanosec == 0) {
      out.header.stamp = this->now();
    }

    // 1) 定位位姿转发（只转发 slam_toolbox 定位结果，不引入任何真值）
    pose_pub_->publish(out);
    ++pose_count_;

    // 2) 维护轨迹：按最小间距抽稀，避免原地抖动灌满 Path
    bool append = path_.poses.empty();
    if (!append) {
      const auto & p0 = path_.poses.back().pose.position;
      const auto & p1 = out.pose.position;
      const double dx = p1.x - p0.x;
      const double dy = p1.y - p0.y;
      const double dz = p1.z - p0.z;
      append = std::sqrt(dx * dx + dy * dy + dz * dz) >= min_path_distance_;
    }

    if (append) {
      path_.header = out.header;
      path_.poses.push_back(out);
      if (static_cast<int>(path_.poses.size()) > max_path_poses_) {
        const int erase_n = static_cast<int>(path_.poses.size()) - max_path_poses_;
        path_.poses.erase(path_.poses.begin(), path_.poses.begin() + erase_n);
      }
      path_pub_->publish(path_);
    }

    if (pose_count_ % 100 == 0) {
      RCLCPP_INFO(
        this->get_logger(), "poses=%lu path_points=%zu",
        static_cast<unsigned long>(pose_count_), path_.poses.size());
    }
  }

  bool use_sim_time_{true};
  std::string pose_in_topic_;
  std::string pose_out_topic_;
  std::string path_out_topic_;
  std::string map_frame_;
  double min_path_distance_{0.02};
  int max_path_poses_{20000};
  std::uint64_t pose_count_{0};

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  nav_msgs::msg::Path path_;
};

}  // namespace exam_lidar

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<exam_lidar::LocalizationRelay>());
  rclcpp::shutdown();
  return 0;
}
