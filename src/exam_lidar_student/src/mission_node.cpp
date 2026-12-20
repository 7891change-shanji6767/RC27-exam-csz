#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <sstream>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace exam_lidar
{

class MissionNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  MissionNode()
  : rclcpp::Node("exam_mission_node")
  {
    if (!this->has_parameter("use_sim_time")) {
      this->declare_parameter<bool>("use_sim_time", true);
    }
    use_sim_time_ = this->get_parameter("use_sim_time").as_bool();

    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    goal_topic_ = this->declare_parameter<std::string>("goal_topic", "/exam/mission/goal");
    pose_topic_ = this->declare_parameter<std::string>("pose_topic", "/exam/localization/pose");
    cmd_vel_topic_ = this->declare_parameter<std::string>(
      "cmd_vel_topic", "/exam/drive_controller/cmd_vel_unstamped");
    arrived_topic_ = this->declare_parameter<std::string>("arrived_topic", "/exam/nav/arrived");
    status_topic_ = this->declare_parameter<std::string>("status_topic", "/exam/mission/status");
    action_name_ = this->declare_parameter<std::string>("action_name", "navigate_to_pose");

    xy_tol_ = this->declare_parameter<double>("xy_tol", 0.10);
    yaw_tol_ = this->declare_parameter<double>("yaw_tol", 0.10);
    vel_tol_ = this->declare_parameter<double>("vel_tol", 0.02);
    ang_tol_ = this->declare_parameter<double>("ang_tol", 0.05);
    hold_time_ = this->declare_parameter<double>("hold_time", 1.0);

    hold_start_ = this->now();

    goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic_, rclcpp::QoS(10),
      std::bind(&MissionNode::on_goal, this, std::placeholders::_1));

    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      pose_topic_, rclcpp::QoS(10),
      std::bind(&MissionNode::on_pose, this, std::placeholders::_1));

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, rclcpp::QoS(50),
      std::bind(&MissionNode::on_cmd, this, std::placeholders::_1));

    arrived_pub_ = this->create_publisher<std_msgs::msg::Bool>(
      arrived_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    status_pub_ = this->create_publisher<std_msgs::msg::String>(
      status_topic_, rclcpp::QoS(10));

    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, action_name_);

    monitor_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&MissionNode::on_monitor, this));
    status_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(200), std::bind(&MissionNode::publish_status, this));

    RCLCPP_INFO(
      this->get_logger(),
      "mission node: use_sim_time=%s goal=%s pose=%s cmd_vel=%s arrived=%s status=%s action=%s",
      use_sim_time_ ? "true" : "false",
      goal_topic_.c_str(), pose_topic_.c_str(), cmd_vel_topic_.c_str(),
      arrived_topic_.c_str(), status_topic_.c_str(), action_name_.c_str());
  }

private:
  static double yaw_of(const geometry_msgs::msg::Quaternion & q)
  {
    const double siny = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny, cosy);
  }

  static double wrap_angle(double a)
  {
    return std::atan2(std::sin(a), std::cos(a));
  }

  void on_goal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    goal_ = *msg;
    if (goal_.header.frame_id.empty()) {
      goal_.header.frame_id = map_frame_;
    }
    goal_yaw_ = yaw_of(goal_.pose.orientation);

    has_goal_ = true;
    arrived_ = false;
    hold_active_ = false;
    hold_elapsed_ = 0.0;
    xy_error_ = 0.0;
    yaw_error_ = 0.0;
    distance_remaining_ = 0.0f;
    state_ = "navigating";

    publish_arrived(false);

    ++goal_seq_;
    send_goal(goal_seq_);

    RCLCPP_INFO(
      this->get_logger(), "goal received: frame=%s x=%.3f y=%.3f yaw=%.3f",
      goal_.header.frame_id.c_str(), goal_.pose.position.x, goal_.pose.position.y, goal_yaw_);
  }

  void on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    pose_ = *msg;
    have_pose_ = true;
    pose_yaw_ = yaw_of(pose_.pose.orientation);
  }

  void on_cmd(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    cmd_ = *msg;
  }

  void send_goal(std::uint64_t seq)
  {
    if (!nav_client_->action_server_is_ready()) {
      pending_send_ = true;
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "waiting for action server '%s'", action_name_.c_str());
      return;
    }
    pending_send_ = false;

    NavigateToPose::Goal goal_msg;
    goal_msg.pose = goal_;

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions opts;

    opts.goal_response_callback =
      [this, seq](const GoalHandle::SharedPtr & handle) {
        if (seq != goal_seq_) {
          return;
        }
        if (!handle) {
          state_ = "rejected";
          RCLCPP_ERROR(this->get_logger(), "NavigateToPose goal rejected");
          return;
        }
        RCLCPP_INFO(this->get_logger(), "NavigateToPose goal accepted (seq=%lu)",
          static_cast<unsigned long>(seq));
      };

    opts.feedback_callback =
      [this, seq](
        GoalHandle::SharedPtr,
        const std::shared_ptr<const NavigateToPose::Feedback> fb) {
        if (seq != goal_seq_ || !fb) {
          return;
        }
        distance_remaining_ = fb->distance_remaining;
      };

    opts.result_callback =
      [this, seq](const GoalHandle::WrappedResult & res) {
        if (seq != goal_seq_) {
          return;
        }
        if (res.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(this->get_logger(), "NavigateToPose result: SUCCEEDED");
        } else {
          RCLCPP_WARN(this->get_logger(), "NavigateToPose result: code=%d",
            static_cast<int>(res.code));
          if (!arrived_ && state_ == "navigating") {
            state_ = "failed";
          }
        }
      };

    nav_client_->async_send_goal(goal_msg, opts);
  }

  void on_monitor()
  {
    if (pending_send_ && has_goal_) {
      send_goal(goal_seq_);
    }

    if (!has_goal_ || !have_pose_) {
      return;
    }

    const auto & gp = goal_.pose.position;
    const auto & pp = pose_.pose.position;
    xy_error_ = std::hypot(gp.x - pp.x, gp.y - pp.y);
    yaw_error_ = std::fabs(wrap_angle(goal_yaw_ - pose_yaw_));

    const bool vel_ok =
      std::fabs(cmd_.linear.x) <= vel_tol_ && std::fabs(cmd_.angular.z) <= ang_tol_;
    const bool conditions_ok =
      xy_error_ <= xy_tol_ && yaw_error_ <= yaw_tol_ && vel_ok;

    const rclcpp::Time now = this->now();
    if (conditions_ok) {
      if (!hold_active_) {
        hold_active_ = true;
        hold_start_ = now;
      }
      hold_elapsed_ = (now - hold_start_).seconds();
      if (!arrived_ && hold_elapsed_ >= hold_time_) {
        arrived_ = true;
        state_ = "arrived";
        publish_arrived(true);
        RCLCPP_INFO(
          this->get_logger(),
          "ARRIVED xy_err=%.3f m yaw_err=%.3f rad cmd=[%.3f, %.3f] hold=%.2f s",
          xy_error_, yaw_error_, cmd_.linear.x, cmd_.angular.z, hold_elapsed_);
      }
    } else {
      hold_active_ = false;
      hold_elapsed_ = 0.0;
    }
  }

  void publish_arrived(bool value)
  {
    std_msgs::msg::Bool msg;
    msg.data = value;
    arrived_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "publish %s = %s",
      arrived_topic_.c_str(), value ? "true" : "false");
  }

  void publish_status()
  {
    std::ostringstream ss;
    ss.setf(std::ios::fixed);
    ss.precision(3);
    ss << "{"
       << "\"state\":\"" << state_ << "\","
       << "\"arrived\":" << (arrived_ ? "true" : "false") << ","
       << "\"goal\":{\"frame\":\"" << goal_.header.frame_id
       << "\",\"x\":" << goal_.pose.position.x
       << ",\"y\":" << goal_.pose.position.y
       << ",\"yaw\":" << goal_yaw_ << "},"
       << "\"pose\":{\"frame\":\"" << pose_.header.frame_id
       << "\",\"x\":" << pose_.pose.position.x
       << ",\"y\":" << pose_.pose.position.y
       << ",\"yaw\":" << pose_yaw_ << "},"
       << "\"xy_error\":" << xy_error_ << ","
       << "\"yaw_error\":" << yaw_error_ << ","
       << "\"cmd_vel\":{\"linear\":" << cmd_.linear.x
       << ",\"angular\":" << cmd_.angular.z << "},"
       << "\"hold_time\":" << hold_elapsed_ << ","
       << "\"distance_remaining\":" << distance_remaining_ << ","
       << "\"stamp\":" << this->now().seconds()
       << "}";

    std_msgs::msg::String out;
    out.data = ss.str();
    status_pub_->publish(out);
  }

  bool use_sim_time_{true};
  std::string map_frame_{"map"};
  std::string goal_topic_;
  std::string pose_topic_;
  std::string cmd_vel_topic_;
  std::string arrived_topic_;
  std::string status_topic_;
  std::string action_name_;
  double xy_tol_{0.10};
  double yaw_tol_{0.10};
  double vel_tol_{0.02};
  double ang_tol_{0.05};
  double hold_time_{1.0};

  geometry_msgs::msg::PoseStamped goal_;
  geometry_msgs::msg::PoseStamped pose_;
  geometry_msgs::msg::Twist cmd_;
  bool has_goal_{false};
  bool have_pose_{false};
  bool arrived_{false};
  bool hold_active_{false};
  bool pending_send_{false};
  std::uint64_t goal_seq_{0};
  double goal_yaw_{0.0};
  double pose_yaw_{0.0};
  double xy_error_{0.0};
  double yaw_error_{0.0};
  double hold_elapsed_{0.0};
  float distance_remaining_{0.0f};
  std::string state_{"idle"};
  rclcpp::Time hold_start_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr arrived_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::TimerBase::SharedPtr monitor_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace exam_lidar

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<exam_lidar::MissionNode>());
  rclcpp::shutdown();
  return 0;
}
