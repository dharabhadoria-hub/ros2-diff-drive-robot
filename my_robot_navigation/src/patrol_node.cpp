// patrol_node.cpp
// Sends the robot through a list of waypoints using Nav2's
// NavigateToPose action. Loops forever (or once, if loop=false).

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"

using namespace std::chrono_literals;

class PatrolNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  PatrolNode()
  : Node("patrol_node")
  {
    // ---- Parameters (set in config/patrol_params.yaml) ----
    declare_parameter<std::vector<double>>("waypoints", std::vector<double>{});
    declare_parameter<bool>("loop", true);
    declare_parameter<double>("pause_at_waypoint", 2.0);
    declare_parameter<bool>("set_initial_pose", false);

    // Waypoints come as a flat list: x1, y1, yaw1, x2, y2, yaw2, ...
    auto flat = get_parameter("waypoints").as_double_array();
    if (flat.empty() || flat.size() % 3 != 0) {
      throw std::runtime_error(
        "Parameter 'waypoints' must be a non-empty list of x, y, yaw triples");
    }
    for (size_t i = 0; i < flat.size(); i += 3) {
      waypoints_.push_back({flat[i], flat[i + 1], flat[i + 2]});
    }

    loop_ = get_parameter("loop").as_bool();
    pause_s_ = get_parameter("pause_at_waypoint").as_double();
    set_initial_pose_ = get_parameter("set_initial_pose").as_bool();

    client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    initial_pose_pub_ =
      create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 10);

    RCLCPP_INFO(get_logger(), "Loaded %zu waypoints (loop=%s)",
      waypoints_.size(), loop_ ? "true" : "false");

    // Check once per second until Nav2 is up
    startup_timer_ = create_wall_timer(1s, [this]() {startup();});
  }

private:
  struct Waypoint
  {
    double x;
    double y;
    double yaw;
  };

  // ---------- Startup: wait for Nav2 ----------
  void startup()
  {
    if (!client_->action_server_is_ready()) {
      if (wait_count_++ % 5 == 0) {
        RCLCPP_INFO(get_logger(), "Waiting for Nav2 (navigate_to_pose)...");
      }
      return;
    }
    startup_timer_->cancel();
    RCLCPP_INFO(get_logger(), "Nav2 is ready.");

    if (set_initial_pose_) {
      publish_initial_pose();
      // Give AMCL 2 seconds to settle before the first goal
      schedule_next_goal(2.0);
    } else {
      send_next_goal();
    }
  }

  // Tells AMCL the robot is at the map origin (where it spawns)
  void publish_initial_pose()
  {
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now();
    msg.pose.pose.orientation.w = 1.0;
    msg.pose.covariance[0] = 0.25;    // x variance
    msg.pose.covariance[7] = 0.25;    // y variance
    msg.pose.covariance[35] = 0.068;  // yaw variance
    initial_pose_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "Published initial pose (0, 0, 0)");
  }

  // ---------- Send one goal ----------
  void send_next_goal()
  {
    if (current_ >= waypoints_.size()) {
      if (!loop_) {
        RCLCPP_INFO(get_logger(), "Patrol complete. Shutting down.");
        rclcpp::shutdown();
        return;
      }
      current_ = 0;
      ++lap_;
      RCLCPP_INFO(get_logger(), "===== Starting lap %d =====", lap_);
    }

    const auto & wp = waypoints_[current_];

    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.pose.position.x = wp.x;
    goal.pose.pose.position.y = wp.y;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, wp.yaw);
    goal.pose.pose.orientation.x = q.x();
    goal.pose.pose.orientation.y = q.y();
    goal.pose.pose.orientation.z = q.z();
    goal.pose.pose.orientation.w = q.w();

    RCLCPP_INFO(get_logger(), "-> Waypoint %zu/%zu: (%.2f, %.2f, yaw %.2f)",
      current_ + 1, waypoints_.size(), wp.x, wp.y, wp.yaw);

    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

    options.goal_response_callback =
      [this](GoalHandle::SharedPtr handle) {
        if (!handle) {
          if (++reject_count_ <= 10) {
            RCLCPP_WARN(get_logger(),
              "Goal rejected (Nav2 still activating?), retrying in 2 s [%d/10]",
              reject_count_);
            schedule_next_goal(2.0);   // same waypoint, current_ not changed
          } else {
            RCLCPP_ERROR(get_logger(),
              "Goal rejected 10 times, skipping waypoint %zu", current_ + 1);
            reject_count_ = 0;
            ++current_;
            schedule_next_goal(pause_s_);
          }
          return;
        }
        reject_count_ = 0;   // accepted
      };
    options.result_callback =
      [this](const GoalHandle::WrappedResult & result) {
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(get_logger(), "   Reached waypoint %zu", current_ + 1);
            break;
          case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_WARN(get_logger(), "   Nav2 ABORTED waypoint %zu, skipping", current_ + 1);
            break;
          case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_WARN(get_logger(), "   Goal CANCELED, stopping patrol");
            return;
          default:
            RCLCPP_ERROR(get_logger(), "   Unknown result code");
            break;
        }
        ++current_;
        schedule_next_goal(pause_s_);
      };

    client_->async_send_goal(goal, options);
  }

  // Wait `seconds`, then send the next goal
  void schedule_next_goal(double seconds)
  {
    pause_timer_ = create_wall_timer(
      std::chrono::duration<double>(seconds),
      [this]() {
        pause_timer_->cancel();
        send_next_goal();
      });
  }

  // ---------- Members ----------
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
  rclcpp::TimerBase::SharedPtr startup_timer_;
  rclcpp::TimerBase::SharedPtr pause_timer_;

  std::vector<Waypoint> waypoints_;
  size_t current_ = 0;
  int lap_ = 1;
  int wait_count_ = 0;
  int reject_count_ = 0;
  bool loop_ = true;
  bool set_initial_pose_ = false;
  double pause_s_ = 2.0;
  std::chrono::steady_clock::time_point last_feedback_log_{};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PatrolNode>());
  rclcpp::shutdown();
  return 0;
}
