#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

using namespace std::chrono_literals;

class DistanceController : public rclcpp::Node {
public:
  DistanceController(int scene_number)
      : Node("distance_controller_node"), scene_number_(scene_number) {
    SelectWaypoints();
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odometry/filtered", 10,
        std::bind(&DistanceController::odom_callback, this, std::placeholders::_1));
    timer_ = create_wall_timer(100ms, std::bind(&DistanceController::control_loop, this));
    RCLCPP_INFO(get_logger(),
                "Distance controller started: scene = %d, %zu waypoints, Kp = %.2f, Ki = %.2f, "
                "Kd = %.2f, max speed = %.2f",
                scene_number_, waypoints_.size(), kp_, ki_, kd_, max_speed_);
  }

private:
  void SelectWaypoints() {
    switch (scene_number_) {
    case 1:
      waypoints_ = {{0.0, 1.0, 0.0},  {0.0, -1.0, 0.0}, {0.0, -1.0, 0.0},
                    {0.0, 1.0, 0.0},  {1.0, 1.0, 0.0},  {-1.0, -1.0, 0.0},
                    {1.0, -1.0, 0.0}, {-1.0, 1.0, 0.0}, {1.0, 0.0, 0.0},
                    {-1.0, 0.0, 0.0}};
      max_speed_ = 0.8;
      break;
    case 2:
      waypoints_ = {{1.09, 0.0, 0.0}, {0.0, -0.64, 0.0}, {0.0, 0.64, 0.0}, {-1.09, 0.0, 0.0}};
      max_speed_ = 0.3;
      break;
    case 3:
      waypoints_ = {{0.93, 0.10, 0.0},   {0.87, 0.01, 0.0},   {0.07, -0.59, 0.0},
                    {-0.38, 0.09, 0.0},  {-0.02, -0.56, 0.0}, {0.42, 0.01, 0.0},
                    {-0.01, -0.63, 0.0}, {-0.41, 0.0, 0.0},   {0.0, -0.47, 0.0},
                    {-0.49, -0.01, 0.0}, {-0.07, 0.96, 0.0},  {-0.48, -0.01, 0.0},
                    {-0.02, 0.57, 0.0},  {-0.44, -0.01, 0.0}};
      max_speed_ = 0.3;
      break;
    case 4:
      waypoints_ = {{0.44, 0.01, 0.0},   {0.02, -0.57, 0.0},  {0.48, 0.01, 0.0},
                    {0.07, -0.96, 0.0},  {0.49, 0.01, 0.0},   {0.0, 0.47, 0.0},
                    {0.41, 0.0, 0.0},    {0.01, 0.63, 0.0},   {-0.42, -0.01, 0.0},
                    {0.02, 0.56, 0.0},   {0.38, -0.09, 0.0},  {-0.07, 0.59, 0.0},
                    {-0.87, -0.01, 0.0}, {-0.93, -0.10, 0.0}};
      max_speed_ = 0.3;
      break;
    default:
      RCLCPP_ERROR(get_logger(), "Invalid Scene Number: %d", scene_number_);
    }
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    x_ = msg->pose.pose.position.x;
    y_ = msg->pose.pose.position.y;
    tf2::Quaternion q(msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
                      msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
    double roll, pitch;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw_);
    odom_received_ = true;
  }

  double normalize(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  void control_loop() {
    if (!odom_received_) {
      return;
    }

    geometry_msgs::msg::Twist cmd;
    if (index_ >= waypoints_.size()) {
      cmd_vel_pub_->publish(cmd);
      RCLCPP_INFO(get_logger(), "All %zu waypoints done, final x = %.3f, y = %.3f, yaw = %.3f",
                  waypoints_.size(), x_, y_, yaw_);
      timer_->cancel();
      rclcpp::shutdown();
      return;
    }

    if (!segment_started_) {
      start_segment();
    }

    const double ex = target_x_ - x_;
    const double ey = target_y_ - y_;
    const double distance = std::hypot(ex, ey);
    const double traveled = std::hypot(x_ - start_x_, y_ - start_y_);

    if (!reached_ && distance < tolerance_) {
      reached_ = true;
      const double seconds = (now() - segment_start_time_).seconds();
      RCLCPP_INFO(get_logger(),
                  "Reached waypoint %zu in %.1f s: traveled = %.3f, distance left = %.3f, "
                  "yaw error = %.3f",
                  index_ + 1, seconds, traveled, distance, normalize(hold_yaw_ - yaw_));
    }

    if (reached_) {
      cmd_vel_pub_->publish(cmd);
      pause_ticks_++;
      if (pause_ticks_ >= pause_ticks_max_) {
        RCLCPP_INFO(get_logger(), "Waypoint %zu settled: traveled = %.3f, distance left = %.3f",
                    index_ + 1, traveled, distance);
        index_++;
        segment_started_ = false;
      }
      return;
    }

    integral_ += dt_ * distance;
    integral_ = std::min(integral_, integral_max_);
    const double derivative = (distance - prev_error_) / dt_;
    prev_error_ = distance;

    const double p_term = kp_ * distance;
    const double i_term = ki_ * integral_;
    const double d_term = kd_ * derivative;
    double speed = p_term + i_term + d_term;
    speed = std::clamp(speed, 0.0, max_speed_);

    const double ex_robot = std::cos(yaw_) * ex + std::sin(yaw_) * ey;
    const double ey_robot = -std::sin(yaw_) * ex + std::cos(yaw_) * ey;
    cmd.linear.x = speed * ex_robot / distance;
    cmd.linear.y = speed * ey_robot / distance;

    const double yaw_error = normalize(hold_yaw_ - yaw_);
    cmd.angular.z = std::clamp(kp_yaw_ * yaw_error, -max_yaw_rate_, max_yaw_rate_);
    cmd_vel_pub_->publish(cmd);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                         "left = %.3f | P = %.3f, I = %.3f, D = %.3f -> speed = %.3f | yaw error = %.3f",
                         distance, p_term, i_term, d_term, speed, yaw_error);
  }

  void start_segment() {
    const std::vector<double> &wp = waypoints_[index_];
    const double dx = wp[0];
    const double dy = wp[1];
    if (index_ == 0) {
      target_x_ = x_;
      target_y_ = y_;
      hold_yaw_ = yaw_;
    }
    start_x_ = x_;
    start_y_ = y_;
    target_x_ += std::cos(hold_yaw_) * dx - std::sin(hold_yaw_) * dy;
    target_y_ += std::sin(hold_yaw_) * dx + std::cos(hold_yaw_) * dy;
    integral_ = 0.0;
    prev_error_ = std::hypot(target_x_ - x_, target_y_ - y_);
    reached_ = false;
    pause_ticks_ = 0;
    segment_start_time_ = now();
    segment_started_ = true;
    RCLCPP_INFO(get_logger(), "Waypoint %zu: dx = %.2f, dy = %.2f -> target x = %.3f, y = %.3f",
                index_ + 1, dx, dy, target_x_, target_y_);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  int scene_number_;
  double x_ = 0.0;
  double y_ = 0.0;
  double yaw_ = 0.0;
  bool odom_received_ = false;

  std::vector<std::vector<double>> waypoints_;
  size_t index_ = 0;
  bool segment_started_ = false;
  bool reached_ = false;
  int pause_ticks_ = 0;
  const int pause_ticks_max_ = 30;
  rclcpp::Time segment_start_time_;
  double start_x_ = 0.0;
  double start_y_ = 0.0;
  double target_x_ = 0.0;
  double target_y_ = 0.0;
  double hold_yaw_ = 0.0;

  const double kp_ = 1.5;
  const double ki_ = 0.1;
  const double kd_ = 0.4;
  const double dt_ = 0.1;
  double max_speed_ = 0.8;
  const double integral_max_ = 0.5;
  const double tolerance_ = 0.01;
  const double kp_yaw_ = 1.0;
  const double max_yaw_rate_ = 0.5;
  double integral_ = 0.0;
  double prev_error_ = 0.0;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int scene_number = 1;
  if (argc > 1) {
    scene_number = std::atoi(argv[1]);
  }
  auto node = std::make_shared<DistanceController>(scene_number);
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}