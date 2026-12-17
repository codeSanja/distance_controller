#include <chrono>
#include <cmath>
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
  DistanceController() : Node("distance_controller_node") {
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odometry/filtered", 10,
        std::bind(&DistanceController::odom_callback, this, std::placeholders::_1));
    timer_ = create_wall_timer(100ms, std::bind(&DistanceController::control_loop, this));
    RCLCPP_INFO(get_logger(), "Distance controller started");
  }

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    x_ = msg->pose.pose.position.x;
    y_ = msg->pose.pose.position.y;
    tf2::Quaternion q(msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
                      msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
    double roll, pitch;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw_);
    odom_received_ = true;
  }

  void control_loop() {
    if (!odom_received_) {
      return;
    }
    if (!segment_started_) {
      start_segment();
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                         "x = %.3f, y = %.3f, yaw = %.3f | target x = %.3f, y = %.3f",
                         x_, y_, yaw_, target_x_, target_y_);
  }

  void start_segment() {
    const std::vector<double> &wp = waypoints_[index_];
    const double dx = wp[0];
    const double dy = wp[1];
    target_x_ = x_ + std::cos(yaw_) * dx - std::sin(yaw_) * dy;
    target_y_ = y_ + std::sin(yaw_) * dx + std::cos(yaw_) * dy;
    segment_started_ = true;
    RCLCPP_INFO(get_logger(), "Waypoint %zu: dx = %.2f, dy = %.2f -> target x = %.3f, y = %.3f",
                index_ + 1, dx, dy, target_x_, target_y_);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  double x_ = 0.0;
  double y_ = 0.0;
  double yaw_ = 0.0;
  bool odom_received_ = false;

  const std::vector<std::vector<double>> waypoints_ = {
      {0.0, 1.0, 0.0},   {0.0, -1.0, 0.0},
      {0.0, -1.0, 0.0},  {0.0, 1.0, 0.0},
      {1.0, 1.0, 0.0},   {-1.0, -1.0, 0.0},
      {1.0, -1.0, 0.0},  {-1.0, 1.0, 0.0},
      {1.0, 0.0, 0.0},   {-1.0, 0.0, 0.0}};
  size_t index_ = 0;
  bool segment_started_ = false;
  double target_x_ = 0.0;
  double target_y_ = 0.0;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DistanceController>());
  rclcpp::shutdown();
  return 0;
}