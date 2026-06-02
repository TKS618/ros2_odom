#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"

class MicroRosTeensyInterface : public rclcpp::Node
{
public:
  MicroRosTeensyInterface()
  : Node("micro_ros_teensy_interface")
  {
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 20.0);
    linear_x_ = declare_parameter<double>("linear_x", 0.0);
    angular_z_ = declare_parameter<double>("angular_z", 0.0);
    log_odom_ = declare_parameter<bool>("log_odom", true);
    log_period_sec_ = declare_parameter<double>("log_period_sec", 1.0);
    use_sensor_qos_ = declare_parameter<bool>("use_sensor_qos", true);

    if (publish_rate_hz_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "publish_rate_hz must be positive. Using 20.0 Hz.");
      publish_rate_hz_ = 20.0;
    }

    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());

    rclcpp::QoS odom_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    if (use_sensor_qos_) {
      odom_qos = rclcpp::SensorDataQoS();
    }

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, odom_qos,
      std::bind(&MicroRosTeensyInterface::odomCallback, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    cmd_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&MicroRosTeensyInterface::publishCmdVel, this));

    parameter_callback_handle_ = add_on_set_parameters_callback(
      std::bind(&MicroRosTeensyInterface::onParameterUpdate, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Publishing %s and subscribing %s. Run micro_ros_agent serial on the Raspberry Pi.",
      cmd_vel_topic_.c_str(), odom_topic_.c_str());
  }

private:
  void publishCmdVel()
  {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = linear_x_;
    cmd.angular.z = angular_z_;
    cmd_vel_pub_->publish(cmd);
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    latest_odom_ = *msg;

    if (!log_odom_) {
      return;
    }

    const double now = get_clock()->now().seconds();
    if ((now - last_odom_log_time_) < log_period_sec_) {
      return;
    }
    last_odom_log_time_ = now;

    const auto & position = msg->pose.pose.position;
    const auto & orientation = msg->pose.pose.orientation;
    const double siny_cosp = 2.0 * (orientation.w * orientation.z + orientation.x * orientation.y);
    const double cosy_cosp = 1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z);
    const double yaw = std::atan2(siny_cosp, cosy_cosp);

    RCLCPP_INFO(
      get_logger(),
      "odom: x=%.3f y=%.3f yaw=%.3f rad, vx=%.3f wz=%.3f",
      position.x, position.y, yaw,
      msg->twist.twist.linear.x, msg->twist.twist.angular.z);
  }

  rcl_interfaces::msg::SetParametersResult onParameterUpdate(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto & parameter : parameters) {
      if (parameter.get_name() == "linear_x") {
        linear_x_ = parameter.as_double();
      } else if (parameter.get_name() == "angular_z") {
        angular_z_ = parameter.as_double();
      } else if (parameter.get_name() == "log_odom") {
        log_odom_ = parameter.as_bool();
      } else if (parameter.get_name() == "log_period_sec") {
        const double value = parameter.as_double();
        if (value <= 0.0) {
          result.successful = false;
          result.reason = "log_period_sec must be positive";
          return result;
        }
        log_period_sec_ = value;
      }
    }

    return result;
  }

  std::string cmd_vel_topic_;
  std::string odom_topic_;
  double publish_rate_hz_;
  double linear_x_;
  double angular_z_;
  bool log_odom_;
  double log_period_sec_;
  bool use_sensor_qos_;
  double last_odom_log_time_ = 0.0;

  nav_msgs::msg::Odometry latest_odom_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr cmd_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MicroRosTeensyInterface>());
  rclcpp::shutdown();
  return 0;
}
