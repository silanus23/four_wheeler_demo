#include "four_wheeler_bringup/four_wheeler_kinematics.hpp"

#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace four_wheeler_bringup
{
void FourWheelerKinematics::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::vector<std::string> & traction_joint_names,
  const std::vector<std::string> & steering_joint_names)
{
  node_  = node;
  (void)traction_joint_names;
  (void)steering_joint_names;
}

void FourWheelerKinematics::update_reference(const geometry_msgs::msg::Twist & twist_msg, const rclcpp::Time & /*time*/)
{
  reference_twist_ = twist_msg;
}

void FourWheelerKinematics::update_measurements() {
    // CORRECTED: Use the actual joint names from your URDF
    measured_steering_angle_front_left = states["front_left_steering_joint/position"];
    measured_steering_angle_front_right = states["front_right_steering_joint/position"];
    measured_wheel_velocity_front_left = states["front_left_wheel_joint/velocity"];
    measured_wheel_velocity_front_right = states["front_right_wheel_joint/velocity"];

    measured_steering_angle_rear_left = states["rear_left_steering_joint/position"];
    measured_steering_angle_rear_right = states["rear_right_steering_joint/position"];
    measured_wheel_velocity_rear_left = states["rear_left_wheel_joint/velocity"];
    measured_wheel_velocity_rear_right = states["rear_right_wheel_joint/velocity"];
}

std::tuple<std::vector<double>, std::vector<double>> FourWheelerKinematics::get_commands(
    const double v_target, const double omega_target, const bool open_loop,
    const bool reduce_wheel_speed_until_steering_reached)
{
    (void)open_loop;
    (void)reduce_wheel_speed_until_steering_reached;
    update_measurements();

    // Handle straight-line driving
    if (std::abs(omega_target) < 1e-4)
    {
        double wheel_speed = v_target / wheel_radius_;
        std::vector<double> steering_commands = {0.0, 0.0, 0.0, 0.0};
        std::vector<double> traction_commands = {wheel_speed, wheel_speed, wheel_speed, wheel_speed};
        return std::make_tuple(traction_commands, steering_commands);
    }

    // Handle spin-in-place maneuver
    if (std::abs(v_target) < 1e-4)
    {
        const double turn_angle = M_PI / 4.0; // 45 degrees
        std::vector<double> steering_commands = {turn_angle, -turn_angle, -turn_angle, turn_angle};

        const double d = std::hypot(wheelbase_ / 2.0, track_width_ / 2.0);
        const double wheel_linear_vel = omega_target * d;
        const double wheel_angular_vel = wheel_linear_vel / wheel_radius_;

        std::vector<double> traction_commands = {
            -wheel_angular_vel, 
            wheel_angular_vel,
            wheel_angular_vel,
            -wheel_angular_vel
        };

        return std::make_tuple(traction_commands, steering_commands);
    }

    const double R = v_target / omega_target;
    double delta_front_left = std::atan(wheelbase_ / (R - track_width_ / 2.0));
    double delta_front_right = std::atan(wheelbase_ / (R + track_width_ / 2.0));
    double delta_rear_left = -std::atan(wheelbase_ / (R - track_width_ / 2.0));
    double delta_rear_right = -std::atan(wheelbase_ / (R + track_width_ / 2.0));

    const double v_diff = (omega_target * track_width_) / 2.0;
    const double v_left = v_target - v_diff;
    const double v_right = v_target + v_diff;
    const double phi_dot_left = v_left / wheel_radius_;
    const double phi_dot_right = v_right / wheel_radius_;

    std::vector<double> steering_commands = {
        std::clamp(delta_front_left, -max_steering_angle_, max_steering_angle_),
        std::clamp(delta_front_right, -max_steering_angle_, max_steering_angle_),
        std::clamp(delta_rear_left, -max_steering_angle_, max_steering_angle_),
        std::clamp(delta_rear_right, -max_steering_angle_, max_steering_angle_)
    };

    std::vector<double> traction_commands = {
        phi_dot_left,
        phi_dot_right,
        phi_dot_left,
        phi_dot_right
    };

    return std::make_tuple(traction_commands, steering_commands);
}

std::unique_ptr<nav_msgs::msg::Odometry> FourWheelerKinematics::get_odometry_message(
    const rclcpp::Duration & period)
{
    const double avg_left_omega = (measured_wheel_velocity_front_left + measured_wheel_velocity_rear_left) / 2.0;
    const double avg_right_omega = (measured_wheel_velocity_front_right + measured_wheel_velocity_rear_right) / 2.0;
    const double v_left_meas = avg_left_omega * wheel_radius_;
    const double v_right_meas = avg_right_omega * wheel_radius_;
    const double v_actual = (v_left_meas + v_right_meas) / 2.0;

    const double avg_front_steer_angle = (measured_steering_angle_front_left + measured_steering_angle_front_right) / 2.0;
    double omega_actual = 0.0;
    if (std::abs(avg_front_steer_angle) > 1e-4)
    {
        omega_actual = v_actual * std::tan(avg_front_steer_angle) / wheelbase_;
    }

    const double dt = period.seconds();
    const double delta_x = v_actual * std::cos(odom_heading_) * dt;
    const double delta_y = v_actual * std::sin(odom_heading_) * dt;
    const double delta_heading = omega_actual * dt;

    odom_x_ += delta_x;
    odom_y_ += delta_y;
    odom_heading_ += delta_heading;

    auto odom_msg = std::make_unique<nav_msgs::msg::Odometry>();
    odom_msg->header.stamp = node_->now();
    odom_msg->header.frame_id = "odom";
    odom_msg->child_frame_id = "base_link";

    odom_msg->pose.pose.position.x = odom_x_;
    odom_msg->pose.pose.position.y = odom_y_;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, odom_heading_);
    odom_msg->pose.pose.orientation = tf2::toMsg(q);

    odom_msg->twist.twist.linear.x = v_actual;
    odom_msg->twist.twist.angular.z = omega_actual;

    return odom_msg;
}

}  // namespace four_wheeler_kinematics_plugin

PLUGINLIB_EXPORT_CLASS(
  four_wheeler_bringup::FourWheelerKinematics, kinematic_model::KinematicModelBase)
  