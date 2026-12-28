#pragma once

#include "chrono"
#include "functional"
#include "memory"
#include "string"

#include "rclcpp/rclcpp.hpp"
#include "mocap4r2_interfaces/msg/rigid_bodies.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"


class CybershipMocap : public rclcpp::Node {
private:

    struct Config {
        std::string world_frame;

        std::string base_frame;

        std::string rigid_body_name;

        std::string topic_name;

        bool publish_tf;

        double publish_rate;

        void declare(CybershipMocap && node);

        void update(CybershipMocap && node);
    };

    Config m_config;

    rclcpp::Subscription<mocap4r2_interfaces::msg::RigidBodies>::SharedPtr m_mocap_sub;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odom_pub;

    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr m_pose_pub;

    std::unique_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;

    rclcpp::Time m_next_publish{0, 0, RCL_ROS_TIME};

    bool m_body_reported = false;

    const mocap4r2_interfaces::msg::RigidBody * f_findBody(
        const mocap4r2_interfaces::msg::RigidBodies & msg) const;

    void f_mocapCallback(const mocap4r2_interfaces::msg::RigidBodies::SharedPtr msg);

public:
    CybershipMocap();


};