#include "cybership_mocap/cybership_mocap.hpp"

CybershipMocap::CybershipMocap() : Node("cybership_mocap")
{

    m_config.declare(std::move(*this));

    m_config.update(std::move(*this));

    m_mocap_sub = this->create_subscription<mocap4r2_interfaces::msg::RigidBodies>(
        "rigid_bodies", 10, std::bind(&CybershipMocap::f_mocapCallback, this, std::placeholders::_1));

    m_pose_pub = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(m_config.topic_name, 10);

    m_tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);


}

const mocap4r2_interfaces::msg::RigidBody * CybershipMocap::f_findBody(
    const mocap4r2_interfaces::msg::RigidBodies & msg) const
{
    for (const auto & rb : msg.rigid_bodies) {
        if (rb.name == m_config.rigid_body_name) {
            return &rb;
        }
    }

    // A number is the position of the body in the list of the mocap system
    for (size_t i = 0; i < msg.rigid_bodies.size(); i++) {
        if (std::to_string(i) == m_config.rigid_body_name) {
            return &msg.rigid_bodies[i];
        }
    }
    return nullptr;
}

void CybershipMocap::f_mocapCallback(const mocap4r2_interfaces::msg::RigidBodies::SharedPtr msg)
{
    const auto * rb = f_findBody(*msg);

    if (!m_body_reported || rb == nullptr) {
        std::string names;
        for (const auto & body : msg->rigid_bodies) {
            names += " '" + body.name + "'";
        }
        if (rb == nullptr) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Rigid body '%s' not found. The mocap system has:%s",
                m_config.rigid_body_name.c_str(), names.c_str());
            return;
        }
        RCLCPP_INFO(get_logger(), "Tracking rigid body '%s'. The mocap system has:%s",
            rb->name.c_str(), names.c_str());
        m_body_reported = true;
    }

    // The pose is not measured but at the origin when the body is not tracked
    if (!rb->tracking_valid) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "The mocap system lost rigid body '%s'", rb->name.c_str());
        return;
    }

    // The mocap system can be much faster than the rate the localization is tuned for
    if (m_config.publish_rate > 0.0) {
        const auto now = get_clock()->now();
        if (now < m_next_publish) {
            return;
        }
        const auto period = rclcpp::Duration::from_seconds(1.0 / m_config.publish_rate);
        m_next_publish += period;
        if (m_next_publish < now) {
            m_next_publish = now + period;
        }
    }

    if (m_config.publish_tf) {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = msg->header.stamp;
        transform.header.frame_id = m_config.world_frame;
        transform.child_frame_id = m_config.base_frame;
        transform.transform.translation.x = rb->pose.position.x;
        transform.transform.translation.y = rb->pose.position.y;
        transform.transform.translation.z = rb->pose.position.z;
        transform.transform.rotation = rb->pose.orientation;
        m_tf_broadcaster->sendTransform(transform);
    }

    geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
    pose_msg.header.stamp = msg->header.stamp;
    pose_msg.header.frame_id = m_config.world_frame;
    pose_msg.pose.pose = rb->pose;
    m_pose_pub->publish(pose_msg);
}

void CybershipMocap::Config::declare(CybershipMocap && node)
{
    if(!node.has_parameter("world_frame")) {
        node.declare_parameter("world_frame", world_frame);
    }
    if(!node.has_parameter("base_frame")) {
        node.declare_parameter("base_frame", base_frame);
    }
    if(!node.has_parameter("rigid_body_name")) {
        node.declare_parameter("rigid_body_name", rigid_body_name);
    }
    if(!node.has_parameter("topic_name")) {
        node.declare_parameter("topic_name", topic_name);
    }
    if(!node.has_parameter("publish_tf")) {
        node.declare_parameter("publish_tf", publish_tf);
    }
    if(!node.has_parameter("publish_rate")) {
        node.declare_parameter("publish_rate", 10.0);
    }
}

void CybershipMocap::Config::update(CybershipMocap && node)
{
    node.get_parameter("world_frame", world_frame);
    node.get_parameter("base_frame", base_frame);
    node.get_parameter("rigid_body_name", rigid_body_name);
    node.get_parameter("topic_name", topic_name);
    node.get_parameter("publish_tf", publish_tf);
    node.get_parameter("publish_rate", publish_rate);
}