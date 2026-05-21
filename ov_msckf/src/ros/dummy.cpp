#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

class OdometryTransformer : public rclcpp::Node
{
public:
    OdometryTransformer()
        : Node("odometry_transformer")
    {
        // Static transform: Translation (x, y, z) and Rotation (qx, qy, qz, qw)
        static_transform_.setOrigin(tf2::Vector3(0.28, 0.0, 0.28));
        tf2::Quaternion q(0.0, 0.7071068, 0.0, 0.7071068);
        static_transform_.setRotation(q);

        // Subscribe to Odometry messages in the imu frame
        subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom_imu", 10, std::bind(&OdometryTransformer::odom_callback, this, std::placeholders::_1));

        // Publisher for Odometry messages in the base_footprint frame
        publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom_base_footprint", 10);
    }

private:
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // Create a new Odometry message to publish
        nav_msgs::msg::Odometry transformed_odom = *msg;

        // Transform the Pose
        tf2::Transform imu_pose;
        tf2::fromMsg(msg->pose.pose, imu_pose); // Convert Pose from msg to tf2::Transform

        // Apply the static transform
        tf2::Transform bf_pose = static_transform_ * imu_pose;
        transformed_odom.pose.pose = tf2::toMsg(bf_pose); // Convert back to geometry_msgs::Pose

        // Transform the Twist (linear and angular velocities)
        tf2::Vector3 linear_velocity(msg->twist.twist.linear.x, msg->twist.twist.linear.y, msg->twist.twist.linear.z);
        tf2::Vector3 angular_velocity(msg->twist.twist.angular.x, msg->twist.twist.angular.y, msg->twist.twist.angular.z);

        // Transform the velocities by rotating them with the static transform's rotation
        tf2::Vector3 transformed_linear_velocity = static_transform_.getBasis() * linear_velocity;
        tf2::Vector3 transformed_angular_velocity = static_transform_.getBasis() * angular_velocity;

        // Update the Twist in the transformed odometry
        transformed_odom.twist.twist.linear.x = transformed_linear_velocity.x();
        transformed_odom.twist.twist.linear.y = transformed_linear_velocity.y();
        transformed_odom.twist.twist.linear.z = transformed_linear_velocity.z();
        transformed_odom.twist.twist.angular.x = transformed_angular_velocity.x();
        transformed_odom.twist.twist.angular.y = transformed_angular_velocity.y();
        transformed_odom.twist.twist.angular.z = transformed_angular_velocity.z();

        // Update the frame_id and child_frame_id
        transformed_odom.header.frame_id = "base_footprint";
        transformed_odom.child_frame_id = "base_footprint";

        // Publish the transformed Odometry message
        publisher_->publish(transformed_odom);
    }

    // Static Transform (imu -> base_footprint)
    tf2::Transform static_transform_;

    // Subscriber and Publisher
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<OdometryTransformer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
