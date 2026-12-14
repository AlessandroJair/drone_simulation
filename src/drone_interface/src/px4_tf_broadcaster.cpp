#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include "px4_msgs/msg/vehicle_local_position.hpp"
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <Eigen/Geometry>

using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleAttitude;

class Px4TfBroadcaster : public rclcpp::Node
{
    public:
        Px4TfBroadcaster() : Node("px4_tf_broadcaster")
        {
            auto qos = rclcpp::QoS(1).best_effort().transient_local();
            tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

            pos_sub_ = create_subscription<VehicleLocalPosition>(
                "/fmu/out/vehicle_local_position_v1", qos,
                [this](const VehicleLocalPosition::SharedPtr msg) {
                    p_ = Eigen::Vector3d(msg->y, msg->x, -msg->z);
                    publish();
                }
            );

            att_sub_ = create_subscription<VehicleAttitude>(
                "/fmu/out/vehicle_attitude", qos,
                [this](const VehicleAttitude::SharedPtr msg) {
                    Eigen::Quaterniond q_ned_frd(msg->q[0], msg->q[1], msg->q[2], msg->q[3]);
                    static const Eigen::Quaterniond q_enu_ned(0, M_SQRT1_2, M_SQRT1_2, 0);
                    static const Eigen::Quaterniond q_frd_flu(0, 1, 0, 0);
                    q_ = (q_enu_ned * q_ned_frd * q_frd_flu).normalized();
                    have_att_ = true;
                }
            );
        }
    private:
        std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
        rclcpp::Subscription<VehicleLocalPosition>::SharedPtr pos_sub_;
        rclcpp::Subscription<VehicleAttitude>::SharedPtr att_sub_;
        Eigen::Quaterniond q_ {1, 0, 0, 0};
        Eigen::Vector3d p_ {0, 0, 0};
        bool have_att_ = false;

        void publish(){
            if(!have_att_) return;

            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = now();
            t.header.frame_id = "map";
            t.child_frame_id = "base_link";
            t.transform.translation.x = p_.x();
            t.transform.translation.y = p_.y();
            t.transform.translation.z = p_.z();
            t.transform.rotation.x = q_.x();
            t.transform.rotation.y = q_.y();
            t.transform.rotation.z = q_.z();
            t.transform.rotation.w = q_.w();

            tf_->sendTransform(t);
        }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Px4TfBroadcaster>());
    rclcpp::shutdown();
    return 0;
}