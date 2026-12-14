#include <array>
#include <cmath>
#include <chrono>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"

using namespace std::chrono_literals;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleLocalPosition;

class GoToPosition : public rclcpp::Node
{
    public:
        GoToPosition() : Node("goto_position_node")
        {
            auto qos = rclcpp::QoS(1).best_effort().transient_local();

            offboard_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", qos);
            setpoint_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", qos);
            cmd_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command_v1", qos);

            pos_sub_ = create_subscription<VehicleLocalPosition>(
                "/fmu/out/vehicle_local_position_v1", qos,
                [this](const VehicleLocalPosition::SharedPtr msg) {
                    pos_ = {msg->x, msg->y, msg->z};
                    has_pos_ = true;
                });


            goal_sub_ = create_subscription<geometry_msgs::msg::Point>(
                "/goal_point", 10,
                [this](const geometry_msgs::msg::Point::SharedPtr msg) {
                    target_ = {static_cast<float>(msg->x), static_cast<float>(msg->y), static_cast<float>(-msg->z)};
                    RCLCPP_INFO(get_logger(), "Received new goal: x=%.2f, y=%.2f, z=%.2f", target_[0], target_[1], target_[2]);
                });

            timer_ = create_wall_timer(
                100ms,
                [this](){
                    loop();
                }
            );
        }
    private:
        rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_pub_;
        rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_pub_;
        rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr cmd_pub_;
        rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr pos_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr goal_sub_;
        rclcpp::TimerBase::SharedPtr timer_;
        bool has_pos_ = false;
        std::array<float, 3> pos_;
        std::array<float, 3> target_ = {0.0f, 0.0f, -2.5f}; // Default target position
        int counter_ = 0;

        void loop(){
            publish_offboard_mode();
            publish_setpoint();

            if(counter_==10){
                publish_cmd(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f); // Set mode to OFFBOARD
                publish_cmd(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f); // Arm the drone
                RCLCPP_INFO(get_logger(), "Sent OFFBOARD mode and ARM command");
            }

            counter_++;

            if(has_pos_ && counter_ % 10 == 0){
                RCLCPP_INFO(get_logger(), "Current position: x=%.2f, y=%.2f, z=%.2f", pos_[0], pos_[1], pos_[2]);
            }
        }

        uint64_t now_us(){ return get_clock()->now().nanoseconds()/1000; }

        void publish_offboard_mode() {
            OffboardControlMode msg{};
            msg.position = true; //Activate position control
            msg.timestamp = now_us();
            offboard_pub_->publish(msg);
        }

        void publish_setpoint(){
            TrajectorySetpoint setpoint_msg;
            setpoint_msg.position = target_;
            setpoint_msg.velocity = {NAN, NAN, NAN};
            setpoint_msg.acceleration = {NAN, NAN, NAN};
            setpoint_msg.jerk = {NAN, NAN, NAN};
            setpoint_msg.yawspeed = NAN;
            setpoint_msg.yaw = NAN;
            setpoint_msg.timestamp = now_us();
            setpoint_pub_->publish(setpoint_msg);
        }

        void publish_cmd(uint32_t cmd, float param1=0.0f, float param2=0.0f){
            VehicleCommand cmd_msg{};
            cmd_msg.command = cmd;
            cmd_msg.param1 = param1;
            cmd_msg.param2 = param2;
            cmd_msg.target_system = 1;
            cmd_msg.target_component = 1;
            cmd_msg.source_system = 1;
            cmd_msg.source_component = 1;
            cmd_msg.from_external = true;
            cmd_msg.timestamp = now_us();
            cmd_pub_->publish(cmd_msg);
        }

};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GoToPosition>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}