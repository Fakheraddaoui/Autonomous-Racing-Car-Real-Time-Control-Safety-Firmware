#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include "racing_path_planner/pure_pursuit.hpp"

using namespace std::chrono_literals;

class PlannerNode : public rclcpp::Node {
public:
    PlannerNode() : Node("racing_path_planner"),
        pp_(declare_parameter("wheelbase", 0.26),
            declare_parameter("lookahead_min", 0.5),
            declare_parameter("lookahead_gain", 0.4),
            declare_parameter("max_steer", 0.45))
    {
        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        hb_pub_  = create_publisher<geometry_msgs::msg::Twist>("heartbeat", 10);

        path_sub_ = create_subscription<nav_msgs::msg::Path>(
            "planned_path", 10, [this](nav_msgs::msg::Path::SharedPtr msg) {
                std::vector<racing::Point2D> pts;
                pts.reserve(msg->poses.size());
                for (auto& ps : msg->poses)
                    pts.push_back({ps.pose.position.x, ps.pose.position.y});
                pp_.setPath(std::move(pts));
            });

        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::SharedPtr msg) {
                state_.pos = {msg->pose.pose.position.x, msg->pose.pose.position.y};
                const auto& q = msg->pose.pose.orientation;
                state_.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                state_.speed = msg->twist.twist.linear.x;
            });

        timer_ = create_wall_timer(20ms, [this] {
            if (auto cmd = pp_.compute(state_)) {
                geometry_msgs::msg::Twist t;
                t.linear.x  = cmd->target_speed;
                t.angular.z = cmd->steering_angle;
                cmd_pub_->publish(t);
            }
            hb_pub_->publish(geometry_msgs::msg::Twist{}); // watchdog heartbeat
        });
    }

private:
    racing::PurePursuit pp_;
    racing::VehicleState state_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_, hb_pub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PlannerNode>());
    rclcpp::shutdown();
    return 0;
}
