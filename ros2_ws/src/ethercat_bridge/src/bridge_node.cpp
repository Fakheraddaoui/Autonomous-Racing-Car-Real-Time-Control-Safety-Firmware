#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "ethercat_bridge/pdo_codec.hpp"

using namespace std::chrono_literals;

// In production this wraps SOEM (ec_init/ec_config_map/ec_send_processdata).
// Here the transport is abstracted behind read_pdo()/write_pdo() so the node
// can run against a simulated bus in CI.
extern "C" {
    int  ec_bus_read(uint8_t* buf, std::size_t len);
    int  ec_bus_write(const uint8_t* buf, std::size_t len);
}

class BridgeNode : public rclcpp::Node {
public:
    BridgeNode() : Node("ethercat_bridge")
    {
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::SensorDataQoS());
        cmd_sub_  = create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10, [this](geometry_msgs::msg::Twist::SharedPtr) { /* forward to bus */ });
        timer_ = create_wall_timer(1ms, [this] { cycle(); });
    }

private:
    void cycle()
    {
        uint8_t buf[64];
        const int n = ec_bus_read(buf, sizeof(buf));
        if (n <= 0) return;
        if (auto fb = ecb::decode_pdo(buf, static_cast<std::size_t>(n)); fb && fb->operational) {
            nav_msgs::msg::Odometry odom;
            odom.header.stamp = now();
            odom.header.frame_id = "odom";
            odom_pub_->publish(odom);
        }
    }

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BridgeNode>());
    rclcpp::shutdown();
    return 0;
}
