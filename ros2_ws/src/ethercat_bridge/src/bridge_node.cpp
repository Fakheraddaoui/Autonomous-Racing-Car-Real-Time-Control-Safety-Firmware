#include <cstddef>
#include <cstdint>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "ethercat_bridge/pdo_codec.hpp"

using namespace std::chrono_literals;

// In production these wrap SOEM (ec_init/ec_config_map/ec_send_processdata).
// For CI and bench testing they are a silent simulated bus; swap the bodies
// for the SOEM-backed implementation in the hardware build (see docs).
static int ec_bus_read(uint8_t*, std::size_t) { return 0; }
static int ec_bus_write(const uint8_t*, std::size_t len) { return static_cast<int>(len); }

class BridgeNode : public rclcpp::Node {
public:
    BridgeNode() : Node("ethercat_bridge")
    {
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::SensorDataQoS());
        cmd_sub_  = create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10, [this](geometry_msgs::msg::Twist::SharedPtr msg) {
                uint8_t out[16];
                const auto n = ecb::encode_cmd(msg->linear.x, msg->angular.z, out, sizeof(out));
                if (n > 0) ec_bus_write(out, n);
            });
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
