/**
 * @file
 * JoyMapper node: turns two joysticks into a whole-rover drive command (tank-style driving)
 *
 * Runs on: the base station laptop
 * Started by: base_station_launch.py (run modes "base_station" and "hootl")
 *
 * Subscribes:
 *   joy0, joy1 (sensor_msgs/Joy) - one joystick each, published by the two joy_node drivers in the launch file
 *
 * Publishes:
 *   cmd_vel (geometry_msgs/Twist) - linear.x forward speed (m/s), angular.y turn rate (deg/s)
 *
 * Parameters:
 *   swap_joysticks (bool, default true) - swap which joystick drives which side (the GUI's Telemetry panel toggles this)
 *
 * How it connects to the system:
 *   - Each joystick's forward/back axis drives one side of the rover, like a tank
 *   - DriveTrainManager on the main computer turns cmd_vel into per-wheel speeds
 *   - Turn rate goes in angular.y because this code treats +Y as "up" (the ROS standard uses angular.z; see the README)
 */
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <utility>

namespace {

using SteadyClock = std::chrono::steady_clock;
constexpr auto kInputMaxAge = std::chrono::milliseconds(250);
constexpr auto kWatchdogPeriod = std::chrono::milliseconds(25);
constexpr std::size_t kDriveAxis = 1;

struct StickState {
    float axis = 0.0F;
    std::int64_t stampNs = 0;
    SteadyClock::time_point deadline{};

    bool fresh(SteadyClock::time_point now, std::int64_t nowNs) const
    {
        return now < deadline && std::chrono::nanoseconds(nowNs - stampNs) < kInputMaxAge;
    }
};

} // namespace

/**
 * Publishes a combined command only while both joysticks have fresh, validated input
 *
 * Syntax: deriving from rclcpp::Node makes the class itself the ROS node, so it calls create_subscription etc. directly
 */
class JoyMapper : public rclcpp::Node {
public:
    // Syntax: ": Node("joy_mapper")" passes the node's name to the rclcpp::Node base-class constructor
    JoyMapper() : Node("joy_mapper")
    {
        joy0_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "joy0", 10,
            [this](const sensor_msgs::msg::Joy& msg) { receiveInput(sticks_[0], msg); });
        joy1_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "joy1", 10,
            [this](const sensor_msgs::msg::Joy& msg) { receiveInput(sticks_[1], msg); });

        // System: DriveTrainManager on the main computer subscribes to this
        drive_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

        this->declare_parameter("swap_joysticks", true);
        watchdog_ = this->create_wall_timer(kWatchdogPeriod,
                                            [this]() { checkWatchdog(SteadyClock::now()); });
    }

private:
    /// Send one stop on leaving the ready state and require new neutral evidence from both sticks.
    void inhibit(std::int64_t nowNs)
    {
        for (auto& stick : sticks_) {
            stick.deadline = {};
        }
        acceptAfterNs_ = nowNs;
        if (ready_) {
            ready_ = false;
            drive_pub_->publish(geometry_msgs::msg::Twist{});
        }
    }

    bool bothFresh(SteadyClock::time_point now, std::int64_t nowNs) const
    {
        return sticks_[0].fresh(now, nowNs) && sticks_[1].fresh(now, nowNs);
    }

    /// Check both inputs before a callback can replace an expired sample.
    std::int64_t checkWatchdog(SteadyClock::time_point now)
    {
        const auto nowNs = this->now().nanoseconds();
        if (nowNs < lastClockNs_) {
            inhibit(nowNs);
            sticks_ = {}; // The old stamps belong to the previous clock epoch.
        }
        else if (ready_ && !bothFresh(now, nowNs)) {
            inhibit(nowNs);
        }
        lastClockNs_ = nowNs;
        return nowNs;
    }

    /// Reject stale or malformed inputs before combining the two drive axes.
    void receiveInput(StickState& stick, const sensor_msgs::msg::Joy& msg)
    {
        const auto receivedAt = SteadyClock::now();
        const auto nowNs = checkWatchdog(receivedAt);

        // System: joy_node stamps each message from the base station's ROS clock.
        const auto& stamp = msg.header.stamp;
        const auto stampNs = static_cast<std::int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
        if (stamp.nanosec >= 1000000000u || stampNs <= 0 || stampNs > nowNs) {
            inhibit(nowNs);
            return;
        }
        if (stampNs <= stick.stampNs || stampNs <= acceptAfterNs_) {
            return;
        }

        const auto age = std::chrono::nanoseconds(nowNs - stampNs);
        if (age >= kInputMaxAge || msg.axes.size() <= kDriveAxis) {
            inhibit(nowNs);
            return;
        }
        const auto axis = msg.axes[kDriveAxis];
        if (!std::isfinite(axis) || axis < -1.0F || axis > 1.0F) {
            inhibit(nowNs);
            return;
        }
        stick = {axis, stampNs, receivedAt + (kInputMaxAge - age)};

        if (!bothFresh(receivedAt, nowNs)) {
            return;
        }
        if (!ready_) {
            if (sticks_[0].axis == 0.0F && sticks_[1].axis == 0.0F) {
                ready_ = true;
                acceptAfterNs_ = nowNs; // The next deflection must be a new sample.
            }
            return;
        }
        sendCommand();
    }

    /// Publish the legacy tank-drive mapping using the latest valid axes.
    void sendCommand()
    {
        // Rover-centric coordinate system: +X is rover front, +Y is rover top, right handed
        geometry_msgs::msg::Twist cmd;

        auto joy_left = sticks_[0].axis;
        auto joy_right = sticks_[1].axis;

        auto flip_joystics = this->get_parameter("swap_joysticks");
        if (flip_joystics.as_bool()) {
            std::swap(joy_left, joy_right);
        }

        // Both sticks forward drives straight; one forward and one back spins in place
        cmd.linear.x = (joy_left + joy_right) / 2 * linearSensativity;
        cmd.angular.y = (joy_right - joy_left) / 2 * angularSensativity;

        drive_pub_->publish(cmd);
    }

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy0_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy1_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr drive_pub_;
    rclcpp::TimerBase::SharedPtr watchdog_;

    std::array<StickState, 2> sticks_{};
    std::int64_t lastClockNs_ = 0;
    std::int64_t acceptAfterNs_ = 0;
    bool ready_ = false;

    // Speed at 100% throttle, in m/s (the negative sign inverts the joystick's forward axis)
    const double linearSensativity = -1;
    // Turn rate at 100% twist, in deg/s
    const double angularSensativity = 120;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto joy_mapper = std::make_shared<JoyMapper>();
    rclcpp::spin(joy_mapper); // Runs callbacks until Ctrl+C
    rclcpp::shutdown();

    return 0;
}
