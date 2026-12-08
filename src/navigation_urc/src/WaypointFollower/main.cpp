/**
 * @file
 * WaypointFollower node: drives the rover toward one GNSS (GPS) waypoint
 *
 * Runs on: the main computer on the rover, or anywhere in simulation
 * Started by: navigation_launch.py, navigation_sim_launch.py, or stage1_waypoint_mock.launch.py
 *
 * Subscribes:
 *   gps_data (cross_pkg_messages/GPSData) - current position (lla.x = latitude, lla.y = longitude) and course
 *
 * Publishes:
 *   cmd_vel (geometry_msgs/Twist) by default, or cmd_vel_stamped (geometry_msgs/TwistStamped)
 *   waypoint_command (cross_pkg_messages/WaypointCommand) in the opt-in waypoint mock launch
 *   linear.x is forward speed in m/s; angular.z is counterclockwise yaw rate in rad/s
 *
 * Parameters:
 *   target_lat, target_lon (degrees) - the waypoint; arrival_radius_m (meters) - how close counts as arrived
 *   publish_stamped_cmd_vel - startup-only system-time TwistStamped output
 *   publish_waypoint_command - include GPS continuity for the Stage 1 waypoint mock
 *
 * How it connects to the system:
 *   - In simulation, fake_gps_node.py reads this node's cmd_vel and publishes where the rover would be
 *   - The Stage 1 mock launch routes stamped commands to /dcs_stage1/waypoint_command
 *   - On the rover, cmd_vel goes to DriveTrainManager, which turns with angular.y in deg/s instead of angular.z
 *   - So on real hardware this node's turn commands are currently ignored (see "Known integration issues" in the README)
 *
 * Reference for the formulas: https://www.movable-type.co.uk/scripts/latlong.html
 */
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "cross_pkg_messages/msg/gps_data.hpp"
#include "cross_pkg_messages/msg/waypoint_command.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <vector>

namespace {

using SteadyClock = std::chrono::steady_clock;
constexpr auto kGpsMaxAge = std::chrono::milliseconds(500);
constexpr std::uint8_t kValidFixStatus =
    1; // Matches FakeGPS; the field receiver must use the same convention.

/// Check that a latitude and longitude are finite and within their degree ranges.
bool validCoordinates(double latitude, double longitude)
{
    return std::isfinite(latitude) && std::abs(latitude) <= 90.0 && std::isfinite(longitude) &&
           std::abs(longitude) <= 180.0;
}

/// Reject partial waypoint changes before ROS commits any parameter in the transaction.
rcl_interfaces::msg::SetParametersResult
validateParameterUpdate(const std::vector<rclcpp::Parameter>& parameters)
{
    rcl_interfaces::msg::SetParametersResult result;
    std::optional<double> latitude;
    std::optional<double> longitude;
    for (const auto& parameter : parameters) {
        const auto& name = parameter.get_name();
        if (name != "target_lat" && name != "target_lon" && name != "arrival_radius_m") {
            continue;
        }
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
            result.reason = name + " must be a double";
            return result;
        }
        const double value = parameter.as_double();
        if (name == "target_lat") {
            latitude = value;
        }
        else if (name == "target_lon") {
            longitude = value;
        }
        else if (!std::isfinite(value) || value <= 0.0) {
            result.reason = "arrival_radius_m must be finite and positive";
            return result;
        }
    }
    if (latitude.has_value() != longitude.has_value()) {
        result.reason = "Update target_lat and target_lon together with set_parameters_atomically";
        return result;
    }
    if (latitude && !validCoordinates(*latitude, *longitude)) {
        result.reason =
            "Waypoint requires finite latitude in [-90, 90] and longitude in [-180, 180]";
        return result;
    }
    result.successful = true;
    return result;
}

/**
 * Compute the great-circle distance and initial compass bearing from one GNSS point to another
 *
 * Treats the Earth as a sphere, which is accurate enough at URC distances (under ~2 km)
 *
 * Parameters (inputs):
 *   lat1, lon1 - starting point (the rover) in degrees
 *   lat2, lon2 - goal point (the waypoint) in degrees
 *   outDistanceMeters - set to the distance in meters (output)
 *   outBearingDegrees - set to the compass bearing in degrees, 0 = north, 90 = east (output)
 *
 * Steps:
 *   1. Convert the latitudes and the latitude/longitude differences to radians
 *   2. Haversine formula for distance
 *   3. Initial-bearing formula, normalized from (-180, 180] to [0, 360)
 */
// Syntax: "double &outDistanceMeters" is a reference parameter, so assigning to it changes the caller's variable
void computeBearingAndDistance(double lat1, double lon1, double lat2, double lon2,
                               double& outDistanceMeters, double& outBearingDegrees)
{
    // Syntax: constexpr means the value is fixed at compile time
    constexpr double EARTH_RADIUS_M = 6371000.0; // Mean Earth radius in meters

    // Trig functions take radians; degrees * pi / 180 converts
    double phi1 = lat1 * M_PI / 180.0;
    double phi2 = lat2 * M_PI / 180.0;
    double dPhi = (lat2 - lat1) * M_PI / 180.0;
    double dLambda = (lon2 - lon1) * M_PI / 180.0;

    // Haversine: a = sin^2(dPhi/2) + cos(phi1) * cos(phi2) * sin^2(dLambda/2); c = 2 * atan2(sqrt(a), sqrt(1-a)); d = R * c
    // It gives the shortest distance along the Earth's surface between two latitude/longitude points
    double a = std::sin(dPhi / 2.0) * std::sin(dPhi / 2.0) +
               std::cos(phi1) * std::cos(phi2) * std::sin(dLambda / 2.0) * std::sin(dLambda / 2.0);
    a = std::clamp(a, 0.0, 1.0); // Keep roundoff near antipodes inside the square-root domain.
    double c = 2.0 * std::atan2(std::sqrt(a), std::sqrt(1.0 - a));
    outDistanceMeters = EARTH_RADIUS_M * c;

    // Initial bearing: theta = atan2(sin(dLambda) * cos(phi2), cos(phi1) * sin(phi2) - sin(phi1) * cos(phi2) * cos(dLambda))
    double y = std::sin(dLambda) * std::cos(phi2);
    double x =
        std::cos(phi1) * std::sin(phi2) - std::sin(phi1) * std::cos(phi2) * std::cos(dLambda);
    double theta = std::atan2(y, x);
    // Adding 360 then taking the remainder maps negative angles (west of north) into [0, 360)
    outBearingDegrees = std::fmod((theta * 180.0 / M_PI) + 360.0, 360.0);
}

/**
 * Proportional controller: turn toward the target and drive forward, slowing down when pointed the wrong way
 *
 * Parameters (inputs):
 *   distanceMeters - distance to the target
 *   bearingDegrees - compass bearing to the target
 *   headingDegrees - compass direction the rover is currently moving
 *
 * Return value:
 *   the drive command (linear.x in m/s, angular.z in rad/s)
 *
 * Steps:
 *   1. Heading error = bearing - heading, wrapped into [-180, 180] so the rover always turns the short way
 *   2. Turn rate proportional to the heading error, clamped, and sign-flipped into ROS's counterclockwise-positive angular.z
 *   3. Forward speed proportional to distance, scaled down to 0 as the heading error reaches 90 degrees
 */
geometry_msgs::msg::Twist computeDriveCommand(double distanceMeters, double bearingDegrees,
                                              double headingDegrees)
{
    geometry_msgs::msg::Twist cmd{};

    const double maxLinearSpeed = 0.6;  // m/s
    const double maxAngularSpeed = 0.8; // rad/s
    const double kAngular = 0.03;       // rad/s per degree of heading error
    const double kLinear = 0.3;         // (m/s) per meter of distance

    double headingError = std::fmod(bearingDegrees - headingDegrees + 180.0, 360.0);
    // Syntax: std::fmod keeps the sign of its first argument, so a negative result needs +360 to wrap
    if (headingError < 0) {
        headingError += 360.0;
    }
    headingError -= 180.0;

    // Negating to convert between conventions (the minus sign below)
    // A positive compass heading error means the target is clockwise, to the right
    // ROS's angular.z is counterclockwise-positive (REP 103), so turning right needs a negative angular.z
    // Without the minus sign the rover turns away from the target and settles facing directly opposite it
    // Syntax: std::clamp(value, low, high) limits value to the range [low, high]
    cmd.angular.z = -std::clamp(kAngular * headingError, -maxAngularSpeed, maxAngularSpeed);

    double headingErrorAbs = std::abs(headingError);
    double forwardScale =
        std::max(0.0, 1.0 - headingErrorAbs / 90.0); // 0 at 90+ degrees off, 1 when on heading
    cmd.linear.x = std::clamp(kLinear * distanceMeters, 0.0, maxLinearSpeed) * forwardScale;

    return cmd;
}

} // namespace

/**
 * Steps:
 *   1. Start ROS, declare the waypoint parameters, and set up the publisher and GPS subscription
 *   2. At 10 Hz, process callbacks and check the configured waypoint and latest GPS fix
 *   3. Publish zero unless both inputs are usable and the rover is outside the arrival radius
 */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("WaypointFollower");

    RCLCPP_INFO(node->get_logger(), "WaypointFollower is running");

    // Syntax: declare_parameter<double>(name, default) registers a parameter that launch files or the CLI can set
    const double unset = std::numeric_limits<double>::quiet_NaN();
    node->declare_parameter<double>("target_lat", unset);
    node->declare_parameter<double>("target_lon", unset);
    node->declare_parameter<double>("arrival_radius_m", 3.0);
    rcl_interfaces::msg::ParameterDescriptor outputMode;
    outputMode.read_only = true;
    const bool publishStamped =
        node->declare_parameter("publish_stamped_cmd_vel", false, outputMode);
    const bool publishWaypoint =
        node->declare_parameter("publish_waypoint_command", false, outputMode);
    if (publishStamped && publishWaypoint) {
        RCLCPP_ERROR(node->get_logger(), "Select only one stamped output format");
        return 1;
    }
    const auto parameterCallback = node->add_on_set_parameters_callback(validateParameterUpdate);

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmdVelPublisher;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr stampedPublisher;
    using WaypointCommand = cross_pkg_messages::msg::WaypointCommand;
    rclcpp::Publisher<WaypointCommand>::SharedPtr waypointPublisher;
    if (publishWaypoint) {
        waypointPublisher = node->create_publisher<WaypointCommand>("waypoint_command", 1);
    }
    else if (publishStamped) {
        stampedPublisher =
            node->create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel_stamped", 1);
    }
    else {
        // System: DriveTrainManager (real rover) or fake_gps_node.py (simulation) reads cmd_vel.
        cmdVelPublisher = node->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    }

    // System: Stage 1 compares command stamps against system time, as does its mock GPS source.
    auto controlClock =
        publishStamped ? std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME) : node->get_clock();
    cross_pkg_messages::msg::GPSData latestGPS;
    SteadyClock::time_point fixDeadline{};
    std::int64_t newestStamp = 0;
    // Seed once per producer so a quick process restart also gets a different interval.
    std::uint64_t intervalId = publishWaypoint ? std::mt19937_64(std::random_device{}())() : 0;
    auto lastControlTime = controlClock->now();
    auto readControlTime = [&]() {
        const auto now = controlClock->now();
        if (now < lastControlTime) {
            fixDeadline = {};
            newestStamp = 0;
        }
        lastControlTime = now;
        return now;
    };
    auto gpsSubscription = node->create_subscription<cross_pkg_messages::msg::GPSData>(
        "gps_data", 10, [&](const cross_pkg_messages::msg::GPSData& msg) {
            const auto receivedAt = SteadyClock::now();
            const auto now = readControlTime();

            const auto& stamp = msg.header.stamp;
            if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) {
                return;
            }
            const auto stampNs = rclcpp::Time(stamp, now.get_clock_type()).nanoseconds();
            if (stampNs <= newestStamp || stampNs > now.nanoseconds()) {
                return;
            }
            const auto age = std::chrono::nanoseconds(now.nanoseconds() - stampNs);
            if (age >= kGpsMaxAge) {
                return;
            }
            const bool continuous =
                receivedAt < fixDeadline &&
                std::chrono::nanoseconds(now.nanoseconds() - newestStamp) < kGpsMaxAge;
            newestStamp = stampNs;
            if (msg.status != kValidFixStatus || msg.sats <= 0 ||
                !validCoordinates(msg.lla.x, msg.lla.y) || !std::isfinite(msg.course)) {
                fixDeadline = {};
                return;
            }
            // Preserve the acquisition age while using a steady clock to expire the fix.
            if (!continuous && ++intervalId == 0) {
                ++intervalId; // Zero is reserved for a missing fix.
            }
            latestGPS = msg;
            fixDeadline = receivedAt + (kGpsMaxAge - age);
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    rclcpp::WallRate loop_rate(10);
    while (rclcpp::ok()) {
        if (publishWaypoint) {
            // Drain fixes received between decisions, including an invalid fix followed by recovery.
            executor.spin_all(std::chrono::milliseconds(5));
        }
        else {
            executor.spin_some();
        }
        // Capture the command's decision time before computing it or writing logs.
        const auto now = readControlTime();
        // Source age also limits the lifetime when simulated ROS time advances faster than wall time.
        const auto fixAge = std::chrono::nanoseconds(now.nanoseconds() - newestStamp);

        const bool gpsFresh = SteadyClock::now() < fixDeadline && fixAge < kGpsMaxAge;
        if (!gpsFresh) {
            fixDeadline = {};
        }

        const double targetLat = node->get_parameter("target_lat").as_double();
        const double targetLon = node->get_parameter("target_lon").as_double();
        const double arrivalRadius = node->get_parameter("arrival_radius_m").as_double();
        geometry_msgs::msg::Twist cmd{};
        if (!validCoordinates(targetLat, targetLon) || !std::isfinite(arrivalRadius) ||
            arrivalRadius <= 0.0) {
            RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                                 "Waiting for a valid waypoint and arrival radius");
        }
        else if (!gpsFresh) {
            RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                                 "Waiting for a fresh valid GPS fix");
        }
        else {

            double distance, bearing;
            computeBearingAndDistance(latestGPS.lla.x, latestGPS.lla.y, targetLat, targetLon,
                                      distance, bearing);

            if (distance <= arrivalRadius) {
                RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                                     "Arrived at target (%.2f m away)", distance);
            }
            else {
                // TODO: course over ground only means something while moving; at low or zero speed this heading estimate degrades
                double headingDegrees = latestGPS.course;
                cmd = computeDriveCommand(distance, bearing, headingDegrees);

                // Watch this while testing: distance should trend down toward arrival_radius, not oscillate or climb
                // If it oscillates, kAngular/kLinear in computeDriveCommand are too aggressive
                RCLCPP_INFO_THROTTLE(
                    node->get_logger(), *node->get_clock(), 1000,
                    "distance=%.2fm bearing=%.1f heading=%.1f cmd(lin=%.2f ang=%.2f)", distance,
                    bearing, headingDegrees, cmd.linear.x, cmd.angular.z);
            }
        }

        if (waypointPublisher) {
            WaypointCommand decision;
            decision.header.stamp = now;
            decision.header.frame_id = "base_link";
            decision.twist = cmd;
            decision.fix_interval = gpsFresh ? intervalId : 0;
            waypointPublisher->publish(decision);
        }
        else if (stampedPublisher) {
            geometry_msgs::msg::TwistStamped stamped;
            stamped.header.stamp = now;
            stamped.header.frame_id = "base_link";
            stamped.twist = cmd;
            stampedPublisher->publish(stamped);
        }
        else {
            cmdVelPublisher->publish(cmd);
        }
        loop_rate.sleep();
    }

    rclcpp::shutdown();

    return 0;
}
