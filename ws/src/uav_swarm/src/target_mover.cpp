// target_mover — scenario-driven waypoint follower for an FSS drone.
//
// Runs one instance per drone, inside that drone's namespace (e.g. /uav1).
// Waypoints are pre-computed by the launch file (Python reads the scenario
// YAML, calls the behavior profile, and passes the resulting (x, y, z) arrays
// as ROS parameters). This C++ node only runs the hot loop: subscribe to
// pose + state, publish PositionTarget setpoints toward the current waypoint
// at the scenario's tick rate.
//
// Mirrors uav_pathing_node.cpp's control pattern — same MAVROS topics, same
// arming/OFFBOARD discipline (handled externally via keyboard or auto_arm).
//
// PX4 (via FSS MAVROS Lite) handles flight dynamics, so motion is smooth
// without any work here.

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mavros_msgs/msg/position_target.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

using PositionTarget = mavros_msgs::msg::PositionTarget;
using PoseStamped = geometry_msgs::msg::PoseStamped;
using State = mavros_msgs::msg::State;
using CommandBool = mavros_msgs::srv::CommandBool;
using SetMode = mavros_msgs::srv::SetMode;

struct Waypoint
{
    double x;
    double y;
    double z;
};

class TargetMoverNode : public rclcpp::Node
{
public:
    TargetMoverNode() : Node("target_mover")
    {
        drone_id_ = declare_parameter<std::string>("drone_id", "");
        role_ = declare_parameter<std::string>("role", "friendly");
        tolerance_ = declare_parameter<double>("waypoint_tolerance", 1.0);
        tick_hz_ = declare_parameter<double>("tick_rate_hz", 20.0);
        auto_arm_delay_ = declare_parameter<double>("auto_arm_delay_sec", 0.0);
        on_finish_ = declare_parameter<std::string>("on_finish", "hold");

        const auto xs = declare_parameter<std::vector<double>>("waypoints_x", {});
        const auto ys = declare_parameter<std::vector<double>>("waypoints_y", {});
        const auto zs = declare_parameter<std::vector<double>>("waypoints_z", {});

        if (drone_id_.empty()) {
            throw std::runtime_error("target_mover requires drone_id parameter");
        }
        if (xs.empty() || xs.size() != ys.size() || xs.size() != zs.size()) {
            throw std::runtime_error(
                "waypoints_{x,y,z} must be non-empty parallel arrays; got sizes "
                + std::to_string(xs.size()) + "/" + std::to_string(ys.size())
                + "/" + std::to_string(zs.size()));
        }
        waypoints_.reserve(xs.size());
        for (size_t i = 0; i < xs.size(); ++i) {
            waypoints_.push_back({xs[i], ys[i], zs[i]});
        }

        const auto qos = rclcpp::SensorDataQoS();

        setpoint_pub_ = create_publisher<PositionTarget>(
            "mavros/setpoint_raw/local", qos);
        pose_sub_ = create_subscription<PoseStamped>(
            "mavros/local_position/pose", qos,
            std::bind(&TargetMoverNode::pose_callback, this, _1));
        state_sub_ = create_subscription<State>(
            "mavros/state", 10,
            [this](const State::SharedPtr msg) { state_ = *msg; });

        arm_client_ = create_client<CommandBool>("mavros/cmd/arming");
        mode_client_ = create_client<SetMode>("mavros/set_mode");

        timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / tick_hz_),
            std::bind(&TargetMoverNode::timer_callback, this));

        launch_time_ = now();

        RCLCPP_INFO(get_logger(),
            "target_mover up: id=%s role=%s wps=%zu tick=%.1fHz auto_arm=%.1fs",
            drone_id_.c_str(), role_.c_str(), waypoints_.size(),
            tick_hz_, auto_arm_delay_);
    }

private:
    void pose_callback(const PoseStamped::SharedPtr msg)
    {
        pose_ = msg->pose;
        have_pose_ = true;
    }

    void timer_callback()
    {
        if (!have_pose_ || finished_) {
            return;
        }

        // Stream setpoints regardless of armed/offboard — PX4 needs a buffered
        // stream before it will accept an OFFBOARD transition.
        if (state_.armed && state_.mode == "OFFBOARD") {
            advance_if_reached();
            if (finished_) return;
        }

        publish_setpoint(waypoints_[wp_index_]);
        maybe_auto_arm();
    }

    void advance_if_reached()
    {
        const Waypoint &wp = waypoints_[wp_index_];
        const double dx = wp.x - pose_.position.x;
        const double dy = wp.y - pose_.position.y;
        const double dz = wp.z - pose_.position.z;
        if (std::sqrt(dx * dx + dy * dy + dz * dz) >= tolerance_) return;

        ++wp_index_;
        if (wp_index_ >= waypoints_.size()) {
            handle_finish();
            return;
        }
        const Waypoint &next = waypoints_[wp_index_];
        RCLCPP_INFO(get_logger(),
            "%s: reached wp, heading to (%.1f, %.1f, %.1f) [%zu/%zu]",
            drone_id_.c_str(), next.x, next.y, next.z,
            wp_index_, waypoints_.size() - 1);
    }

    void handle_finish()
    {
        if (on_finish_ == "loop") {
            wp_index_ = 0;
            RCLCPP_INFO(get_logger(), "%s: reached target, looping", drone_id_.c_str());
            return;
        }
        finished_ = true;
        RCLCPP_INFO(get_logger(), "%s: reached target (%s)",
                    drone_id_.c_str(), on_finish_.c_str());
    }

    void publish_setpoint(const Waypoint &wp)
    {
        PositionTarget msg;
        msg.header.stamp = now();
        msg.header.frame_id = "map";
        msg.coordinate_frame = PositionTarget::FRAME_LOCAL_NED;
        msg.position.x = wp.x;
        msg.position.y = wp.y;
        msg.position.z = wp.z;
        msg.yaw_rate = 0.0;
        msg.type_mask = PositionTarget::IGNORE_VX | PositionTarget::IGNORE_VY |
                        PositionTarget::IGNORE_VZ | PositionTarget::IGNORE_AFX |
                        PositionTarget::IGNORE_AFY | PositionTarget::IGNORE_AFZ |
                        PositionTarget::IGNORE_YAW;
        setpoint_pub_->publish(msg);
    }

    void maybe_auto_arm()
    {
        if (auto_arm_delay_ <= 0.0) return;
        const double elapsed = (now() - launch_time_).seconds();
        if (elapsed < auto_arm_delay_) return;

        if (!arm_requested_ && !state_.armed && arm_client_->service_is_ready()) {
            auto req = std::make_shared<CommandBool::Request>();
            req->value = true;
            arm_client_->async_send_request(req);
            arm_requested_ = true;
            RCLCPP_INFO(get_logger(), "%s: auto-arm request sent", drone_id_.c_str());
        }
        if (!offboard_requested_ && state_.armed && state_.mode != "OFFBOARD"
                && mode_client_->service_is_ready()) {
            auto req = std::make_shared<SetMode::Request>();
            req->custom_mode = "OFFBOARD";
            mode_client_->async_send_request(req);
            offboard_requested_ = true;
            RCLCPP_INFO(get_logger(), "%s: auto-offboard request sent", drone_id_.c_str());
        }
    }

    // Parameters
    std::string drone_id_;
    std::string role_;
    std::string on_finish_;
    double tolerance_;
    double tick_hz_;
    double auto_arm_delay_;

    // State
    bool have_pose_ = false;
    bool finished_ = false;
    bool arm_requested_ = false;
    bool offboard_requested_ = false;
    geometry_msgs::msg::Pose pose_;
    State state_;
    std::vector<Waypoint> waypoints_;
    size_t wp_index_ = 0;
    rclcpp::Time launch_time_;

    // ROS interfaces
    rclcpp::Publisher<PositionTarget>::SharedPtr setpoint_pub_;
    rclcpp::Subscription<PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<State>::SharedPtr state_sub_;
    rclcpp::Client<CommandBool>::SharedPtr arm_client_;
    rclcpp::Client<SetMode>::SharedPtr mode_client_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TargetMoverNode>());
    rclcpp::shutdown();
    return 0;
}
