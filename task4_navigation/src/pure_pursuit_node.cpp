// pure_pursuit_node.cpp
// Pure pursuit waypoint follower for differential-drive robot.
// Ported from F1TENTH lab5 skeleton, adapted for Agrobot Task 4.
//
// Subscribes:
//   /scan_match_location  (geometry_msgs/PoseStamped)  -- ICP pose in map frame
//   /coverage_path        (nav_msgs/Path)              -- ordered waypoints
//
// Publishes:
//   /cmd_vel              (geometry_msgs/Twist)         -- diff-drive commands
//   /pure_pursuit_debug   (visualization_msgs/Marker)   -- RViz goal marker
//
// Parameters:
//   lookahead_distance    (double, default 0.5 m)
//   linear_speed          (double, default 0.3 m/s)  -- Task 4 wants ~0.5 m/s
//   goal_tolerance        (double, default 0.15 m)   -- within 15 cm = full points
//   max_angular_vel       (double, default 1.0 rad/s)

#include <cmath>
#include <vector>
#include <string>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

using namespace std;

class PurePursuit : public rclcpp::Node
{
public:
    PurePursuit() : Node("pure_pursuit_node"), current_wp_idx_(0), path_received_(false)
    {
        // Declare parameters with defaults
        declare_parameter("lookahead_distance", 0.5);
        declare_parameter("linear_speed", 0.3);
        declare_parameter("goal_tolerance", 0.15);
        declare_parameter("max_angular_vel", 1.0);

        lookahead_ = get_parameter("lookahead_distance").as_double();
        speed_     = get_parameter("linear_speed").as_double();
        goal_tol_  = get_parameter("goal_tolerance").as_double();
        max_omega_ = get_parameter("max_angular_vel").as_double();

        // Publishers
        cmd_pub_   = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);
        debug_pub_ = create_publisher<visualization_msgs::msg::Marker>("/pure_pursuit_debug", 1);

        // Subscribers
        pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/scan_match_location", 1,
            bind(&PurePursuit::pose_callback, this, placeholders::_1));

        // QoS: transient local durability so we receive the latched path even
        // if the coverage generator published before this node started.
        rclcpp::QoS path_qos(1);
        path_qos.transient_local();
        path_sub_ = create_subscription<nav_msgs::msg::Path>(
            "/coverage_path", path_qos,
            bind(&PurePursuit::path_callback, this, placeholders::_1));

        RCLCPP_INFO(get_logger(), "PurePursuit initialised (L=%.2f, v=%.2f, tol=%.2f)",
                    lookahead_, speed_, goal_tol_);
    }

private:
    // ----- Path callback: store waypoints -----
    void path_callback(const nav_msgs::msg::Path::SharedPtr msg)
    {
        waypoints_.clear();
        for (const auto& ps : msg->poses) {
            waypoints_.push_back(ps);
        }
        current_wp_idx_ = 0;
        path_received_  = true;
        RCLCPP_INFO(get_logger(), "Received coverage path with %zu waypoints",
                    waypoints_.size());
    }

    // ----- Pose callback: core pure pursuit logic -----
    void pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr pose_msg)
    {
        if (!path_received_ || waypoints_.empty()) {
            return;  // no path yet, do nothing
        }

        // Extract robot pose in map frame
        double rx = pose_msg->pose.position.x;
        double ry = pose_msg->pose.position.y;

        // Extract yaw from quaternion
        tf2::Quaternion q(
            pose_msg->pose.orientation.x,
            pose_msg->pose.orientation.y,
            pose_msg->pose.orientation.z,
            pose_msg->pose.orientation.w);
        double roll, pitch, yaw;
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

        // --- Step 1: Find the goal waypoint at lookahead distance ---
        int goal_idx = find_goal_waypoint(rx, ry, yaw);

        if (goal_idx < 0) {
            // All waypoints reached, stop
            publish_stop();
            RCLCPP_INFO_ONCE(get_logger(), "All waypoints reached. Stopping.");
            return;
        }

        double gx = waypoints_[goal_idx].pose.position.x;
        double gy = waypoints_[goal_idx].pose.position.y;

        // --- Step 2: Transform goal to robot frame ---
        double dx = gx - rx;
        double dy = gy - ry;
        // Rotate into robot body frame (x forward, y left)
        double local_x =  cos(-yaw) * dx + sin(-yaw) * dy;  // -yaw = inverse rotation
        double local_y = -sin(-yaw) * dx + cos(-yaw) * dy;

        // Handle edge case: goal is behind the robot
        // (local_x < 0 means waypoint is behind us)
        // Still compute curvature, the robot will turn toward it.

        // --- Step 3: Compute curvature ---
        // Pure pursuit: gamma = 2 * y / L^2
        double L_sq = local_x * local_x + local_y * local_y;
        if (L_sq < 1e-6) L_sq = 1e-6;  // avoid division by zero

        double curvature = 2.0 * local_y / L_sq;

        // --- Step 4: Publish Twist ---
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x  = speed_;
        cmd.angular.z = speed_ * curvature;

        // Clamp angular velocity
        if (cmd.angular.z >  max_omega_) cmd.angular.z =  max_omega_;
        if (cmd.angular.z < -max_omega_) cmd.angular.z = -max_omega_;

        cmd_pub_->publish(cmd);

        // --- Step 5: Publish debug marker for RViz ---
        publish_goal_marker(gx, gy, goal_idx);
    }

    // ----- Find goal waypoint: advance past reached waypoints, then find
    //       the first waypoint at or beyond lookahead distance -----
    int find_goal_waypoint(double rx, double ry, double yaw)
    {
        int n = static_cast<int>(waypoints_.size());

        // Advance current_wp_idx_ past waypoints we've already reached
        while (current_wp_idx_ < n) {
            double dx = waypoints_[current_wp_idx_].pose.position.x - rx;
            double dy = waypoints_[current_wp_idx_].pose.position.y - ry;
            double dist = sqrt(dx * dx + dy * dy);
            if (dist > goal_tol_) break;
            current_wp_idx_++;
        }

        if (current_wp_idx_ >= n) return -1;  // all done

        // Now find the first waypoint >= lookahead distance from robot
        for (int i = current_wp_idx_; i < n; ++i) {
            double dx = waypoints_[i].pose.position.x - rx;
            double dy = waypoints_[i].pose.position.y - ry;
            double dist = sqrt(dx * dx + dy * dy);
            if (dist >= lookahead_) {
                return i;
            }
        }

        // If no waypoint is far enough, target the last one
        return n - 1;
    }

    // ----- Stop the robot -----
    void publish_stop()
    {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x  = 0.0;
        cmd.angular.z = 0.0;
        cmd_pub_->publish(cmd);
    }

    // ----- RViz debug: show current goal waypoint as a green sphere -----
    void publish_goal_marker(double gx, double gy, int idx)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp    = now();
        marker.ns              = "pure_pursuit";
        marker.id              = 0;
        marker.type            = visualization_msgs::msg::Marker::SPHERE;
        marker.action          = visualization_msgs::msg::Marker::ADD;

        marker.pose.position.x = gx;
        marker.pose.position.y = gy;
        marker.pose.position.z = 0.1;
        marker.pose.orientation.w = 1.0;

        marker.scale.x = 0.1;
        marker.scale.y = 0.1;
        marker.scale.z = 0.1;

        marker.color.r = 0.0f;
        marker.color.g = 1.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0f;

        debug_pub_->publish(marker);
    }

    // ----- Members -----
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr       cmd_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr debug_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr             path_sub_;

    vector<geometry_msgs::msg::PoseStamped> waypoints_;
    int    current_wp_idx_;
    bool   path_received_;

    double lookahead_;
    double speed_;
    double goal_tol_;
    double max_omega_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(make_shared<PurePursuit>());
    rclcpp::shutdown();
    return 0;
}
