// scan_match.cpp
#include <sstream>
#include <string>
#include <cmath>

// ROS2
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"

#include "scan_matching_skeleton/correspond.h"
#include "scan_matching_skeleton/transform.h"
#include "scan_matching_skeleton/visualization.h"

using namespace std;

const string TOPIC_SCAN   = "/scan";
const string TOPIC_POS    = "/scan_match_location";
const string TOPIC_RVIZ   = "/scan_match_debug";
const string FRAME_LASER  = "laser";
const string FRAME_MAP    = "map";

const float RANGE_LIMIT = 10.0f;
const float MAX_ITER    = 20.0f;   // bumped — 2 was too few ICP iterations
const float MIN_INFO    = 0.1f;
const float A           = (1.0f - MIN_INFO) / MAX_ITER / MAX_ITER;


class ScanProcessor : public rclcpp::Node   // ROS2: inherit from Node
{
public:
    ScanProcessor() : Node("scan_matcher"), curr_trans_(Transform())
    {
        // Publishers
        pos_pub_    = create_publisher<geometry_msgs::msg::PoseStamped>(TOPIC_POS, 1);
        marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(TOPIC_RVIZ, 1);

        // TF broadcaster
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Visualizers (pass shared_ptr to publisher)
        points_viz_ = std::make_unique<PointVisualizer>(marker_pub_, "scan_match", FRAME_LASER);
        corr_viz_   = std::make_unique<CorrespondenceVisualizer>(marker_pub_, "scan_match", FRAME_LASER);

        // Subscriber
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            TOPIC_SCAN, 1,
            bind(&ScanProcessor::handleLaserScan, this, placeholders::_1));

        global_tf_ = Eigen::Matrix3f::Identity();

        RCLCPP_INFO(get_logger(), "ScanProcessor initialised");
    }

private:
    // -----------------------------------------------------------------------
    void handleLaserScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        readScan(msg);

        if (prev_points_.empty()) {
            RCLCPP_INFO(get_logger(), "First scan received — storing as reference");
            prev_points_ = points_;
            return;
        }

        // Visualise previous scan in red
        std_msgs::msg::ColorRGBA col;
        col.r = 1.0f; col.g = 0.0f; col.b = 0.0f; col.a = 1.0f;
        points_viz_->addPoints(prev_points_, col);

        // ICP loop
        computeJump(jump_table_, prev_points_);
        RCLCPP_INFO(get_logger(), "Starting ICP optimisation");

        curr_trans_ = Transform();
        int count   = 0;

        while (count < static_cast<int>(MAX_ITER) &&
               (curr_trans_ != prev_trans_ || count == 0))
        {
            transformPoints(points_, curr_trans_, transformed_points_);

            getNaiveCorrespondence(prev_points_, transformed_points_, points_,
                                   jump_table_, corresponds_,
                                   A * count * count + MIN_INFO);

            prev_trans_ = curr_trans_;
            updateTransform(corresponds_, curr_trans_);
            ++count;
        }

        // Visualise aligned scan in blue
        col.r = 0.0f; col.g = 0.0f; col.b = 1.0f; col.a = 1.0f;
        points_viz_->addPoints(transformed_points_, col);
        points_viz_->publishPoints();

        RCLCPP_INFO(get_logger(), "ICP converged in %d iterations", count);

        global_tf_ = global_tf_ * curr_trans_.getMatrix();

        publishPos();
        prev_points_ = points_;
    }

    // -----------------------------------------------------------------------
    void readScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        points_.clear();
        const float range_min       = msg->range_min;
        const float range_max       = msg->range_max;
        const float angle_min       = msg->angle_min;
        const float angle_increment = msg->angle_increment;

        for (size_t i = 0; i < msg->ranges.size(); ++i) {
            float range = msg->ranges[i];
            if (range > RANGE_LIMIT)         continue;
            if (isnan(range))                continue;
            if (range < range_min)           continue;
            if (range > range_max)           continue;
            points_.emplace_back(range, angle_min + angle_increment * i);
        }
    }

    // -----------------------------------------------------------------------
    void publishPos()
    {
        // --- PoseStamped ---
        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header.frame_id = FRAME_MAP;
        pose_msg.header.stamp    = now();   // ROS2: now() instead of ros::Time::now()

        pose_msg.pose.position.x = global_tf_(0, 2);
        pose_msg.pose.position.y = global_tf_(1, 2);
        pose_msg.pose.position.z = 0.0;

        float theta = atan2(global_tf_(1, 0), global_tf_(0, 0));
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, theta);   // ROS2: tf2 instead of tf

        pose_msg.pose.orientation.x = q.x();
        pose_msg.pose.orientation.y = q.y();
        pose_msg.pose.orientation.z = q.z();
        pose_msg.pose.orientation.w = q.w();

        pos_pub_->publish(pose_msg);

        // --- TF broadcast ---
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp            = now();
        tf_msg.header.frame_id         = FRAME_MAP;
        tf_msg.child_frame_id          = FRAME_LASER;
        tf_msg.transform.translation.x = global_tf_(0, 2);
        tf_msg.transform.translation.y = global_tf_(1, 2);
        tf_msg.transform.translation.z = 0.0;
        tf_msg.transform.rotation.x    = q.x();
        tf_msg.transform.rotation.y    = q.y();
        tf_msg.transform.rotation.z    = q.z();
        tf_msg.transform.rotation.w    = q.w();

        tf_broadcaster_->sendTransform(tf_msg);
    }

    // -----------------------------------------------------------------------
    // Members — trailing underscore convention for class members
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr    pos_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr    marker_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr     scan_sub_;
    unique_ptr<tf2_ros::TransformBroadcaster>                        tf_broadcaster_;

    unique_ptr<PointVisualizer>          points_viz_;
    unique_ptr<CorrespondenceVisualizer> corr_viz_;

    vector<Point>            points_;
    vector<Point>            transformed_points_;
    vector<Point>            prev_points_;
    vector<Correspondence>   corresponds_;
    vector<vector<int>>      jump_table_;

    Transform          prev_trans_;
    Transform          curr_trans_;
    Eigen::Matrix3f    global_tf_;
};

// ---------------------------------------------------------------------------
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);                          // ROS2: replaces ros::init
    rclcpp::spin(make_shared<ScanProcessor>());        // ROS2: replaces ros::spin
    rclcpp::shutdown();
    return 0;
}