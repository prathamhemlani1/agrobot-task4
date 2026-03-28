// visualization.cpp
#include "scan_matching_skeleton/visualization.h"

PointVisualizer::PointVisualizer(
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub,
    string ns, string frame_id)
    : pub(pub), ns(ns), frame_id(frame_id)
{
    dots.header.frame_id    = frame_id;
    dots.ns                 = ns;
    dots.action             = visualization_msgs::msg::Marker::ADD;
    dots.pose.orientation.w = 1.0;
    dots.id                 = num_visuals++;
    dots.type               = visualization_msgs::msg::Marker::POINTS;
    dots.scale.x            = 0.005;
    dots.scale.y            = 0.005;
}

void PointVisualizer::addPoints(vector<Point>& points, std_msgs::msg::ColorRGBA color)
{
    for (const Point& p : points) {
        dots.points.push_back(p.getPoint());
        dots.colors.push_back(color);
    }
}

void PointVisualizer::publishPoints()
{
    dots.header.stamp = rclcpp::Clock().now();   // ROS2: was ros::Time::now()
    pub->publish(dots);                          // ROS2: pub-> not pub.
    dots.points.clear();
    dots.colors.clear();
}

CorrespondenceVisualizer::CorrespondenceVisualizer(
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub,
    string ns, string frame_id)
    : pub(pub), ns(ns), frame_id(frame_id)
{
    line_list.header.frame_id    = frame_id;
    line_list.ns                 = ns;
    line_list.action             = visualization_msgs::msg::Marker::ADD;
    line_list.pose.orientation.w = 1.0;
    line_list.id                 = num_visuals++;
    line_list.type               = visualization_msgs::msg::Marker::LINE_LIST;
    line_list.scale.x            = 0.001;
}

void CorrespondenceVisualizer::addCorrespondences(vector<Correspondence> correspondences)
{
    std_msgs::msg::ColorRGBA col;
    col.r = 1.0f; col.g = 0.0f; col.b = 0.0f; col.a = 1.0f;

    for (const Correspondence& c : correspondences) {
        line_list.points.push_back(c.p->getPoint());
        line_list.colors.push_back(col);
        line_list.points.push_back(c.getPiGeo());
        line_list.colors.push_back(col);
    }
}

void CorrespondenceVisualizer::publishCorrespondences()
{
    line_list.header.stamp = rclcpp::Clock().now();
    pub->publish(line_list);
    line_list.points.clear();
    line_list.colors.clear();
}