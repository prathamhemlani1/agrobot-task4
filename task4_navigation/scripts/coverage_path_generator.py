#!/usr/bin/env python3
"""
coverage_path_generator.py

Generates a boustrophedon (lawnmower) coverage path over an irregular polygon
defined by corner flag positions. Publishes as a latched nav_msgs/Path.

For FRE 2026 Task 4: the field is 60-70 m^2, irregular (no right angles),
marked by corner flags. Teams can measure corner flag positions in advance.

Subscribes: nothing
Publishes:  /coverage_path (nav_msgs/Path, transient_local QoS)

Parameters:
  field_corners_x  (double_array)  -- x coords of corner flags, ordered CCW
  field_corners_y  (double_array)  -- y coords of corner flags, ordered CCW
  swath_width      (double, 0.75)  -- spacing between passes (m)
  margin           (double, 0.5)   -- inset from field boundary (m)
                                      Task 4 says no markers within 0.5m of edge
  waypoint_spacing (double, 0.1)   -- distance between waypoints along each pass (m)
  sweep_angle      (double, 0.0)   -- angle (deg) of sweep direction, 0 = along x-axis

Algorithm:
  1. Read polygon corners, build shapely Polygon
  2. Inset polygon by margin (buffer with negative distance)
  3. Compute bounding box of inset polygon, rotated by sweep_angle
  4. Generate parallel sweep lines at swath_width spacing
  5. Clip each line to the inset polygon boundary
  6. Alternate direction (boustrophedon) so the robot snakes back and forth
  7. Interpolate waypoints along each clipped segment at waypoint_spacing
  8. Publish as nav_msgs/Path
"""

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

# shapely is used for polygon operations; if not available, we provide
# a fallback that handles convex polygons only.
try:
    from shapely.geometry import Polygon, LineString, MultiLineString
    from shapely.affinity import rotate as shapely_rotate
    HAS_SHAPELY = True
except ImportError:
    HAS_SHAPELY = False


class CoveragePathGenerator(Node):

    def __init__(self):
        super().__init__('coverage_path_generator')

        # Declare parameters
        self.declare_parameter('field_corners_x', [0.0, 8.0, 9.0, 7.0, 1.0])
        self.declare_parameter('field_corners_y', [0.0, 0.0, 5.0, 8.0, 7.0])
        self.declare_parameter('swath_width', 0.75)
        self.declare_parameter('margin', 0.5)
        self.declare_parameter('waypoint_spacing', 0.1)
        self.declare_parameter('sweep_angle', 0.0)

        cx = self.get_parameter('field_corners_x').get_parameter_value().double_array_value
        cy = self.get_parameter('field_corners_y').get_parameter_value().double_array_value
        swath = self.get_parameter('swath_width').get_parameter_value().double_value
        margin = self.get_parameter('margin').get_parameter_value().double_value
        spacing = self.get_parameter('waypoint_spacing').get_parameter_value().double_value
        angle = self.get_parameter('sweep_angle').get_parameter_value().double_value

        if len(cx) != len(cy) or len(cx) < 3:
            self.get_logger().error(
                'field_corners_x and field_corners_y must have the same length >= 3')
            return

        # QoS: transient local so late subscribers still receive the path
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, '/coverage_path', qos)

        # Generate and publish
        corners = list(zip(cx, cy))
        self.get_logger().info(
            f'Field corners: {corners}, swath={swath}, margin={margin}')

        waypoints = self.generate_boustrophedon(corners, swath, margin, spacing, angle)

        if not waypoints:
            self.get_logger().error('Failed to generate coverage path')
            return

        self.get_logger().info(f'Generated {len(waypoints)} waypoints')
        self.publish_path(waypoints)

    def generate_boustrophedon(self, corners, swath, margin, spacing, angle_deg):
        """Generate boustrophedon waypoints over the field polygon."""

        if HAS_SHAPELY:
            return self._generate_shapely(corners, swath, margin, spacing, angle_deg)
        else:
            self.get_logger().warn(
                'shapely not installed, using convex-hull fallback')
            return self._generate_fallback(corners, swath, margin, spacing, angle_deg)

    def _generate_shapely(self, corners, swath, margin, spacing, angle_deg):
        """Shapely-based generation: handles concave polygons correctly."""

        poly = Polygon(corners)
        if not poly.is_valid:
            self.get_logger().error('Invalid polygon from corner flags')
            return []

        # Inset by margin
        inset = poly.buffer(-margin)
        if inset.is_empty:
            self.get_logger().error(
                f'Polygon vanishes after {margin}m inset -- field too small?')
            return []

        # Rotate polygon so sweep lines align with angle_deg
        # We rotate the polygon, sweep along x-axis, then rotate points back
        angle_rad = math.radians(angle_deg)
        centroid = inset.centroid
        rotated = shapely_rotate(inset, -angle_deg, origin=centroid)

        minx, miny, maxx, maxy = rotated.bounds

        # Generate sweep lines
        waypoints = []
        reverse = False
        y = miny + swath / 2.0

        while y <= maxy:
            # Create a horizontal line spanning the full x range
            line = LineString([(minx - 1.0, y), (maxx + 1.0, y)])
            clipped = rotated.intersection(line)

            segments = []
            if clipped.is_empty:
                y += swath
                reverse = not reverse
                continue
            elif isinstance(clipped, LineString):
                segments = [clipped]
            elif isinstance(clipped, MultiLineString):
                segments = list(clipped.geoms)
            else:
                # Could be a point or collection; skip
                y += swath
                reverse = not reverse
                continue

            # For each segment on this sweep line, interpolate waypoints
            row_points = []
            for seg in segments:
                coords = list(seg.coords)
                if len(coords) < 2:
                    continue
                length = seg.length
                n_pts = max(2, int(length / spacing) + 1)
                for i in range(n_pts):
                    frac = i / (n_pts - 1)
                    pt = seg.interpolate(frac, normalized=True)
                    row_points.append((pt.x, pt.y))

            # Boustrophedon: alternate direction on each row
            if reverse:
                row_points.reverse()

            # Rotate points back to original frame
            cos_a = math.cos(angle_rad)
            sin_a = math.sin(angle_rad)
            ox, oy = centroid.x, centroid.y

            for (px, py) in row_points:
                # Undo the rotation about centroid
                dx = px - ox
                dy = py - oy
                wx = ox + cos_a * dx - sin_a * dy
                wy = oy + sin_a * dx + cos_a * dy
                waypoints.append((wx, wy))

            y += swath
            reverse = not reverse

        return waypoints

    def _generate_fallback(self, corners, swath, margin, spacing, angle_deg):
        """Simple fallback for convex polygons when shapely is unavailable."""

        # Compute a rough inset by moving each corner toward the centroid
        cx = np.mean([c[0] for c in corners])
        cy = np.mean([c[1] for c in corners])

        inset_corners = []
        for (x, y) in corners:
            dx, dy = x - cx, y - cy
            d = math.sqrt(dx * dx + dy * dy)
            if d < 1e-6:
                inset_corners.append((x, y))
            else:
                scale = max(0, (d - margin)) / d
                inset_corners.append((cx + dx * scale, cy + dy * scale))

        # Bounding box
        xs = [c[0] for c in inset_corners]
        ys = [c[1] for c in inset_corners]
        minx, maxx = min(xs), max(xs)
        miny, maxy = min(ys), max(ys)

        waypoints = []
        reverse = False
        y = miny + swath / 2.0

        while y <= maxy:
            # Find x intersections with polygon edges at this y
            x_intersections = []
            n = len(inset_corners)
            for i in range(n):
                x1, y1 = inset_corners[i]
                x2, y2 = inset_corners[(i + 1) % n]
                if (y1 <= y <= y2) or (y2 <= y <= y1):
                    if abs(y2 - y1) > 1e-9:
                        t = (y - y1) / (y2 - y1)
                        xi = x1 + t * (x2 - x1)
                        x_intersections.append(xi)

            x_intersections.sort()

            # Take pairs of intersections as entry/exit
            row_points = []
            for j in range(0, len(x_intersections) - 1, 2):
                x_start = x_intersections[j]
                x_end = x_intersections[j + 1]
                length = abs(x_end - x_start)
                n_pts = max(2, int(length / spacing) + 1)
                for k in range(n_pts):
                    frac = k / (n_pts - 1)
                    px = x_start + frac * (x_end - x_start)
                    row_points.append((px, y))

            if reverse:
                row_points.reverse()

            waypoints.extend(row_points)
            y += swath
            reverse = not reverse

        return waypoints

    def publish_path(self, waypoints):
        """Publish waypoints as nav_msgs/Path."""

        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()

        for i, (wx, wy) in enumerate(waypoints):
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = path_msg.header.stamp
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            ps.pose.position.z = 0.0

            # Orientation: face toward next waypoint (or same as previous for last)
            if i < len(waypoints) - 1:
                dx = waypoints[i + 1][0] - wx
                dy = waypoints[i + 1][1] - wy
            elif i > 0:
                dx = wx - waypoints[i - 1][0]
                dy = wy - waypoints[i - 1][1]
            else:
                dx, dy = 1.0, 0.0

            theta = math.atan2(dy, dx)
            ps.pose.orientation.z = math.sin(theta / 2.0)
            ps.pose.orientation.w = math.cos(theta / 2.0)

            path_msg.poses.append(ps)

        self.path_pub.publish(path_msg)
        self.get_logger().info('Published coverage path')


def main(args=None):
    rclpy.init(args=args)
    node = CoveragePathGenerator()
    # Keep spinning so the transient_local publisher stays alive
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
