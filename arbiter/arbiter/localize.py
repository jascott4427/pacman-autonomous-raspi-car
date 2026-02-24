#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Point, PoseStamped
from geometry_msgs.msg import Vector3, Pose
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_ros.transform_broadcaster import TransformBroadcaster
from shared169.planartransform import PlanarTransform
import math

# Occupancy threshold for wall detection
WALL_THRESHOLD = 50
SAMPLE_FREQ = 4
UPDATE_FRACTION = 0.9
MAX_WALL_DIST = 1.0

SPIN_THRESH = 0.1 # [rad/s]

class LocalizeNode(Node):
    def __init__(self):
        super().__init__('localize')
        # TF broadcasters and listeners
        self.lidar2base = PlanarTransform.identity()
        self.map2odom = PlanarTransform.identity()
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=True)

        try:
            tfmsg = self.tf_buffer.lookup_transform('base', 'lidar', Time(), timeout=Duration(seconds=5.0))
            self.lidar2base = PlanarTransform.fromTransform(tfmsg.transform)
            
        except tf2_ros.TransformException as ex:
            self.get_logger().error("Unable to get static TF 'base'->'lidar'")
            raise ex
        


        self.pubmarker = self.create_publisher(MarkerArray, '/visualization_marker_array', 1)
        self.pose_pub = self.create_publisher(PoseStamped, '/pose', 10)
        
        self.nearest_wall = []
        self.width = 0.0
        self.height = 0.0
        self.origin_x = 1.0
        self.origin_y = 1.0
        self.res = 1.0
        
        self.is_spinning = False

        # Subscriptions
        fast = MutuallyExclusiveCallbackGroup()
        slow = MutuallyExclusiveCallbackGroup()
        self.create_subscription(Odometry, 'odom', self.cb_odom, 10, callback_group=fast)
        self.create_subscription(LaserScan, 'scan', self.cb_scan, 1, callback_group=slow)
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.cb_initialpose, 10, callback_group=slow)
        map_qos = QoSProfile(durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=1)
        self._map_received = False
        self.create_subscription(OccupancyGrid, '/map', self.cb_map, map_qos, callback_group=slow)
        self.get_logger().info('Localization node running')

    def broadcast_map2odom(self, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform = self.map2odom.toTransform()
        self.tf_broadcaster.sendTransform(t)

    def cb_odom(self, msg: Odometry):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)

        wz = msg.twist.twist.angular.z
        if abs(wz) > SPIN_THRESH:
            if not self.is_spinning:
                self.is_spinning = True
                self.get_logger().info('Robot is spinning, NO MORE LOCALIZING!!!!!!')
        else:
            if self.is_spinning:
                self.is_spinning = False
                self.get_logger().info('No more spin, LOCALIZE!!!!!!!!!')
        if self.is_spinning:
            return

        base2odom = PlanarTransform.fromPose(msg.pose.pose)
        base2map = self.map2odom * base2odom
        ps = PoseStamped()
        ps.header.stamp = msg.header.stamp
        ps.header.frame_id = 'map'
        ps.pose = base2map.toPose()
        self.pose_pub.publish(ps)

        '''wz = msg.twist.twist.angular.z
        if abs(wz) > SPIN_THRESH:
            if not self.is_spinning:
                self.is_spinning = True
                self.get_logger().info('Robot is spinning, stopping localization')
        else:
            if self.is_spinning:
                self.is_spinning = False
                self.get_logger().info('Robot stopped spinning, initializing localization')'''

    def cb_scan(self, msg: LaserScan):
        if self.is_spinning:
            self.broadcast_map2odom(msg.header.stamp)
            return
        
        t = Time().from_msg(msg.header.stamp)

        try:
            tf_msg     = self.tf_buffer.lookup_transform('odom', 'lidar', t, timeout=Duration(seconds=0.2))
            lidar2odom = PlanarTransform.fromTransform(tf_msg.transform)
            lidar2map  = self.map2odom * lidar2odom
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f"TF lookup failed, skipping scan: {e}")
            self.broadcast_map2odom(msg.header.stamp)
            return
        
        #scan_pts = []
        mapped = []
        for i, r in enumerate(msg.ranges):
            if math.isfinite(r) and msg.range_min < r < msg.range_max:
                angle = msg.angle_min + i * msg.angle_increment
                x_l = r * math.cos(angle)
                y_l = r * math.sin(angle)
                
                # Get transform components
                tx = lidar2map.x()
                ty = lidar2map.y()
                cost = lidar2map.cos()
                sint = lidar2map.sin()

                # Apply transform explicitly
                x_m = tx + cost*x_l - sint*y_l
                y_m = ty + sint*x_l + cost*y_l
                mapped.append((x_m, y_m))
            
        self.pubpoints(mapped, frame='map', timestamp=msg.header.stamp)
        if not self._map_received:
            return
        
        mapped_wall_points, valid_scan_pts = self._get_wall_pts(mapped)

        N = len(mapped)
        if N < 3:
            return
        sum_rx = sum(r[0] for r in valid_scan_pts)
        sum_ry = sum(r[1] for r in valid_scan_pts)
        sum_px = sum(p[0] for p in mapped_wall_points)
        sum_py = sum(p[1] for p in mapped_wall_points)
        sum_r2 = sum(r[0]**2 + r[1]**2 for r in valid_scan_pts)
        sum_r_x_py = sum(r[0]*p[1] for r, p in zip(valid_scan_pts, mapped_wall_points))
        sum_ry_px = sum(r[1]*p[0] for r, p in zip(valid_scan_pts, mapped_wall_points))
        Rx = sum_rx/N
        Ry = sum_ry/N
        Px = sum_px/N
        Py = sum_py/N
        RR = sum_r2/N
        RP = (sum_r_x_py - sum_ry_px)/N
        denominator = RR - (Rx**2 + Ry**2)
        if abs(denominator) < 1e-6:
            dtheta = 0.0
        else:
            dtheta = (RP - (Rx*Py - Ry*Px)) / denominator
        dx = Px - Rx + Ry * dtheta
        dy = Py - Ry - Rx * dtheta
        delta = PlanarTransform.basic(dx, dy, dtheta).scale(UPDATE_FRACTION)
        
        if math.isnan(delta.x()) or math.isnan(delta.y()) or math.isnan(delta.theta()):
            self.get_logger().warn("Invalid delta - skipping update")
            
        
        if abs(delta.x()) > 0.5 or abs(delta.y()) > 0.5 or abs(delta.theta()) > math.pi/8:
            self.get_logger().warn("Large delta - skipping update")
            

        self.map2odom = delta * self.map2odom
        self.publines(valid_scan_pts, mapped_wall_points, frame='map', timestamp=msg.header.stamp)
        self.broadcast_map2odom(msg.header.stamp)


    def _get_wall_pts(self, scan_pts):
        """Find nearest wall point for each scan point in map frame"""
        wall_pts = []
        valid_indices = []
        for i, (x, y) in enumerate(scan_pts):
            # Convert map coordinates to grid indices
            u = int((x - self.origin_x) / self.res)
            v = int((y - self.origin_y) / self.res)
            
            # Check if point is within map bounds
            if 0 <= u < self.width and 0 <= v < self.height:
                wall_pt = self.nearest_wall[v][u]
                if wall_pt is not None:
                    # Calculate distance to wall
                    dx = wall_pt[0] - x
                    dy = wall_pt[1] - y
                    dist = math.sqrt(dx*dx + dy*dy)
                    
                    # Only use if within max distance
                    if dist < MAX_WALL_DIST:
                        wall_pts.append(wall_pt)
                        valid_indices.append(i)
                        continue
        
        # Return only valid points and their indices
        return wall_pts, [scan_pts[i] for i in valid_indices]
    
    def cb_initialpose(self, msg: PoseWithCovarianceStamped):
        desired = PlanarTransform.fromPose(msg.pose.pose)
        try:
            tf_msg = self.tf_buffer.lookup_transform('odom', 'base', Time(), timeout=Duration(seconds=1.0))
            odom2base = PlanarTransform.fromTransform(tf_msg.transform)
            self.map2odom = desired * odom2base.inv()
            self.broadcast_map2odom(msg.header.stamp)
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException) as e:
            self.get_logger().error(f"TF lookup failed: {e}")

    # Utility to publish POINTS
    def pubpoints(self, points, frame='map', timestamp=None):
        if timestamp is None:
            timestamp = self.get_clock().now().to_msg()
        markermsg = Marker()
        markermsg.header.stamp = timestamp
        markermsg.header.frame_id = frame
        markermsg.ns = 'points'
        markermsg.id = 0
        markermsg.action = Marker.ADD
        markermsg.type = Marker.POINTS
        markermsg.pose = Pose()
        markermsg.scale = Vector3(x=0.03, y=0.03, z=0.03)
        markermsg.color = ColorRGBA(r=0.0, g=0.0, b=1.0, a=1.0)
        for (x, y) in points:
            markermsg.points.append(Point(x=x, y=y, z=0.0))
        markerarraymsg = MarkerArray()
        markerarraymsg.markers.append(markermsg)
        self.pubmarker.publish(markerarraymsg)

    # Utility to publish LINE_LIST
    def publines(self, points1, points2, frame='map', timestamp=None):
        if timestamp is None:
            timestamp = self.get_clock().now().to_msg()
        markermsg = Marker()
        markermsg.header.stamp = timestamp
        markermsg.header.frame_id = frame
        markermsg.ns = 'wall_lines'
        markermsg.id = 0
        markermsg.action = Marker.ADD
        markermsg.type = Marker.LINE_LIST
        markermsg.pose = Pose()
        markermsg.scale = Vector3(x=0.03, y=0.03, z=0.03)
        markermsg.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
        for p1, p2 in zip(points1, points2):
            markermsg.points.append(Point(x=p1[0], y=p1[1], z=0.0))
            markermsg.points.append(Point(x=p2[0], y=p2[1], z=0.0))
        markerarraymsg = MarkerArray()
        markerarraymsg.markers.append(markermsg)
        self.pubmarker.publish(markerarraymsg)

    def cb_map(self, mapmsg: OccupancyGrid):
        if self._map_received:
            return
        self._map_received = True
        # Broadcast static map->grid
        origin2grid = PlanarTransform.fromPose(mapmsg.info.origin)
        t = TransformStamped()
        t.header.stamp = mapmsg.header.stamp
        t.header.frame_id = 'map'
        t.child_frame_id = 'grid'
        t.transform = origin2grid.toTransform()
        self.static_broadcaster.sendTransform(t)
        
        # Find wall points
        self.width = mapmsg.info.width
        self.height = mapmsg.info.height
        self.res = mapmsg.info.resolution
        self.origin_x = mapmsg.info.origin.position.x
        self.origin_y = mapmsg.info.origin.position.y
        points = []
        data = mapmsg.data
        for h in range(self.height): #v
            for w in range(self.width): #u
                idx = h * self.width + w
                if data[idx] > WALL_THRESHOLD:
                    for dh in (-1, 0, 1): #dv
                        for dw in (-1, 0, 1): #du
                            if dw == 0 and dh == 0:
                                continue
                            new_w = w + dw
                            new_h = h + dh
                            if 0 <= new_w < self.width and 0 <= new_h < self.height and data[new_h*self.width + new_w] == 0:
                                x = self.origin_x + (w + 0.5) * self.res
                                y = self.origin_y + (h + 0.5) * self.res
                                points.append((x, y))
                                break
                        else:
                            continue
                        break
        self.nearest_wall = [[None for _ in range(self.width)] for _ in range(self.height)]
        for h in range(self.height):
            for w in range(self.width):
                x_cell = self.origin_x + (w + 0.5) * self.res
                y_cell = self.origin_y + (h + 0.5) * self.res
                min_dist = float('inf')
                nearest_pt = None
                for wx, wy in points:
                    dx = wx - x_cell
                    dy = wy - y_cell
                    dist_sq = dx**2 + dy**2
                    if dist_sq < min_dist:
                        min_dist = dist_sq
                        nearest_pt = (wx, wy)
                self.nearest_wall[h][w] = nearest_pt


def main(args=None):
    rclpy.init(args=args)
    node = LocalizeNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()