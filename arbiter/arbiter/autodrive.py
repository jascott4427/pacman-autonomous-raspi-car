#!/usr/bin/env python3
#
#   autodrive.py
#
#   Drive a robot from its current pose to a specified target pose in RVIZ,
#   while stopping both at the goal and for obstacles.

import traceback
import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool

import tf2_ros
from shared169.planartransform import PlanarTransform

T_DRIVE_LINEAR   = 1.0      # Linear velocity time constant [s]
T_DRIVE_ANGULAR  = 1.0      # Angular velocity time constant [s]
MAX_V            = 0.2      # Max linear velocity [m/s]
MAX_W            = math.pi  # Max angular velocity [rad/s]

D_THRESH         = 0.10     # Position threshold [m]
ANGLE_THRESH     = 0.45     # Orientation threshold [m]
FINAL_ANGLE_THRESH  = 0.05  # Final orientation threshold [rad]

D_STOP           = 0.065     # Base stopping distance [m]
ROBOT_WIDTH      = 0.1875   # Robot width [m]
MARGIN           = 0.175     # Safety margin [m]

D_FRONT          = D_STOP + (ROBOT_WIDTH/2 + MARGIN)
D_SIDE           = ROBOT_WIDTH/2 + MARGIN

STUCK_DIST_THRESH = .012         
STUCK_TIME_THRESH = 1.0
STUCK_CHECK_RATE = 10.0  
VEL_THRESH = 0.015

# for every alpha, figure out every legitimate r and then compare

def sat(x, limit):
    return min(max(x, -limit), limit)

def wrap_angle(a):
    return (a + math.pi) % (2*math.pi) - math.pi

class AutodriveNode(Node):
    def __init__(self):
        super().__init__('autodrive')

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.goal_received = False
        self.xd = 0.0
        self.yd = 0.0
        self.target_theta = 0.0

        self.desired_cmd = None
        self.last_position = (0.0, 0.0)
        self.last_movement_time = self.get_clock().now()
        self.is_stuck = False
        self.stuck_start_time = None
        self.last_cmd = Twist()

        self.path = []
        self.path_index = 0

        self.min_front = float('inf')
        self.min_left = float('inf')
        self.min_right = float('inf')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=True)

        fast = MutuallyExclusiveCallbackGroup()
        slow = MutuallyExclusiveCallbackGroup()

        self.pubcmd   = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pubstuck = self.create_publisher(Bool, 'is_stuck', 10)
        self.create_timer(1.0 / STUCK_CHECK_RATE, self.check_stuck_cond)
        self.subodom  = self.create_subscription(Odometry, 'odom', self.cb_odom, 10, callback_group=fast)
        self.subscan  = self.create_subscription(LaserScan, 'scan', self.cb_scan, 1, callback_group=slow)
        self.subgoal  = self.create_subscription(PoseStamped,'goal_pose', self.cb_goal, 10, callback_group=slow)
        self.subplannergoal = self.create_subscription(PoseStamped, '/planner_goal_pose', self.cb_goal, 10, callback_group=slow)
        self.subpath  = self.create_subscription(Path, 'planned_path', self.cb_path, 10, callback_group=slow)

        self.get_logger().info('Autodrive running')

    def check_stuck_cond(self):
        # Are we trying to move && not making progress
        curr_pos = (self.x, self.y)
        dist_moved = math.hypot(curr_pos[0] - self.last_position[0],
                                   curr_pos[1] - self.last_position[1])
        
        curr_t = self.get_clock().now()
        time_since_last_movement = (curr_t - self.last_movement_time).nanoseconds * 1e-9
        
        # Get the current velocity command if available
        try:
            curr_vel = self.pubcmd.get_last_published_msg()
            trying_to_move = abs(curr_vel.linear.x) > VEL_THRESH or abs(curr_vel.angular.z) > VEL_THRESH
        except:
            trying_to_move = False

        
        trying_to_move = (abs(self.last_cmd.linear.x) > VEL_THRESH or abs(self.last_cmd.angular.z) > VEL_THRESH)
        
        # Determine stuck state
        if trying_to_move and dist_moved < STUCK_DIST_THRESH:
            if time_since_last_movement > STUCK_TIME_THRESH:
                if not self.is_stuck:
                    self.stuck_start_time = curr_t
                    self.is_stuck = True
                    self.get_logger().warn("Robot is stuck!")
            else:
                # Not stuck long enough yet
                pass
        else:
            # We're either moving or not trying to move
            self.last_position = curr_pos
            self.last_movement_time = curr_t
            if self.is_stuck:
                self.is_stuck = False
                self.stuck_start_time = None
                self.get_logger().info("Robot is no longer stuck")
        
        # Publish the stuck status
        msg = Bool()
        msg.data = self.is_stuck
        self.pubstuck.publish(msg)
        self.get_logger().info(f"Publishing stuck status: {self.is_stuck}")

    def cb_scan(self, msg: LaserScan):
        angle_min = msg.angle_min
        angle_increment = msg.angle_increment
        range_min = msg.range_min
        range_max = msg.range_max

        valid_pts = []
        for i, r in enumerate(msg.ranges):
            alpha = angle_min + i * angle_increment
            if r < ROBOT_WIDTH/math.sin(alpha) or r > range_max or math.isclose(r, 0.0):
                continue
            valid_pts.append((alpha, r))

        front_ranges = [r for a, r in valid_pts if abs(a) < math.radians(10)]
        left_ranges = [r for a, r in valid_pts if abs(a - math.pi/2) < math.radians(10)]
        right_ranges = [r for a, r in valid_pts if abs(a + math.pi/2) < math.radians(10)]

        self.min_front = min(front_ranges) if front_ranges else float('inf')
        self.min_left = min(left_ranges) if left_ranges else float('inf')
        self.min_right = min(right_ranges) if right_ranges else float('inf')

    def cb_goal(self, msg: PoseStamped):
        try:
            tfmsg = self.tf_buffer.lookup_transform('odom', msg.header.frame_id, Time())
        except tf2_ros.TransformationException as ex:
            self.get_logger().warn(f"TF odom <- {msg.header.frame_id} failed: {ex}")
            return

        pt = PlanarTransform.fromTransform(tfmsg.transform)
        gx = msg.pose.position.x 
        gy = msg.pose.position.y
        q = msg.pose.orientation
        gtheta = 2 * math.atan2(q.z, q.w)

        px = pt.x() + math.cos(pt.theta()) * gx - math.sin(pt.theta()) * gy
        py = pt.y() + math.sin(pt.theta()) * gx + math.cos(pt.theta()) * gy
        ptheta = wrap_angle(pt.theta() + gtheta)

        self.xd = px
        self.yd = py
        self.target_theta = ptheta

        self.goal_received = True
        self.path = []
        self.path_index = 0

        self.get_logger().info(f"New goal: x = {px}, y = {py}, theta = {ptheta}")

    def cb_path(self, msg: Path):
        self.path = []
        self.path_index = 0
        for ps in msg.poses:
            try:
                tfmsg = self.tf_buffer.lookup_transform('odom', msg.header.frame_id, Time())
            except tf2_ros.TransformException:
                continue
            pt = PlanarTransform.fromTransform(tfmsg.transform)
            goal_x = ps.pose.position.x
            goal_y = ps.pose.position.y
            q = ps.pose.orientation
            goal_theta = math.atan2(q.z, q.w)
            px = pt.x() + pt.cos() * goal_x - pt.sin() * goal_y
            py = pt.y() + pt.sin() * goal_x + pt.cos() * goal_y
            p_theta = wrap_angle(pt.theta() + goal_theta)
            self.path.append((px, py, p_theta))
        self.goal_received = True
        self.get_logger().info(f"Received path with {len(self.path)} points")

    def cb_odom(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.theta = 2*math.atan2(q.z, q.w)

        if self.path and self.path_index < len(self.path):
            self.xd, self.yd, self.target_theta = self.path[self.path_index]
            if math.hypot(self.xd - self.x, self.yd - self.y) < D_THRESH:
                self.path_index += 1
                return

        vcmd = 0.0
        wcmd = 0.0

        if self.goal_received:
            dx = self.xd - self.x
            dy = self.yd - self.y
            dist = math.hypot(dx, dy)
            theta_target = math.atan2(dy, dx)
            theta_err = wrap_angle(theta_target - self.theta)

            if dist > D_THRESH:
                if abs(theta_err) < ANGLE_THRESH:
                    vcmd = sat(dist/T_DRIVE_LINEAR, MAX_V)
                    wcmd = sat(theta_err/T_DRIVE_ANGULAR, MAX_W)
                else:
                    vcmd = 0.0
                    wcmd = sat(theta_err/T_DRIVE_ANGULAR, MAX_W)
            else:
                final_err = wrap_angle(self.target_theta - self.theta)
                if abs(final_err) > ANGLE_THRESH:
                    wcmd = sat(final_err/T_DRIVE_ANGULAR, MAX_W)
                else:
                    vcmd = 0.0
                    wcmd = 0.0
                    self.goal_received = False
                    self.get_logger().info("Goal reached")

        self.desired_cmd = Twist()
        self.desired_cmd.linear.x = vcmd
        self.desired_cmd.angular.z = wcmd

        # This could potentially cause us to slam into a wall when we're stuck lol so let's uhh be careful about that.
        if self.min_front < D_FRONT:
            vcmd = 0.0
            self.get_logger().warn(f"Obstacle at {self.min_front} m")

        if wcmd > 0 and self.min_left < D_SIDE:
            wcmd = 0.0
            self.get_logger().warn("Left blocked")

        if wcmd < 0 and self.min_right < D_SIDE:
            wcmd = 0.0
            self.get_logger().warn("Right blocked")

        twist = Twist()
        twist.linear.x  = vcmd
        twist.angular.z = wcmd
        self.pubcmd.publish(twist)
        self.last_cmd = self.desired_cmd

    def shutdown(self):
        self.get_logger().info('Shutting down autodrive')

def main(args=None):
    rclpy.init(args=args)
    node = AutodriveNode()
    exec = MultiThreadedExecutor()
    exec.add_node(node)
    try:
        exec.spin()
    except BaseException as e:
        print(f"Exception: {e}")
        traceback.print_exc()
    finally:
        node.shutdown()
        rclpy.shutdown()

if __name__ == "__main__":
    main()