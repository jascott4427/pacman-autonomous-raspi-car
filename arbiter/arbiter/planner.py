#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Point, PoseStamped, PointStamped
from geometry_msgs.msg import Vector3, Pose
from std_msgs.msg import ColorRGBA, Bool
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_ros.transform_broadcaster import TransformBroadcaster
from shared169.planartransform import PlanarTransform
from collections import deque
import math
import traceback
import numpy as np
import imutils
import random
from rclpy.logging import LoggingSeverity
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl
from pacman_msgs.msg import PowerPelletInfo, BlinkyState, PointWithIDStamped
from pacman_msgs.msg import GameState
from std_msgs.msg import Bool

ROB = [
    '                 ',
    '                 ',
    '                 ',
    '                 ',
    '   #######       ',
    '   #xxxxx####    ',
    '   #xxxxxxxx##   ',
    '   #xxxxxxxxx#   ',
    '   #xx0xxxxxx@#  ',
    '   #xxxxxxxxx#   ',
    '   #xxxxxxxx##   ',
    '   #xxxxx####    ',
    '   #######       ',
    '                 ',
    '                 ',
    '                 ',
    '                 '
]

ROBOT_MASK = np.array([[cell != ' ' for cell in row] for row in ROB], dtype=bool)
MASK_SIZE = ROBOT_MASK.shape[0]
DELTA = MASK_SIZE // 2

MAX_TRIES = 1000

GOAL_INTERVAL = 10.0  # seconds
GOAL_THRESH = 0.07  # meters

# Blinky: 
GHOST_TOPIC_STATE = 'pacman_info/blinky_state'
GHOST_TOPIC_REQUEST = 'pacman_info/blinky_state_request'

# Clyde:
# GHOST_TOPIC = 'pacman_info/clyde_state'
# GHOST_TOPIC_REQUEST = 'pacman_info/clyde_state_request'

def wrap_angle(a):
    return (a + math.pi) % (2*math.pi) - math.pi

class PlannerNode(Node):
    def __init__(self):
        super().__init__('planner')

        pellet_qos = QoSProfile(depth=1)
        pellet_qos.durability = DurabilityPolicy.VOLATILE
        pellet_qos.reliability = ReliabilityPolicy.RELIABLE
        self.subpellet = self.create_subscription(PowerPelletInfo, 'pacman_info/power_pellet_info', self.cb_power_pellet_info, pellet_qos)

        self.pubblinkyrequest = self.create_publisher(Bool, GHOST_TOPIC_REQUEST, 10)
        self.subblinkystate = self.create_subscription(BlinkyState, GHOST_TOPIC_STATE, self.cb_blinky_state, QoSProfile(depth=1))
        self.blinky_request_timer = self.create_timer(1.0, self.request_blinky_state)

        gs_qos = QoSProfile(depth=1)
        gs_qos.durability = DurabilityPolicy.VOLATILE
        gs_qos.reliability = ReliabilityPolicy.RELIABLE
        self.subgamestate = self.create_subscription(GameState, 'pacman_info/game_state', self.cb_game_state, gs_qos)

        self.pellet_current_pose = None
        self.pellet_next_pose = None
        self.pellet_time_to_next = 0.0
        self.last_pellet_position = None
        self.pellet_position_changed = False
        self.pellet_check_timer = self.create_timer(0.5, self.check_pellet_position)

        self.blinky_pose = None
        self.blinky_plan = None

        self.game_start_time = None
        self.current_score = 0
        self.pacdots_eaten = 0

        self.pellet_effect_remaining = 0.0
        self.safe_from_blinky_remaining = 0.0

        self.fake_pellet_duration = 20.0

        # self.get_logger().set_level(LoggingSeverity.DEBUG)

        self.is_spinning = False
        self.spin_threshold = 0.5  # rad/s

        self.goal_timer = None
        self.goal_reached = False
        
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.map = None
        self.map_grid = None
        self.width = 0
        self.height = 0
        self.res = 0.0
        self.origin_x = 0.0
        self.origin_y = 0.0

        self.robot_radius = 0.4
        self.safety_margin = 0.05
        self.max_v = 0.2
        self.max_w = math.pi
        self.blinky_buffer = 0.1 # CAN BE ADJUSTED
        self.blinky_trajectory = []

        self.last_replan_time = 0.0
        self.replan_cooldown = 3.0

        self.prev_pellet_effect_remaining = 0.0

        self.start_x = None
        self.start_y = None
        self.start_theta = None

        self.step_size = 0.25
        self.goal_bias = 0.1
        self.goal_thresh = 0.2

        self.last_goal_pick = 0.0
        self.min_goal_interval = 3.0

        self.current_goal = None
        
        stuck_qos = QoSProfile(depth=10)
        self.substuck = self.create_subscription(Bool, '/is_stuck', self.cb_stuck, stuck_qos)

        self.obstacle_map = None
        #self.scan_buffer = deque(maxlen=5)  # Store last 5 scans 
        self.scan_buffer = deque(maxlen=1)
        self.mapping_active = False

        self.goal_check_timer = self.create_timer(0.5, self.check_goal_reached)

        obs_qos = QoSProfile(depth=1)
        obs_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        obs_qos.reliability = ReliabilityPolicy.RELIABLE
        self.obstacle_pub = self.create_publisher(OccupancyGrid, '/obstacle_map', obs_qos)
        self.create_timer(1.0, self.publish_obstacle_map)

        map_qos = QoSProfile(depth=1)
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        aruco_obs_qos = QoSProfile(depth=1)
        aruco_obs_qos.durability = DurabilityPolicy.VOLATILE
        aruco_obs_qos.reliability = ReliabilityPolicy.RELIABLE

        self.submap = self.create_subscription(OccupancyGrid, '/map', self.cb_map, map_qos)
        self.subgoal = self.create_subscription(PoseStamped, '/planner_goal_pose', self.cb_goal, 10)
        self.subinitpose = self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.cb_initialpose, 10)
        self.subodom = self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.subscan = self.create_subscription(LaserScan, '/scan', self.cb_scan, 10)
        self.subaruco_obs = self.create_subscription(PointWithIDStamped, '/aruco_obstacles', self.cb_aruco_obs, aruco_obs_qos)

        self.autonomy_active = False  # Default to manual mode
        self.subautonomy = self.create_subscription(Bool, '/autonomy_status', self.cb_autonomy, 10)

        #self.subclicked = self.create_subscription(PointStamped, '/clicked_point', self.cb_clicked_point, 10)
        #self.last_click_time = self.get_clock().now()
        #self.click_cooldown = Duration(seconds=1.0)
        # Reached goal flag
        
        self.pubpath = self.create_publisher(Path, '/planned_path', 10)
        self.pubautonomy = self.create_publisher(Bool, '/autonomy_status', 10)
        
        self.get_logger().info('Planner node initialized.')

    '''def cb_clicked_point(self, msg: Point):
        """Callback for clicked_point topic to toggle autonomy"""
        now = self.get_clock().now()
        elapsed = now - self.last_click_time
        
        if elapsed < self.click_cooldown:
            self.get_logger().info(f"Ignoring click - cooldown active ({elapsed.nanoseconds/1e9:.1f}s < 1s)")
            return
            
        self.last_click_time = now
        self.autonomy_active = not self.autonomy_active
        
        # Publish the new autonomy status
        autonomy_msg = Bool()
        autonomy_msg.data = self.autonomy_active
        self.pubautonomy.publish(autonomy_msg)
        
        status = "ON" if self.autonomy_active else "OFF"
        self.get_logger().info(f"Clicked point detected! Toggling autonomy to {status}")'''
    
    def cb_aruco_obs(self, msg: PointWithIDStamped):
        try:
            tf_msg = self.tf_buffer.lookup_transform('map', msg.header.frame_id, Time.from_msg(msg.header.stamp), 
                                                     timeout=Duration(seconds=0.1))
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f"Could not transform ArUco {msg.id}: {e}")
            return
        
        pt = PlanarTransform.fromTransform(tf_msg.transform)

        x = pt.x() + math.cos(pt.theta())*msg.point.x - math.sin(pt.theta())*msg.point.y
        y = pt.y() + math.sin(pt.theta())*msg.point.x + math.cos(pt.theta())*msg.point.y

        self.get_logger().info(f"Aruco ID {msg.id} detected at map coords ({x}, {y})")

        if self.obstacle_map is not None:
            u = int((x - self.origin_x) / self.res)
            v = int((y - self.origin_y) / self.res)
            if 0 <= u < self.width and 0 <= v < self.height:
                self.obstacle_map[v, u] = True

    def check_pellet_position(self):
        if self.pellet_position_changed:
            self.pellet_position_changed = False
            # Reset any flags that would prevent eating the pellet again
            if self.autonomy_active:
                if not self.pellet_effect_remaining > 0.0:
                    self.get_logger().info("Pellet position changed and power inactive, replanning")
                    self.current_goal = None
                    if self.goal_timer is not None:
                        self.goal_timer.cancel()
                        self.goal_timer = None
                    self.select_rand_goal()
        
    def cb_power_pellet_info(self, msg: PowerPelletInfo):
        current_position = (msg.current_pose.point.x, msg.current_pose.point.y)
        # Check if pellet has moved to a new position
        if self.last_pellet_position is not None:
            if current_position != self.last_pellet_position:
                self.pellet_position_changed = True
                self.get_logger().info("Power pellet position changed - can be eaten again!")
        self.last_pellet_position = current_position
        
        self.pellet_current_pose = msg.current_pose
        self.pellet_next_pose = msg.next_pose
        dt = msg.next_total_time.sec + msg.next_total_time.nanosec * 1e-9
        self.pellet_time_to_next = dt
        self.get_logger().info(f'[Pellet] now at ({msg.current_pose.point.x}, {msg.current_pose.point.y})' 
                            f' will move to ({msg.next_pose.point.x}, {msg.next_pose.point.y})'
                            f' in {dt} sec')
        
        if self.start_x is not None and self.start_y is not None:
            dx = self.start_x - msg.current_pose.point.x
            dy = self.start_y - msg.current_pose.point.y
            if math.hypot(dx, dy) < GOAL_THRESH:
                self.get_logger().info("Faking that we ate pellet")
                self.pellet_effect_remaining = self.fake_pellet_duration
                self.current_goal = None
                if self.goal_timer is not None:
                    self.goal_timer.cancel()
                    self.goal_timer = None
                self.select_rand_goal()
    
    def request_blinky_state(self):
        req = Bool()
        req.data = True
        self.pubblinkyrequest.publish(req)
        self.get_logger().debug('Requested Blinky state update')

    def cb_blinky_state(self, msg: BlinkyState):
        self.blinky_pose = msg.current_pose
        self.blinky_plan = msg.plan
        npts = len(msg.plan.poses)
        self.get_logger().info(f'[Blinky] pose=({msg.current_pose.pose.position.x}, {msg.current_pose.pose.position.y}),'
                               f' Plan has {npts} inputs')
        self.blinky_trajectory = []
        for ps in msg.plan.poses:
            t = ps.header.stamp.sec + ps.header.stamp.nanosec * 1e-9
            self.blinky_trajectory.append((t, ps.pose.position.x, ps.pose.position.y))
            self.blinky_trajectory.sort()
    
    def get_blinky_position_at(self, t):
        traj = self.blinky_trajectory
        if not traj:
            return None
        if t <= traj[0][0]: 
            return traj[0][1], traj[0][2]
        if t >= traj[-1][0]: 
            return traj[-1][1], traj[-1][2]
        for (t0, x0, y0), (t1, x1, y1) in zip(traj, traj[1:]):
            if t0 <= t <= t1:
                a = (t - t0)/(t1-t0)
                return x0 + a * (x1-x0), y0 + a * (y1-y0)
        return None
        
    def cb_game_state(self, msg: GameState):
        now = self.get_clock().now()
        self.game_start_time = msg.game_start_time
        self.current_score = msg.current_score
        self.pacdots_eaten = msg.pacdots_eaten

        if not self.autonomy_active and now >= Time.from_msg(self.game_start_time) and now <= Time.from_msg(self.game_start_time) + Duration(seconds=5):
            autonomy_msg = Bool()
            autonomy_msg.data = True
            self.pubautonomy.publish(autonomy_msg)
            self.get_logger().info("Game start time reached - activating autonomy")

        old = self.pellet_effect_remaining
        if msg.power_pellet_active:
            pellet_end_time = Time.from_msg(msg.power_pellet_end_time)
            rem = (pellet_end_time - now).nanoseconds * 1e-9
            self.pellet_effect_remaining = max(rem, 0.0)
        else:
            self.pellet_effect_remaining = 0.0

        self.safe_from_blinky_remaining = self.pellet_effect_remaining

        if old <= 0.0 and self.pellet_effect_remaining > 0.0:
            self.get_logger().info('Pellet eaten - pellet effect active, replanning!')
            self.current_goal = None
            if self.goal_timer is not None:
                self.goal_timer.cancel()
                self.goal_timer = None
            self.select_rand_goal()
    
    def cb_autonomy(self, msg: Bool):
        """Callback for autonomy status changes"""
        previous_status = self.autonomy_active
        self.autonomy_active = msg.data
        status = "ON" if self.autonomy_active else "OFF"
        self.get_logger().info(f"Autonomy status changed to: {status}")
        
        if self.autonomy_active and not previous_status:
            # Reset current goal and select a new one based on current state
            self.current_goal = None
            if self.start_x is not None and self.start_y is not None:
                # We know our position - can select goal immediately
                self.select_rand_goal()
                self.get_logger().info("Autonomy mode activated - periodic goal publishing started")
            else:
                # Wait for position information
                self.get_logger().info("Waiting for position information before selecting first goal")
                # This will be handled when odometry comes in

        if not self.autonomy_active and previous_status:
            # Stop periodic goal selection when autonomy is turned off
            if self.goal_timer is not None:
                self.goal_timer.cancel()
                self.goal_timer = None
                self.get_logger().info("Autonomy mode deactivated - periodic goal publishing stopped")
            self.current_goal = None

    def select_rand_goal(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.goal_timer is not None and now - self.last_goal_pick < self.min_goal_interval:
            self.get_logger().debug('select_rand_goal() called too soon after last pick, returning')
            return

        if not self.autonomy_active:
            self.get_logger().warn("Cannot select random goal - autonomy mode is OFF")
            return
        if self.map_grid is None:
            self.get_logger().warn("Cannot select random goal - map not available")
            return
        # If we don't know our position yet, wait
        if self.start_x is None or self.start_y is None:
            self.get_logger().warn("Cannot select goal - robot position unknown")
            return
            
        # Reset the timer whenever we select a new goal
        if self.goal_timer is not None:
            self.goal_timer.cancel()
            self.goal_timer = None

        # Check if power pellet is active (at least 1 sec left) and we have Blinky's state
        if self.pellet_effect_remaining > 1.0 and self.blinky_pose is not None:
            # Calculate if Blinky is reachable within remaining time (robot speed = 0.2 m/s)
            blinky_x = self.blinky_pose.pose.position.x
            blinky_y = self.blinky_pose.pose.position.y
            
            if self.start_x is not None and self.start_y is not None:
                distance_to_blinky = math.hypot(blinky_x - self.start_x, blinky_y - self.start_y)
                time_needed = distance_to_blinky / 0.2  # time = distance/speed
                
                if time_needed < self.pellet_effect_remaining:
                    # Check if Blinky's position is valid in the map
                    u = int((blinky_x - self.origin_x) / self.res)
                    v = int((blinky_y - self.origin_y) / self.res)

                    if (0 <= u < self.width and 0 <= v < self.height and
                        not self.obstacle_map[v, u]):

                        # Create PoseStamped message for Blinky's position
                        goal_msg = PoseStamped()
                        goal_msg.header.stamp = self.get_clock().now().to_msg()
                        goal_msg.header.frame_id = 'map'
                        goal_msg.pose.position.x = blinky_x
                        goal_msg.pose.position.y = blinky_y
                        goal_msg.pose.position.z = 0.0

                        # Default orientation (face current heading)
                        if self.start_theta is not None:
                            goal_msg.pose.orientation.z = math.sin(self.start_theta / 2)
                            goal_msg.pose.orientation.w = math.cos(self.start_theta / 2)
                        else:
                            goal_msg.pose.orientation.w = 1.0

                        # Process the goal
                        self.cb_goal(goal_msg)
                        self.last_goal_pick = now

                        if self.current_goal is not None:
                            self.goal_reached = False
                            self.get_logger().info(f"Selected Blinky at ({blinky_x:.2f}, {blinky_y:.2f}) - Time needed: {time_needed:.1f}s, Power left: {self.pellet_effect_remaining:.1f}s")
                            self.goal_timer = self.create_timer(GOAL_INTERVAL, self.select_rand_goal)
                            return
                        else:
                            self.get_logger().warn("Blinky position is not valid - trying power pellet or random goal")
                else:
                    self.get_logger().info(f"Blinky too far ({distance_to_blinky:.2f}m) - need {time_needed:.1f}s but only {self.pellet_effect_remaining:.1f}s power left")

        # If power pellet is not active or Blinky not reachable, try for power pellet
        if self.pellet_current_pose is not None and self.pellet_effect_remaining == 0.0:
            pellet_x = self.pellet_current_pose.point.x
            pellet_y = self.pellet_current_pose.point.y

            # Check if pellet position is valid in the map
            u = int((pellet_x - self.origin_x) / self.res)
            v = int((pellet_y - self.origin_y) / self.res)

            if (0 <= u < self.width and 0 <= v < self.height and
                not self.obstacle_map[v, u]):

                # Create PoseStamped message from PointStamped
                goal_msg = PoseStamped()
                goal_msg.header = self.pellet_current_pose.header  # reuse frame + timestamp
                goal_msg.pose.position.x = pellet_x
                goal_msg.pose.position.y = pellet_y
                goal_msg.pose.position.z = 0.0  # z=0 assumed in 2D planning

                # Default orientation (no rotation or use current heading)
                if self.start_theta is not None:
                    goal_msg.pose.orientation.z = math.sin(self.start_theta / 2)
                    goal_msg.pose.orientation.w = math.cos(self.start_theta / 2)
                else:
                    goal_msg.pose.orientation.w = 1.0

                # Process the goal
                self.cb_goal(goal_msg)

                if self.current_goal is not None:
                    self.goal_reached = False
                    self.get_logger().info(f"Selected power pellet at ({pellet_x:.2f}, {pellet_y:.2f})")
                    self.goal_timer = self.create_timer(GOAL_INTERVAL, self.select_rand_goal)
                    return
                else:
                    self.get_logger().warn("Power pellet position is not valid - trying random goal selection")

        # If neither power pellet nor Blinky are options, select random goal
        self.get_logger().info("No power pellet or reachable Blinky - selecting random goal")
        for _ in range(MAX_TRIES):
            x, y, theta = self.sample_random_state()
            
            # Create PoseStamped message
            goal_msg = PoseStamped()
            goal_msg.header.stamp = self.get_clock().now().to_msg()
            goal_msg.header.frame_id = 'map'
            goal_msg.pose.position.x = x
            goal_msg.pose.position.y = y
            goal_msg.pose.orientation.z = math.sin(theta / 2)
            goal_msg.pose.orientation.w = math.cos(theta / 2)
            
            # Process the goal - this will set self.current_goal if valid
            self.cb_goal(goal_msg)
            
            if self.current_goal is not None:
                self.goal_reached = False
                self.get_logger().info(f"Selected new goal at ({x:.2f}, {y:.2f})")
                # Create new timer for next goal selection
                self.goal_timer = self.create_timer(GOAL_INTERVAL, self.select_rand_goal)
                return
        
        self.get_logger().warn("Failed to find valid random goal after MAX_TRIES")
        self.last_goal_pick = now
        self.goal_timer = self.create_timer(GOAL_INTERVAL, self.select_rand_goal)

    def check_goal_reached(self):
        """Check if current goal has been reached and handle accordingly"""
        if not self.autonomy_active:
            return False
            
        if self.current_goal is None or self.start_x is None:
            return False
            
        dist = math.hypot(self.start_x - self.current_goal[0], 
                        self.start_y - self.current_goal[1])
        
        if dist < GOAL_THRESH:
            if not self.goal_reached:  # Only log once per goal
                self.goal_reached = True
                self.get_logger().info("Goal reached! Selecting new goal...")
                
                # Cancel any existing goal timer
                if self.goal_timer is not None:
                    self.goal_timer.cancel()
                    self.goal_timer = None
                    
                # Immediately select new goal
                if self.pellet_current_pose is not None:
                    px = self.pellet_current_pose.point.x 
                    py = self.pellet_current_pose.point.y
                    if abs(px - self.current_goal[0]) < self.res and abs(py - self.current_goal[1]) < self.res:
                        self.get_logger().info('Pellet collected, clear pellet current pose')
                        self.pellet_current_pose = None

                self.current_goal = None
                self.select_rand_goal()
            return True
            
        self.goal_reached = False  # Reset if we've moved away from goal
        return False
    

    def cb_map(self, msg: OccupancyGrid):
        self.map = msg
        self.width = msg.info.width
        self.height = msg.info.height
        self.res = msg.info.resolution
        self.origin_x = msg.info.origin.position.x
        self.origin_y = msg.info.origin.position.y
        data = np.array(msg.data, dtype = np.int8).reshape((self.height, self.width))
        self.map_grid = (data > 0)

        # Initialize obstacle map as copy of static map
        self.obstacle_map = self.map_grid.copy()
        self.mapping_active = True

        self.get_logger().info( f'Map received: {msg.info.width} x {msg.info.height} cells, resolution {msg.info.resolution}')

    def cb_scan(self, msg: LaserScan):
        if not self.mapping_active or self.obstacle_map is None:
            return
            
        # Wait until we have valid transform data
        try:
            # Check if transform is available at all
            self.tf_buffer.lookup_transform(
                'map',
                msg.header.frame_id,
                rclpy.time.Time(),  # Just checking availability
                timeout=Duration(seconds=0.1))
        except tf2_ros.TransformException:
            self.get_logger().debug('TF data not yet available, skipping scan')
            return
        
        self.scan_buffer.append(msg)
        
        # Process scan buffer when we have enough scans
        '''if len(self.scan_buffer) == self.scan_buffer.maxlen:
            self.update_obstacle_map()'''
        self.update_obstacle_map()

    def update_obstacle_map(self):
        if not self.mapping_active or self.obstacle_map is None or self.start_x is None:
            return
        #UNTESTED: Skip update if robot is spinning
        if self.is_spinning:
            self.get_logger().debug("Skipping obstacle map update - robot is spinning")
            return
        # Reset to known map but keep previously detected obstacles
        dyn = self.map_grid.copy()
        margin_cells = int(self.safety_margin / self.res)
        
        # Process each scan in buffer
        for scan in self.scan_buffer:
            angle_min = scan.angle_min
            angle_inc = scan.angle_increment
            
            try:
                # Try to get transform at scan time, with multiple fallback options
                try:
                    # First try with exact timestamp
                    tf_scan = self.tf_buffer.lookup_transform(
                        'map', 
                        scan.header.frame_id, 
                        rclpy.time.Time.from_msg(scan.header.stamp),
                        timeout=Duration(seconds=0.1))
                except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException) as ex:
                    self.get_logger().debug(f"Transform lookup failed at exact time, trying latest: {str(ex)}")
                    # Fall back to latest available transform
                    tf_scan = self.tf_buffer.lookup_transform(
                        'map',
                        scan.header.frame_id,
                        rclpy.time.Time(),  # Latest available
                        timeout=Duration(seconds=0.1))
                
                pt = PlanarTransform.fromTransform(tf_scan.transform)
                sensor_x = pt.x()
                sensor_y = pt.y()
                sensor_theta = pt.theta()

                for i, r in enumerate(scan.ranges):
                    if r < scan.range_min or r > scan.range_max:
                        continue
                        
                    angle = angle_min + i * angle_inc
                    x = sensor_x + r * math.cos(angle + sensor_theta)
                    y = sensor_y + r * math.sin(angle + sensor_theta)
                    
                    # Convert to map coordinates
                    u = int((x - self.origin_x) / self.res)
                    v = int((y - self.origin_y) / self.res)
                    
                    # Mark obstacle if not too close to known walls
                    if (0 <= u < self.width and 0 <= v < self.height and 
                        not self.is_near_known_obstacle(u, v, margin=margin_cells)):
                        dyn[v, u] = True
            
            except tf2_ros.TransformException as ex:
                self.get_logger().warn(f'Skipping scan due to transform error: {ex}')
                continue
        
        self.obstacle_map = dyn

    def is_near_known_obstacle(self, u, v, margin=3):
        u_min = max(0, u - margin)
        u_max = min(self.width - 1, u + margin)
        v_min = max(0, v - margin)
        v_max = min(self.height - 1, v + margin)
        
        return np.any(self.map_grid[v_min:v_max+1, u_min:u_max+1])

    def publish_obstacle_map(self):
        if self.obstacle_map is None:
            return
            
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info = self.map.info  # Same metadata as static map
        msg.data = (self.obstacle_map * 100).astype(np.int8).flatten().tolist()
        self.obstacle_pub.publish(msg)

    def isFree(self, x: float, y: float, theta: float):
        """Check against both static and dynamic obstacles"""
        """Debug version: only check the center cell."""
        '''if self.obstacle_map is None:
            return False

        u = int((x - self.origin_x) / self.res)
        v = int((y - self.origin_y) / self.res)

        # out-of-bounds => not free
        if u < 0 or v < 0 or u >= self.width or v >= self.height:
            return False

        # Debug log:
        blocked = self.obstacle_map[v, u]
        self.get_logger().debug(f"isFree check @ {(u,v)} -> {'blocked' if blocked else 'free'}")
        return not blocked'''
        if self.obstacle_map is None:
            return False
            
        # Convert to map coordinates
        u = int((x - self.origin_x) / self.res)
        v = int((y - self.origin_y) / self.res)
        
        # Check bounds
        if u - DELTA < 0 or v - DELTA < 0 or u + DELTA >= self.width or v + DELTA >= self.height:
            return False
            
        # Check obstacle map slice
        map_slice = self.obstacle_map[v-DELTA:v+DELTA+1, u-DELTA:u+DELTA+1]
        angle_deg = -180.0 / math.pi * theta
        mask_rotate = imutils.rotate(ROBOT_MASK.astype(np.uint8)*1, angle=angle_deg)
        mask_bool = (mask_rotate > 0)
        h, w = mask_bool.shape
        start_r = (h - MASK_SIZE) // 2
        start_c = (w - MASK_SIZE) // 2
        mask_cropped = mask_bool[start_r:start_r+MASK_SIZE, start_c:start_c+MASK_SIZE]
        
        collision = np.logical_and(map_slice, mask_cropped).any()
        return not collision

    def cb_stuck(self, msg: Bool):

        self.get_logger().info(f"Received stuck message: {msg.data}")

        if not msg.data:
            return
        
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_replan_time < self.replan_cooldown:
            self.get_logger().debug('Ignoring stuck cooldown, too soon')
            return
        
        if self.current_goal:
            dist_to_goal = math.hypot(self.start_x - self.current_goal[0], self.start_y - self.current_goal[1])
            if dist_to_goal < 0.05:
                self.get_logger().info("Stuck but at goal - no replan needed")
                return
            
            self.get_logger().info("ROBOT IS STUCK!!!!! Starting obstacle mapping and re-planning")
            self.mapping_active = True
            self.scan_buffer.clear()
            self.trigger_replan()
            self.last_replan_time = now

        else:
            self.get_logger().warn("Stuck but no goal set - cannot replan")

    def trigger_replan(self):
        if self.current_goal is None:
            self.get_logger().error("Cannot replan - no goal set!")
            return
            
        if self.start_x is None:
            self.get_logger().error("Cannot replan - robot position unknown!")
            return
        
        if self.check_goal_reached():
            if self.autonomy_active:
                if self.goal_timer is not None:
                    self.goal_timer.cancel()
                    self.goal_timer = None
                
                self.get_logger().info("Current goal already reached - selecting new goal")
                self.current_goal = None
                self.select_rand_goal()
            else:
                self.get_logger().info("Current goal already reached - no need to replan")
            return
        self.get_logger().info("Attempting to replan path...")
        
        # Get current state and goal
        start = (self.start_x, self.start_y, self.start_theta)
        goal = self.current_goal
        
        # Plan new path
        path_msg = self.plan_path(start, goal)
        
        if path_msg:
            self.get_logger().info(f"Replan successful! Path has {len(path_msg.poses)} poses")
            self.pubpath.publish(path_msg)
            return
        else:
            self.get_logger().error("Replan failed to find a valid path!")
            
            # Try again with more relaxed parameters
            old_step = self.step_size
            old_thresh = self.goal_thresh
            self.step_size *= 1.5  # Increase step size
            self.goal_thresh *= 1.5  # Increase goal threshold
            path_msg = self.plan_path(start, goal)

            self.step_size = old_step
            self.goal_thresh = old_thresh
            
            if path_msg:
                self.pubpath.publish(path_msg)
                self.get_logger().warn("Second replan attempt succeeded with relaxed parameters")
                return
            else:
                self.get_logger().error("All replan attempts failed!")
                self.current_goal = None
                if self.goal_timer is not None:
                    self.goal_timer.cancel()
                    self.goal_timer = None
                self.select_rand_goal()
    
    def sample_random_state(self):
        if self.map_grid is None:
            if self.start_x is not None:
                return (self.start_x, self.start_y, self.start_theta)
            return (0.0, 0.0, 0.0)
        x_min = self.origin_x
        x_max = self.origin_x + self.width * self.res
        y_min = self.origin_y
        y_max = self.origin_y + self.height * self.res
        for _ in range(MAX_TRIES):
            x = np.random.uniform(x_min, x_max)
            y = np.random.uniform(y_min, y_max)
            theta = np.random.uniform(-math.pi, math.pi)
            if self.isFree(x, y, theta):
                free = self.isFree(x, y, theta)
                self.get_logger().debug(f'sample_random_state -> {(x, y, theta)} is {free}')
                return x, y, theta
        if self.start_x is not None:
            return self.start_x, self.start_y, self.start_theta
        return (x_min + x_max) / 2, (y_min + y_max) / 2, 0.0
    
    def distance(self, s1, s2):
        '''x1, y1, t1 = s1
        x2, y2, t2 = s2
        dx = x2 - x1
        dy = y2 - y1
        dxy = math.hypot(dx, dy)
        t_drive = math.atan2(dy, dx)
        d1 = wrap_angle(t_drive - t1)
        d2 = wrap_angle(t2 - t_drive)
        return math.hypot(dxy, abs(d1) + abs(d2))'''
        return math.hypot(s2[0] - s1[0], s2[1] - s1[1])
    
    def steer_states(self, s1, s2):
        x1, y1, t1 = s1
        x2, y2, t2 = s2
        dx = x2 - x1
        dy = y2 - y1
        t_drive = math.atan2(dy, dx)
        step_theta = self.step_size / self.robot_radius
        states = []
        d1 = wrap_angle(t_drive - t1)
        n1 = max(int(abs(d1) / step_theta), 1)
        for i in range(1, n1 + 1):
            theta = t1 + d1 * i / n1
            states.append((x1, y1, theta))
        dist = math.hypot(dx, dy)
        n2 = max(int(dist / self.res), 2)
        for i in range(1, n2 + 1):
            frac = i / n2
            x = x1 + dx * frac
            y = y1 + dy * frac
            states.append((x, y, t_drive))
        d2 = wrap_angle(t2 - t_drive)
        n3 = max(int(abs(d2) / step_theta), 1)
        for i in range(1, n3 + 1):
            theta = t_drive + d2 * i / n3
            states.append((x2, y2, theta))
        return states
    
    def doesConnect(self, s1, s2):
        self.get_logger().debug(f"doesConnect: checking edge {s1} -> {s2}")
        for state in self.steer_states(s1, s2):
            free = self.isFree(state[0], state[1], state[2])
            self.get_logger().debug(f"   at {state[:2]} -> {free}")
            if not free:
                return False
        return True

    def plan_path(self, start, goal):
        if len(start) == 3:
            now = self.get_clock().now()
            start = (start[0], start[1], start[2], now.nanoseconds * 1e-9)

        if None in start:
            self.get_logger().error("Invalid start position")
            return None
        if None in goal:
            self.get_logger().error("Invalid goal position")
            return None
        
        if self.pellet_effect_remaining > 0.0 and self.blinky_trajectory:
            sx, sy, stheta, stime = start
            bx = self.blinky_pose.pose.position.x
            by = self.blinky_pose.pose.position.y
            dist = math.hypot(bx - sx, by - sy)
            des_heading = math.atan2(by - sy, bx - sx)
            t_lin = dist / self.max_v
            dtheta = wrap_angle(des_heading - stheta)
            t_ang = abs(dtheta) / self.max_w
            travel_time = t_lin + t_ang
            pred_time = stime + travel_time
            pred = self.get_blinky_position_at(pred_time)
            if pred:
                goal = (pred[0], pred[1], des_heading)
        
        nodes = [start]
        parents = [-1]
        found = False
        goal_idx = -1

        '''for _ in range(MAX_TRIES):
            if random.random() < self.goal_bias:
                sample = goal
            else:
                sample = self.sample_random_state()
            
            best_idx = 0
            best_dist = self.distance(nodes[0], sample)
            for i in range(1, len(nodes)):
                d = self.distance(nodes[i], sample)
                if d < best_dist:
                    best_dist = d
                    best_idx = i
            nearest = nodes[best_idx]

            states = self.steer_states(nearest, sample)
            new = states[-1]
            if self.doesConnect(nearest, new):
                nodes.append(new)
                parents.append(best_idx)

                if self.distance(new, goal) < self.goal_thresh and self.doesConnect(new, goal):
                    nodes.append(goal)
                    parents.append(len(nodes) - 2)
                    goal_idx = len(nodes) - 1
                    found = True
                    break'''
        
        for _ in range(MAX_TRIES):
            if random.random() < self.goal_bias:
                sample = goal
            else:
                sample = self.sample_random_state()
            best_idx = 0
            best_dist = self.distance(nodes[0], sample)
            for i in range(1, len(nodes)):
                d = self.distance(nodes[i], sample)
                if d < best_dist:
                    best_dist = d
                    best_idx = i
            nearest = nodes[best_idx]
            states = self.steer_states(nearest[:3], sample)
            times = [nearest[3]]
            for i in range(1, len(states)):
                x0, y0, theta0 = states[i-1]
                x1, y1, theta1 = states[i]
                dist = math.hypot(x1-x0, y1-y0)
                t_lin = dist / self.max_v
                dtheta = wrap_angle(theta1 - theta0)
                t_ang = abs(dtheta) / self.max_w
                times.append(times[-1] + t_lin + t_ang)
            collision = False
            for (x, y, theta), t_i in zip(states, times):
                if not self.isFree(x, y, theta):
                    collision = True
                    break
                if not (self.pellet_effect_remaining > 0):
                    blinky_pos = self.get_blinky_position_at(t_i)
                    if blinky_pos and math.hypot(x - blinky_pos[0], y - blinky_pos[1]) < (self.robot_radius + self.blinky_buffer):
                        collision = True
                        break
            if collision:
                continue

            x_new, y_new, theta_new = states[-1]
            t_new = times[-1]
            nodes.append((x_new, y_new, theta_new, t_new))
            parents.append(best_idx)

            if self.distance((x_new, y_new, theta_new), goal) < self.goal_thresh and self.doesConnect((x_new, y_new, theta_new), goal):
                nodes.append((goal[0], goal[1], goal[2], t_new))
                parents.append(len(nodes) - 2)
                goal_idx = len(nodes) - 1
                found = True
                break
        
        if not found:
            self.get_logger().warn('RRT failed to find a path')
            return None
        
        path_states = []
        idx = goal_idx
        while idx != -1:
            path_states.append(nodes[idx])
            idx = parents[idx]
        path_states.reverse()

        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        for x, y, theta, _ in path_states:
            ps = PoseStamped()
            ps.header.stamp = path_msg.header.stamp
            ps.header.frame_id = path_msg.header.frame_id
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation.z = math.sin(theta / 2)
            ps.pose.orientation.w = math.cos(theta / 2)
            path_msg.poses.append(ps)

        # Reset obstacle map after planning
        self.mapping_active = False
        self.obstacle_map = np.copy(self.map_grid)

        return path_msg

    def cb_goal(self, msg: PoseStamped):
        try:
            tf_msg = self.tf_buffer.lookup_transform('map', msg.header.frame_id, Time())
            self.get_logger().info(f'Received planner goal in frame {msg.header.frame_id}')
        except tf2_ros.TransformException as e:
            self.get_logger().error(f'TF lookup failed: {e}')
            return
        
        pt = PlanarTransform.fromTransform(tf_msg.transform)
        # Store the current goal
        goal_x = msg.pose.position.x
        goal_y = msg.pose.position.y
        q = msg.pose.orientation
        goal_theta = 2 * math.atan2(q.z, q.w)

        px = pt.x() + math.cos(pt.theta()) * goal_x - math.sin(pt.theta()) * goal_y
        py = pt.y() + math.sin(pt.theta()) * goal_x + math.cos(pt.theta()) * goal_y
        ptheta = wrap_angle(pt.theta() + goal_theta)

        self.current_goal = (px, py, ptheta)

        # Plan and publish path
        if self.start_x is None:
            self.get_logger().warn('Cannot plan path - start position not known')
            return

        #start = (self.start_x, self.start_y, self.start_theta)
        #goal = self.current_goal

        now = self.get_clock().now()
        t0 = now.nanoseconds * 1e-9
        start = (self.start_x,
                 self.start_y,
                 self.start_theta,
                 t0)

        path_msg = self.plan_path(start, self.current_goal)
        
        #path_msg = self.plan_path(start, goal)
        if path_msg:
            self.pubpath.publish(path_msg)
            self.get_logger().info(f'Published path with {len(path_msg.poses)} points')

    def cb_initialpose(self, msg: PoseWithCovarianceStamped):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        theta = 2 * math.atan2(q.z, q.w)
        free = self.isFree(x, y, theta)
        state = 'free' if free else 'blocked'
        self.get_logger().info(f'Init pose at x={x}, y={y}, theta={theta} is {state}')

    def cb_odom(self, msg: Odometry):
        try:
            tf_msg = self.tf_buffer.lookup_transform('map', msg.header.frame_id, Time())
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f'TF lookup failed in odom: {e}')
            return
        
        pt = PlanarTransform.fromTransform(tf_msg.transform)
        ox = msg.pose.pose.position.x 
        oy = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        otheta = 2.0 * math.atan2(q.z, q.w)
        mx, my = pt.inParent(ox, oy)
        mtheta = wrap_angle(pt.theta() + otheta)

        self.start_x = mx
        self.start_y = my
        self.start_theta = mtheta

        if self.autonomy_active and self.current_goal is None and self.goal_timer is None:
            self.get_logger().info("Autonomy active and no goal set - selecting initial goal")
            self.select_rand_goal()

        #self.get_logger().debug(f'Start pose updated: x = {self.start_x}, y = {self.start_y}, theta = {self.start_theta}')

        wz = msg.twist.twist.angular.z
        
        if abs(wz) > self.spin_threshold:
            if not self.is_spinning:
                self.is_spinning = True
                self.get_logger().info('Robot is spinning, NO MORE OBSMAP Updates!')
        else:
            if self.is_spinning:
                self.is_spinning = False
                self.get_logger().info('No more spin, Update OBSMAP')

def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except BaseException as ex:
        print("Ending due to an exception: %s" % repr(ex))
        traceback.print_exc()
    
    node.shutdown()
    rclpy.shutdown()

if __name__ == "__main__":
    main()