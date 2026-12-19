#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped, Point
from nav_msgs.msg import OccupancyGrid, Path
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener, TransformException
import numpy as np
import cv2
import math
import heapq
import time


class Task2(Node):
    def __init__(self):
        super().__init__('task2_node')

        # Controller and planning parameters
        self.maxLinearVel = 0.5
        self.maxAngularVel = 1.5
        self.kp_linear = 1.5
        self.kp_angular = 2.0
        self.clearance = 0.26
        self.narrowClearance = 0.20
        self.dynamicClearance = 0.30
        self.narrowDynamicClearance = 0.26
        self.wallTolerance = 0.18
        self.narrowSpeed = 0.30
        self.openClearance = 0.30
        self.planningClearance = 0.40
        self.lookahead = 0.75
        self.narrowLookahead = 0.40
        self.predictionTime = 0.80
        self.goalTolerance = 0.10
        self.angleTolerance = 0.12
        self.obstacleMemory = 0.5
        self.trackMemory = 1.5
        self.dynamicPredictionTime = 1.2
        self.replanDelay = 1.0
        self.recoverySpeed = 0.25

        self.map = self.scan = self.goal = None
        self.path = []
        self.scan_time = self.last_plan = self.last_update = -math.inf
        self.last_progress = self.last_recovery = -math.inf
        self.progress_pose = None
        self.recovery_until = 0.0
        self.recovery_cmd = (0.0, 0.0)
        self.recovery_count = 0
        self.narrow = False
        self.last_status = None
        self.last_debug = -math.inf
        self.tracks = []
        self.track_stamp = None
        self.tracked_points = None
        self.predicted_points = []
        self.blocked_since = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/move_base_simple/goal', self.goal_callback, 10)

        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/global_plan', 10)
        self.debug_pub = self.create_publisher(MarkerArray, '/task2_debug', map_qos)

        self.timer = self.create_timer(0.1, self.timer_cb)

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def yaw(self, q):
        return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))

    def wrap(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def status(self, msg):
        if msg != self.last_status:
            self.get_logger().info(msg)
            self.last_status = msg

    def map_callback(self, msg):
        if msg.info.resolution <= 0 or not msg.info.width or not msg.info.height:
            return

        self.map = msg
        self.frame = msg.header.frame_id or 'map'
        self.res = msg.info.resolution
        self.origin = msg.info.origin.position
        self.angle = self.yaw(msg.info.origin.orientation)

        grid = np.array(msg.data).reshape(msg.info.height, msg.info.width)

        self.free = (grid >= 0) & (grid <= 25)
        self.static_distance = cv2.distanceTransform((grid <= 25).astype(np.uint8), cv2.DIST_L2, 5)*self.res

        # Initialize the dynamic obstacle map
        self.observed = np.full(grid.shape, -np.inf)
        self.dynamic = np.zeros(grid.shape, dtype=bool)
        self.dynamic_distance = np.full(grid.shape, np.inf)
        self.distance = self.static_distance.copy()
        self.open_space = self.free & (self.static_distance >= self.openClearance)

        self.path = []
        self.last_update = self.last_plan = self.last_debug = -math.inf
        self.tracks = []
        self.track_stamp = None
        self.tracked_points = None
        self.predicted_points = []
        self.blocked_since = None

    def scan_callback(self, msg):
        self.scan = msg
        self.scan_time = self.now()

    def goal_callback(self, msg):
        if msg.header.frame_id not in ('', 'map', getattr(self, 'frame', 'map')):
            self.get_logger().warn('Goal must be in the map frame')
            return

        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.goal_yaw = self.yaw(msg.pose.orientation)

        self.path = []
        self.last_plan = -math.inf
        self.recovery_until = 0.0
        self.recovery_count = 0
        self.progress_pose = None
        self.blocked_since = None

        self.move_ttbot(0.0, 0.0)
        self.publish_path()
        self.status(f'New goal: {self.goal}')

    def get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.frame, 'base_footprint', Time())
            p = t.transform.translation
            return p.x, p.y, self.yaw(t.transform.rotation)

        except TransformException:
            return None

    def world_to_grid(self, x, y):
        dx, dy = x-self.origin.x, y-self.origin.y
        c, s = math.cos(self.angle), math.sin(self.angle)

        return math.floor((-s*dx+c*dy)/self.res), math.floor((c*dx+s*dy)/self.res)

    def grid_to_world(self, row, col):
        x, y = (col+0.5)*self.res, (row+0.5)*self.res
        c, s = math.cos(self.angle), math.sin(self.angle)

        return self.origin.x+c*x-s*y, self.origin.y+s*x+c*y

    def is_safe(self, cell, mask):
        r, c = cell

        return 0 <= r < mask.shape[0] and 0 <= c < mask.shape[1] and mask[r,c]

    def scan_points(self, frame):
        # Convert LiDAR points into the requested frame
        try:
            t = self.tf_buffer.lookup_transform(frame, self.scan.header.frame_id, Time.from_msg(self.scan.header.stamp))

        except TransformException:
            return None

        ranges = np.array(self.scan.ranges)
        angles = self.scan.angle_min + np.arange(len(ranges))*self.scan.angle_increment

        valid = np.isfinite(ranges) & (ranges >= self.scan.range_min) & (ranges <= self.scan.range_max)

        if not np.any(valid) and not np.any(np.isposinf(ranges)):
            return None

        angles = angles[valid]+self.yaw(t.transform.rotation)
        p = t.transform.translation

        return p.x+ranges[valid]*np.cos(angles), p.y+ranges[valid]*np.sin(angles)

    def update_tracks(self, world_points, odom_points, stamp):
        # Group nearby LiDAR returns that do not belong to mapped walls.
        cloud = np.column_stack(odom_points)
        groups, group = [], []
        for i, (x,y) in enumerate(zip(*world_points)):
            cell = self.world_to_grid(x,y)
            if not self.is_safe(cell,self.free) or self.static_distance[cell] <= self.wallTolerance:
                if group:
                    groups.append(group)
                    group = []
                continue
            if group and np.linalg.norm(cloud[i]-cloud[group[-1]]) > 0.15:
                groups.append(group)
                group = []
            group.append(i)
        if group:
            groups.append(group)

        # Join a cluster split at the beginning/end of a full LiDAR scan.
        full_scan = abs(self.scan.angle_increment)*(len(self.scan.ranges)-1) > 5.5
        if full_scan and len(groups) > 1 and np.linalg.norm(cloud[groups[0][0]]-cloud[groups[-1][-1]]) < 0.15:
            groups[0] = groups[-1]+groups[0]
            groups.pop()

        groups = [g for g in groups if len(g) >= 3]
        centers = [np.mean(cloud[g],axis=0) for g in groups]
        if self.track_stamp is not None and stamp < self.track_stamp:
            self.tracks = []
        old = [track for track in self.tracks if 0 < stamp-track[3] <= self.trackMemory]
        self.tracks = []
        self.tracked_points = np.zeros(len(cloud),dtype=bool)

        # Match clusters to their previous predicted positions, one at a time.
        pairs = []
        for i, center in enumerate(centers):
            for j, (previous,velocity,_,seen) in enumerate(old):
                dt = stamp-seen
                error = np.linalg.norm(center-previous-velocity*dt)
                if error < min(0.55,0.18+0.45*dt):
                    pairs.append((error,i,j))
        matches, used = {}, set()
        for _,i,j in sorted(pairs):
            if i not in matches and j not in used:
                matches[i] = j
                used.add(j)

        for i, group in enumerate(groups):
            velocity = np.zeros(2)
            if i in matches:
                previous, old_velocity, _, seen = old[matches[i]]
                dt = stamp-seen
                measured = (centers[i]-previous)/max(dt,0.05)
                # Limit noisy estimates from partial views of an obstacle.
                speed = np.linalg.norm(measured)
                if speed > 0.60:
                    measured *= 0.60/speed
                velocity = 0.7*measured+0.3*old_velocity
                if np.linalg.norm(velocity) < 0.06:
                    velocity[:] = 0.0
            self.tracks.append((centers[i],velocity,cloud[group],stamp))
            self.tracked_points[group] = True

        # Retain unmatched tracks briefly if an obstacle goes out of view.
        self.tracks += [track for j,track in enumerate(old) if j not in used]
        self.track_stamp = stamp

    def prepare_prediction(self, odom_points, stamp):
        # Use the latest robot pose in odom so robot motion is not obstacle motion.
        try:
            tf = self.tf_buffer.lookup_transform('base_footprint','odom',Time())
        except TransformException:
            return None
        theta = self.yaw(tf.transform.rotation)
        c,s = math.cos(theta),math.sin(theta)
        R = np.array([[c,-s],[s,c]])
        offset = np.array([tf.transform.translation.x,tf.transform.translation.y])
        points = np.column_stack(odom_points) @ R.T+offset
        scan_age = max(0.0,Time.from_msg(tf.header.stamp).nanoseconds*1e-9-stamp)
        if scan_age > 0.5:
            return None
        self.predicted_points = []
        for _,velocity,cloud,seen in self.tracks:
            age = stamp-seen+scan_age
            if 0 <= age <= self.trackMemory:
                local_cloud = (cloud+velocity*age) @ R.T+offset
                self.predicted_points.append((local_cloud, R @ velocity, age))
        # Only remove tracked returns from the stationary-point check.
        if self.track_stamp == stamp and self.tracked_points is not None:
            points = points[~self.tracked_points]
        return points[:,0],points[:,1]

    def update_dynamic_obstacles(self, points, fresh_scan=True):
        # Remember new obstacles in known free space, ignoring mapped walls
        now = self.now()

        if fresh_scan:
            for x, y in zip(*points):
                cell = self.world_to_grid(x, y)

                if self.is_safe(cell, self.free) and self.static_distance[cell] > self.wallTolerance:
                    self.observed[cell] = now

        # Remove observations older than the obstacle memory
        self.dynamic = now-self.observed < self.obstacleMemory

        self.dynamic_distance = cv2.distanceTransform((~self.dynamic).astype(np.uint8), cv2.DIST_L2, 5)*self.res

        # Combine static and dynamic obstacle distances
        self.distance = np.minimum(self.static_distance, self.dynamic_distance)
        self.open_space = self.free & (self.static_distance >= self.openClearance)

        self.last_update = now
        if now-self.last_debug >= 0.25:
            self.publish_debug()
            self.last_debug = now

    def planning_mask(self, start, narrow=False, static_only=False):
        # Reduce clearance in narrow passages
        clearance = self.narrowClearance if narrow else self.clearance
        dynamicClearance = self.narrowDynamicClearance if narrow else self.dynamicClearance

        free = self.free if static_only else self.free & ~self.dynamic
        distance = np.full_like(self.static_distance, np.inf) if static_only else self.dynamic_distance
        mask = free & (self.static_distance >= clearance) & (distance >= dynamicClearance)

        if self.is_safe(start, mask) or not self.is_safe(start, free):
            return mask

        # Allow local escape from inflated regions, not occupied cells
        static_min = max(0.19, min(clearance, float(self.static_distance[start])-0.02))
        dynamic_min = max(0.24, min(dynamicClearance, float(distance[start])-0.02))

        r, c = start
        rr, cc = np.ogrid[:mask.shape[0], :mask.shape[1]]
        local = (rr-r)**2+(cc-c)**2 <= (0.45/self.res)**2

        relaxed = free & (self.static_distance >= static_min) & (distance >= dynamic_min)

        return mask | (local & relaxed)

    def a_star(self, start, goal, mask):
        if not self.is_safe(start, mask) or not self.is_safe(goal, mask):
            return []

        # f = g + h, using Euclidean distance
        queue = [(math.dist(start, goal), 0.0, start)]
        costs, parent = {start: 0.0}, {}

        moves = [(1,0), (-1,0), (0,1), (0,-1), (1,1), (1,-1), (-1,1), (-1,-1)]
        deadline = time.perf_counter()+0.75

        while queue and time.perf_counter() < deadline:
            _, cost, cell = heapq.heappop(queue)

            if cost > costs[cell]:
                continue

            if cell == goal:
                path = [self.goal]

                while cell != start:
                    path.append(self.grid_to_world(*cell))
                    cell = parent[cell]

                return path[::-1]

            r, c = cell

            for dr, dc in moves:
                neighbor = (r+dr,c+dc)

                if not self.is_safe(neighbor, mask):
                    continue

                # Prevent diagonal paths from cutting corners
                if dr and dc and not (mask[r+dr,c] and mask[r,c+dc]):
                    continue

                # Favor paths farther away from obstacles
                penalty = 1.0+2.0*max(0.0, (self.planningClearance-self.distance[neighbor])/self.planningClearance)
                new_cost = cost+math.hypot(dr,dc)*penalty

                if new_cost < costs.get(neighbor, math.inf):
                    costs[neighbor], parent[neighbor] = new_cost, cell

                    heapq.heappush(queue, (new_cost+math.dist(neighbor,goal), new_cost, neighbor))

        return []

    def path_planner(self, pose):
        start = self.world_to_grid(*pose[:2])
        goal = self.world_to_grid(*self.goal)

        # Try normal clearance before reducing inflation
        for narrow in (False, True):
            mask = self.planning_mask(start, narrow)
            path = self.a_star(start, goal, mask)

            if path:
                self.narrow = narrow
                return path

        return []

    def line_clear(self, a, b, mask):
        # Check if the direct path between two points is safe
        n = max(1, math.ceil(math.dist(a,b)/(0.25*self.res)))
        previous = self.world_to_grid(*a)

        for i in range(n+1):
            cell = self.world_to_grid(a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n)

            if not self.is_safe(cell, mask):
                return False

            if not mask[previous[0],cell[1]] or not mask[cell[0],previous[1]]:
                return False

            previous = cell

        return True

    def command_clear(self, pose, points, v, w, mask, escape=False):
        # Predict robot motion and moving obstacle positions at the same times.
        px, py = points
        c, s = math.cos(pose[2]), math.sin(pose[2])
        moving = any(np.linalg.norm(velocity) > 0.06 for _,velocity,_ in self.predicted_points)
        horizon = self.dynamicPredictionTime if moving else self.predictionTime

        # During recovery, allow an existing dynamic overlap to decrease.
        previous_gaps = []
        for cloud,velocity,age in self.predicted_points:
            margin = 0.025+0.06*age
            gap = np.maximum.reduce((-0.23-margin-cloud[:,0],
                                    cloud[:,0]-0.12-margin,
                                    np.abs(cloud[:,1])-0.18-margin))
            previous_gaps.append(gap)

        for t in np.linspace(0.0,horizon,13):
            a = w*t
            dx = v*t if abs(w) < 1e-6 else v*math.sin(a)/w
            dy = 0.0 if abs(w) < 1e-6 else v*(1-math.cos(a))/w
            ca,sa = math.cos(a),math.sin(a)

            x = ca*(px-dx)+sa*(py-dy)
            y = -sa*(px-dx)+ca*(py-dy)
            if np.any((x > -0.23) & (x < 0.12) & (np.abs(y) < 0.18)):
                return False

            if v and not self.is_safe(self.world_to_grid(pose[0]+c*dx-s*dy,pose[1]+s*dx+c*dy),mask):
                return False

            # Translate each tracked obstacle using its estimated velocity.
            for i,(cloud,velocity,age) in enumerate(self.predicted_points):
                predicted = cloud+velocity*t
                x = ca*(predicted[:,0]-dx)+sa*(predicted[:,1]-dy)
                y = -sa*(predicted[:,0]-dx)+ca*(predicted[:,1]-dy)
                margin = 0.025+0.04*t+0.06*age
                gap = np.maximum.reduce((-0.23-margin-x,
                                        x-0.12-margin,
                                        np.abs(y)-0.18-margin))
                if escape:
                    old = previous_gaps[i]
                    # Never introduce a new overlap or deepen an existing one.
                    if np.any((gap < 0) & ((old >= 0) | (gap < old-1e-8))):
                        return False
                    if t == horizon and np.any(gap < 0):
                        return False
                    previous_gaps[i] = gap
                elif np.any(gap < 0):
                    return False

        return True

    def path_follower(self, pose, points, mask):
        x, y, theta = pose
        start = self.world_to_grid(x,y)

        lookahead = self.lookahead if self.is_safe(start, self.open_space) else self.narrowLookahead
        index = None

        # Select the farthest visible waypoint within the lookahead distance
        for i, point in enumerate(self.path):
            rho = math.dist((x,y), point)

            if i > 0 and rho > lookahead:
                break

            if not self.line_clear((x,y), point, mask):
                break

            if rho > 0.045 or i == len(self.path)-1:
                index = i

        if index is None:
            return False

        gx, gy = self.path[index]

        # Calculate distance and heading error
        rho = math.hypot(gx-x,gy-y)
        alpha = self.wrap(math.atan2(gy-y,gx-x)-theta)

        near_wall = not self.line_clear((x,y), (gx,gy), self.open_space)
        speed_limit = self.narrowSpeed if near_wall else self.maxLinearVel

        direction = 1.0
        full_scan = abs(self.scan.angle_increment)*(len(self.scan.ranges)-1) > 5.5

        # Reverse instead of turning around in confined spaces
        if near_wall and full_scan and abs(alpha) > 2.1:
            direction = -1.0
            alpha = self.wrap(alpha-math.pi)
            speed_limit = 0.20

        # Proportional velocity controller
        v = direction*min(speed_limit, self.kp_linear*rho)*max(0.0,math.cos(alpha))**2
        w = np.clip(self.kp_angular*alpha,-self.maxAngularVel,self.maxAngularVel)

        if abs(alpha) > (0.55 if near_wall else 0.85):
            v = 0.0

        # Try alternative velocities if the original command is unsafe
        commands = [(v,w),(v,0.5*w),(0.75*v,w),(0.75*v,0.5*w),
                    (0.5*v,w),(0.5*v,0.5*w),(0.25*v,0.25*w),(0.0,w),(0.0,0.5*w)]

        for speed, turn in commands:
            if (abs(speed) > 0.015 or abs(turn) > 0.06) and self.command_clear(pose, points, speed, turn, mask):
                self.path = self.path[index:]
                self.move_ttbot(speed,turn)
                return True

        # Try modest steering changes before giving up on the waypoint.
        if abs(alpha) < 0.85:
            for turn in (0.5,-0.5,1.0,-1.0):
                speed = direction*min(speed_limit,0.30,self.kp_linear*rho)
                if self.command_clear(pose,points,speed,turn,mask):
                    self.move_ttbot(speed,turn)
                    return True

        return False

    def avoid_waiting_collision(self, pose, points, mask):
        # If stopping is safe, let the normal wait/replan logic handle it.
        if self.command_clear(pose,points,0.0,0.0,mask):
            return False

        # If an obstacle is approaching, look for a clear escape trajectory.
        full_scan = abs(self.scan.angle_increment)*(len(self.scan.ranges)-1) > 5.5
        start = self.world_to_grid(*pose[:2])
        limit = self.maxLinearVel if self.is_safe(start,self.open_space) else self.narrowSpeed
        speed = min(limit,0.45)
        directions = [-1,1] if full_scan else [1]
        for limit in (speed,min(speed,self.recoverySpeed),0.10):
            for direction in directions:
                for turn in (0.0,0.6,-0.6):
                    v = direction*limit
                    if self.recovery_clear(pose,points,v,turn):
                        self.move_ttbot(v,turn)
                        self.status('Avoiding predicted collision')
                        return True
        return False

    def recovery_clear(self, pose, points, v, w):
        start = self.world_to_grid(*pose[:2])
        # Ignore dynamic inflation during escape, but retain wall clearance
        # and never enter a cell containing a recent obstacle return.
        mask = self.planning_mask(start,True,static_only=True) & ~self.dynamic
        if not self.is_safe(start,mask):
            return False
        if v:
            t = self.predictionTime
            a = w*t
            dx = v*t if abs(w) < 1e-6 else v*math.sin(a)/w
            dy = 0.0 if abs(w) < 1e-6 else v*(1-math.cos(a))/w
            c,s = math.cos(pose[2]),math.sin(pose[2])
            end = self.world_to_grid(pose[0]+c*dx-s*dy,pose[1]+s*dx+c*dy)
            if not self.is_safe(end,mask):
                return False
            if self.dynamic_distance[start] < self.dynamicClearance:
                if self.dynamic_distance[end] <= self.dynamic_distance[start]:
                    return False
        return self.command_clear(pose,points,v,w,mask,escape=True)

    def recover(self, pose, points):
        now = self.now()

        if self.recovery_count >= 3 or now-self.last_recovery < 2.0:
            return

        # Attempt a short translation or rotation
        full_scan = abs(self.scan.angle_increment)*(len(self.scan.ranges)-1) > 5.5

        commands = [(-self.recoverySpeed,0.0),(self.recoverySpeed,0.0),(-0.10,0.0),(0.10,0.0)] if full_scan else [(self.recoverySpeed,0.0),(0.10,0.0)]
        commands += [(0.0,0.40),(0.0,-0.40)]

        for v,w in commands:
            if self.recovery_clear(pose, points, v,w):
                self.recovery_cmd = (v,w)
                self.recovery_until = now+0.8
                self.last_recovery = now
                self.recovery_count += 1

                self.status('Recovery maneuver')
                self.move_ttbot(v,w)
                return

    def move_ttbot(self, v, w):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.publisher.publish(cmd)

    def publish_path(self, pose=None):
        # Publish the A* path for RViz
        msg = Path()
        msg.header.frame_id = getattr(self,'frame','map')
        msg.header.stamp = self.get_clock().now().to_msg()

        points = [pose[:2]]+self.path if pose is not None and self.path else self.path

        for x,y in points:
            p = PoseStamped()
            p.header = msg.header
            p.pose.position.x, p.pose.position.y = float(x),float(y)
            p.pose.orientation.w = 1.0
            msg.poses.append(p)

        self.path_pub.publish(msg)

    def publish_debug(self):
        # Show unmapped obstacles and their inflated regions in RViz
        markers = MarkerArray()

        regions = [
            ('detected_obstacles', self.dynamic, (1.0,0.5,0.0,1.0)),
            ('inflated_obstacles', self.free & (self.dynamic_distance < self.dynamicClearance), (1.0,0.1,0.1,0.30))
        ]

        for name, cells, color in regions:
            m = Marker()
            m.header.frame_id = self.frame
            m.header.stamp = self.get_clock().now().to_msg()

            m.ns, m.id, m.type = name, 0, Marker.POINTS
            m.action = Marker.ADD if np.any(cells) else Marker.DELETE
            m.pose.orientation.w = 1.0
            m.pose.position.z = 0.04 if name == 'inflated_obstacles' else 0.07
            m.scale.x = m.scale.y = self.res

            m.color.r, m.color.g, m.color.b, m.color.a = color

            m.points = [Point(x=float(x),y=float(y),z=0.0) for x,y in (self.grid_to_world(*cell) for cell in np.argwhere(cells))]

            markers.markers.append(m)

        self.debug_pub.publish(markers)

    def timer_cb(self):
        now = self.now()

        # Wait for map, localization and LiDAR data
        if self.map is None or self.scan is None or now-self.scan_time > 0.5:
            self.move_ttbot(0.0,0.0)
            return

        pose = self.get_robot_pose()
        world_points = self.scan_points(self.frame)
        odom_points = self.scan_points('odom')
        if pose is None or world_points is None or odom_points is None:
            self.move_ttbot(0.0,0.0)
            return

        stamp = Time.from_msg(self.scan.header.stamp).nanoseconds*1e-9
        fresh_scan = stamp != self.track_stamp
        if fresh_scan:
            self.update_tracks(world_points,odom_points,stamp)
        points = self.prepare_prediction(odom_points,stamp)
        if points is None:
            self.move_ttbot(0.0,0.0)
            return

        # Update occupancy at the controller rate; track only new scans.
        self.update_dynamic_obstacles(world_points,fresh_scan)

        if self.goal is None:
            self.move_ttbot(0.0,0.0)
            return

        start = self.world_to_grid(*pose[:2])
        mask = self.planning_mask(start,self.narrow,static_only=True)

        # Continue recovery while the movement remains safe
        if not self.path and now < self.recovery_until:
            if self.recovery_clear(pose,points,*self.recovery_cmd):
                self.move_ttbot(*self.recovery_cmd)

            else:
                self.recovery_until = 0.0
                self.move_ttbot(0.0,0.0)

            return

        # Stop at the goal and align to the requested heading
        if math.dist(pose[:2],self.goal) < self.goalTolerance:
            error = self.wrap(self.goal_yaw-pose[2])

            if abs(error) < self.angleTolerance:
                if self.avoid_waiting_collision(pose,points,mask):
                    return
                self.move_ttbot(0.0,0.0)
                self.goal, self.path = None, []
                self.publish_path()
                self.status('Goal reached')

            else:
                w = float(np.clip(self.kp_angular*error,-0.6,0.6))
                safe = self.command_clear(pose,points,0.0,w,mask)

                if not safe and self.avoid_waiting_collision(pose,points,mask):
                    return
                self.move_ttbot(0.0,w if safe else 0.0)

                if not safe:
                    self.status('Goal heading blocked')

            return

        # Keep the global path unless the static route is invalid
        if self.path and (not self.is_safe(start,mask) or any(not self.is_safe(self.world_to_grid(*p),mask) for p in self.path)):
            self.status('Static path blocked; replanning')
            self.path = []
            self.publish_path()

        # Generate a new path to the assigned goal
        if not self.path:
            if self.avoid_waiting_collision(pose,points,mask):
                return
            self.move_ttbot(0.0,0.0)

            if now-self.last_plan < 0.5:
                return

            self.last_plan = now
            self.path = self.path_planner(pose)
            self.publish_path(pose)

            if not self.path:
                goal = self.world_to_grid(*self.goal)
                narrow_mask = self.planning_mask(start, True)

                # Determine why the planner failed
                if not self.is_safe(start, self.free):
                    self.status('No path: robot is outside known free space')

                elif not self.is_safe(start, narrow_mask):
                    self.status(f'No path: start blocked (static {self.static_distance[start]:.2f} m, dynamic {self.dynamic_distance[start]:.2f} m)')

                elif not self.is_safe(goal, self.free):
                    self.status('No path: goal is outside known free space')

                elif not self.is_safe(goal, narrow_mask):
                    self.status(f'No path: goal blocked (static {self.static_distance[goal]:.2f} m, dynamic {self.dynamic_distance[goal]:.2f} m)')

                else:
                    self.status('No path: no route found between start and goal')

                if not self.is_safe(start,narrow_mask):
                    self.recover(pose,points)

                return

            if self.progress_pose is None:
                self.progress_pose, self.last_progress = pose[:2],now
            self.blocked_since = None
            self.status('A* path generated')
            return

        # Check whether the robot is making progress
        if math.dist(pose[:2],self.progress_pose) > 0.10:
            self.progress_pose, self.last_progress = pose[:2],now
            self.recovery_count = 0

        # Wait briefly for a moving obstacle rather than discarding every path.
        if now-self.last_progress <= 8.0 and self.path_follower(pose,points,mask):
            self.blocked_since = None
            return
        else:
            if self.avoid_waiting_collision(pose,points,mask):
                self.blocked_since = None
                return
            self.move_ttbot(0.0,0.0)
            if self.blocked_since is None:
                self.blocked_since = now
                self.status('Waiting for a safe gap')
            if now-self.blocked_since < self.replanDelay and now-self.last_progress <= 8.0:
                return

        self.move_ttbot(0.0,0.0)
        self.path = []
        self.publish_path()
        self.blocked_since = None
        if now-self.last_progress > 8.0:
            self.status('Motion blocked; recovering and replanning')
            self.recover(pose,points)
            self.progress_pose, self.last_progress = pose[:2],now
        else:
            self.status('Gap still blocked; replanning')


def main(args=None):
    rclpy.init(args=args)
    node = Task2()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.move_ttbot(0.0,0.0)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()