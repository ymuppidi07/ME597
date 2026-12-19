#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener, TransformException
import numpy as np
import cv2
import math
import heapq
import time

class Task1(Node):
    def __init__(self):
        super().__init__('task1_node')

        # Controller and navigation parameters
        self.maxLinearVel = 0.50
        self.maxAngularVel = 1.2
        self.kp_linear = 1.5
        self.kp_angular = 2.0
        self.clearance = 0.26
        self.narrowClearance = 0.20
        self.narrowSpeed = 0.15
        self.narrow = False
        self.lookahead = 0.55
        self.narrowLookahead = 0.25
        self.openClearance = 0.35
        self.headingWeight = 0.30
        self.predictionTime = 0.80
        self.goalTolerance = 0.10

        self.map = None
        self.scan = None
        self.scan_time = 0.0
        self.path = []
        self.failed = []
        self.last_plan = -math.inf
        self.last_progress = 0.0
        self.progress_pose = None
        self.last_status = None
        self.debug_dirty = True
        self.last_plan_report = -math.inf
        self.last_motion_report = -math.inf
        self.recovery_until = 0.0
        self.last_recovery = -math.inf
        self.recovery_cmd = (0.0, 0.0)
        self.recovery_count = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.debug_pub = self.create_publisher(MarkerArray, '/task1_debug', map_qos)
        self.timer = self.create_timer(0.1, self.timer_cb)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def yaw(self, q):
        return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y**2 + q.z**2))

    def status(self, msg):
        if msg != self.last_status:
            self.get_logger().info(msg)
            self.last_status = msg

    def scan_callback(self, msg):
        self.scan = msg
        self.scan_time = self.now()

    def map_callback(self, msg):
        if msg.info.resolution <= 0 or not msg.info.width or not msg.info.height:
            return

        self.map = msg
        self.res = msg.info.resolution
        self.origin = msg.info.origin.position
        self.angle = self.yaw(msg.info.origin.orientation)
        grid = np.array(msg.data).reshape(msg.info.height, msg.info.width)
        self.free = (grid >= 0) & (grid <= 25)
        unknown = (grid == -1).astype(np.uint8)

        # Inflate obstacles and identify frontiers
        self.distance = cv2.distanceTransform((grid <= 25).astype(np.uint8), cv2.DIST_L2, 5)*self.res
        self.safe = self.free & (self.distance >= self.clearance)
        self.open_space = self.free & (self.distance >= self.openClearance)

        cross = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
        self.raw_frontiers = self.free & (cv2.dilate(unknown, cross) > 0)

        n = math.ceil(0.25/self.res)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2*n+1, 2*n+1))
        self.frontiers = self.free & (cv2.dilate(self.raw_frontiers.astype(np.uint8), kernel) > 0)
        self.debug_dirty = True

    def get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map.header.frame_id or 'map', 'base_footprint', Time())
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
        return 0 <= r < mask.shape[0] and 0 <= c < mask.shape[1] and mask[r, c]

    def planning_mask(self, start, narrow=False):
        # Reduce inflation locally if the robot is too close to a wall
        mask = self.free & (self.distance >= self.narrowClearance) if narrow else self.safe

        if self.is_safe(start, mask) or not self.is_safe(start, self.free):
            return mask

        mask = mask.copy()
        r, c = start
        n = math.ceil(0.45/self.res)
        r0, r1 = max(0, r-n), min(mask.shape[0], r+n+1)
        c0, c1 = max(0, c-n), min(mask.shape[1], c+n+1)

        rr, cc = np.ogrid[r0:r1, c0:c1]
        local = (rr-r)**2 + (cc-c)**2 <= n**2
        minimum = max(0.19, float(self.distance[start])-0.02)

        mask[r0:r1, c0:c1] |= local & self.free[r0:r1, c0:c1] & (self.distance[r0:r1, c0:c1] >= minimum)
        return mask

    def a_star(self, start, goal, mask, deadline):
        # f = g + h, using Euclidean distance for the heuristic
        queue = [(math.dist(start, goal), 0.0, start)]
        costs, parent = {start: 0.0}, {}
        moves = [(1,0), (-1,0), (0,1), (0,-1), (1,1), (1,-1), (-1,1), (-1,-1)]

        while queue and time.perf_counter() < deadline:
            _, cost, cell = heapq.heappop(queue)

            if cost > costs[cell]:
                continue

            if cell == goal:
                path = []
                while cell != start:
                    path.append(self.grid_to_world(*cell))
                    cell = parent[cell]
                return path[::-1]

            r, c = cell

            for dr, dc in moves:
                neighbor = (r+dr, c+dc)

                if not self.is_safe(neighbor, mask):
                    continue

                # Prevent diagonal paths from cutting corners
                if dr and dc and not (mask[r+dr, c] and mask[r, c+dc]):
                    continue

                # Increase the cost of traveling close to walls
                penalty = 1.0 + 2.0*max(0.0, (self.clearance-self.distance[neighbor])/self.clearance)
                new_cost = cost + math.hypot(dr, dc)*penalty

                if new_cost < costs.get(neighbor, math.inf):
                    costs[neighbor] = new_cost
                    parent[neighbor] = cell
                    heapq.heappush(queue, (new_cost+math.dist(neighbor, goal), new_cost, neighbor))

        return []

    def frontier_candidates(self, pose, mask):
        start = self.world_to_grid(*pose[:2])
        targets = np.zeros_like(mask)

        # Identify frontiers connected to the robot's current position
        if self.is_safe(start, mask):
            reachable = mask.astype(np.uint8)
            cv2.floodFill(reachable, None, (start[1], start[0]), 2, flags=4)
            targets = self.frontiers & (reachable == 2)

        # Only exclude recently attempted destinations
        self.failed = [(x,y,t) for x,y,t in self.failed if self.now() < t]
        n = math.ceil(0.22/self.res)

        for x, y, _ in self.failed:
            r, c = self.world_to_grid(x, y)
            r0, r1 = max(0,r-n), min(targets.shape[0],r+n+1)
            c0, c1 = max(0,c-n), min(targets.shape[1],c+n+1)

            if r0 < r1 and c0 < c1:
                targets[r0:r1, c0:c1] = False

        # Group neighboring frontier cells
        count, labels, stats, centers = cv2.connectedComponentsWithStats(targets.astype(np.uint8), connectivity=8)
        candidates = []

        for i in range(1, count):
            x, y, w, h, area = stats[i]
            cells = np.argwhere(labels[y:y+h, x:x+w] == i) + [y, x]
            distances = np.linalg.norm(cells-np.array(start), axis=1)*self.res
            cells = cells[distances >= 0.15]

            if not len(cells):
                continue

            # Pick a traversable cell near the cluster center
            center = centers[i][::-1]
            goal = tuple(cells[np.argmin(np.linalg.norm(cells-center, axis=1))])

            # Favor nearby, larger frontiers in the current driving direction
            gx, gy = self.grid_to_world(*goal)
            alpha = math.atan2(gy-pose[1], gx-pose[0])-pose[2]
            alpha = math.atan2(math.sin(alpha), math.cos(alpha))

            score = math.dist(start, goal)*self.res + self.headingWeight*abs(alpha) - min(1.0, 0.5*math.sqrt(area)*self.res)
            candidates.append((score, goal, i))

        return labels, sorted(candidates)

    def path_planner(self, pose):
        start = self.world_to_grid(*pose[:2])
        self.narrow = False

        # Try normal clearance first, then allow tighter passages
        for narrow in (False, True):
            mask = self.planning_mask(start, narrow)
            labels, candidates = self.frontier_candidates(pose, mask)
            self.narrow = narrow

            if not candidates:
                continue

            deadline = time.perf_counter() + 0.40

            for _, goal, _ in candidates:
                if time.perf_counter() >= deadline:
                    break

                path = self.a_star(start, goal, mask, deadline)

                if path:
                    return path

            # A timed-out search does not mean the goal is unreachable
            if time.perf_counter() >= deadline:
                self.status('A* planning time limit reached')
                return []

        if not self.is_safe(start, mask):
            self.status('Robot center is outside the planning mask')
        else:
            self.status('No eligible reachable frontier; waiting or recovering')

        return []

    def publish_debug(self, pose, mask):
        # Draw frontiers and planned path in RViz
        labels, candidates = self.frontier_candidates(pose, mask)
        markers = MarkerArray()

        clear = Marker()
        clear.header.frame_id = self.map.header.frame_id or 'map'
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        colors = [(0.2,0.9,1.0), (1.0,0.4,0.9), (0.4,1.0,0.3), (1.0,0.55,0.1), (0.5,0.5,1.0)]

        def marker(ns, kind, scale, color, z):
            m = Marker()
            m.header.frame_id = self.map.header.frame_id or 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns, m.id, m.type, m.action = ns, 0, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            m.pose.position.z = z
            m.scale.x = m.scale.y = m.scale.z = float(scale)
            m.color = ColorRGBA(r=float(color[0]), g=float(color[1]), b=float(color[2]), a=float(color[3]))
            markers.markers.append(m)
            return m

        # Display each frontier cluster in a different color
        clusters = marker('reachable_clusters', Marker.POINTS, self.res, (1,1,1,0.95), 0.075)

        for cell in np.argwhere(labels > 0):
            color = colors[(labels[tuple(cell)]-1) % len(colors)]
            x, y = self.grid_to_world(*cell)
            clusters.points.append(Point(x=float(x), y=float(y), z=0.0))
            clusters.colors.append(ColorRGBA(r=color[0], g=color[1], b=color[2], a=0.95))

        # Current path and selected destination
        if self.path:
            path = marker('planned_path', Marker.LINE_STRIP, 0.035, (0.1,0.8,1,1), 0.12)
            path.points = [Point(x=float(x), y=float(y), z=0.0) for x,y in [pose[:2]]+self.path]

            goal = marker('selected_goal', Marker.SPHERE_LIST, 0.20, (0.1,1,0.1,1), 0.16)
            goal.points = [Point(x=float(self.path[-1][0]), y=float(self.path[-1][1]), z=0.0)]

        self.debug_pub.publish(markers)
        self.debug_count = len(candidates)
        self.debug_dirty = False

    def line_clear(self, a, b, mask):
        # Check if a direct path between two points is safe
        n = max(1, math.ceil(math.dist(a,b)/(0.25*self.res)))
        previous = self.world_to_grid(*a)

        for i in range(n+1):
            cell = self.world_to_grid(a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n)

            if not self.is_safe(cell, mask):
                return False

            if not mask[previous[0], cell[1]] or not mask[cell[0], previous[1]]:
                return False

            previous = cell

        return True

    def scan_points(self):
        # Convert LiDAR measurements into the robot coordinate frame
        try:
            t = self.tf_buffer.lookup_transform('base_footprint', self.scan.header.frame_id, Time())
        except TransformException:
            return None

        ranges = np.array(self.scan.ranges)
        angles = self.scan.angle_min + np.arange(len(ranges))*self.scan.angle_increment
        valid = np.isfinite(ranges) & (ranges >= self.scan.range_min) & (ranges <= self.scan.range_max)

        if not np.any(valid) and not np.any(np.isposinf(ranges)):
            return None

        angles = angles[valid] + self.yaw(t.transform.rotation)
        p = t.transform.translation

        return p.x+ranges[valid]*np.cos(angles), p.y+ranges[valid]*np.sin(angles)

    def command_clear(self, points, v, w):
        # Check the robot footprint along the predicted motion
        px, py = points

        for t in np.linspace(0.05, self.predictionTime, 9):
            a = w*t
            dx = v*t if abs(w) < 1e-6 else v*math.sin(a)/w
            dy = 0.0 if abs(w) < 1e-6 else v*(1-math.cos(a))/w

            x = np.cos(a)*(px-dx) + np.sin(a)*(py-dy)
            y = -np.sin(a)*(px-dx) + np.cos(a)*(py-dy)

            if np.any((x > -0.23) & (x < 0.12) & (np.abs(y) < 0.18)):
                return False

        return True

    def path_follower(self, pose, points, mask):
        x, y, theta = pose
        index = None
        start = self.world_to_grid(x, y)
        lookahead = self.lookahead if self.is_safe(start, self.open_space) else self.narrowLookahead

        # Select a waypoint ahead of the robot
        for i, point in enumerate(self.path):
            rho = math.dist((x,y), point)

            if i > 0 and rho > lookahead:
                break

            if not self.line_clear((x,y), point, mask):
                break

            if rho > 0.045 or i == len(self.path)-1:
                index = i

        if index is None:
            self.status('Path follower: no clear waypoint')
            return False

        self.path = self.path[index:]
        gx, gy = self.path[0]

        # Calculate distance and heading error
        rho = math.hypot(gx-x, gy-y)
        alpha = math.atan2(gy-y, gx-x)-theta
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))

        # Slow down only if the current path segment is near a wall
        near_wall = not self.line_clear((x,y), (gx,gy), self.open_space)
        speed_limit = self.narrowSpeed if near_wall else self.maxLinearVel
        direction = 1.0
        full_scan = abs(self.scan.angle_increment)*(len(self.scan.ranges)-1) > 5.5

        # Reverse slowly instead of turning around in a narrow hallway
        if near_wall and full_scan and abs(alpha) > 2.1:
            direction = -1.0
            alpha = math.atan2(math.sin(alpha-math.pi), math.cos(alpha-math.pi))
            speed_limit = min(speed_limit, 0.10)

        # Proportional velocity controller
        v = direction*min(speed_limit, self.kp_linear*rho)*max(0.0, math.cos(alpha))**2
        w = np.clip(self.kp_angular*alpha, -self.maxAngularVel, self.maxAngularVel)

        if abs(alpha) > (0.55 if near_wall else 0.85):
            v = 0.0

        # Try slower turns as well as lower linear speeds
        commands = [(v,w), (0.5*v,w), (0.5*v,0.5*w), (0.5*v,0.25*w), (0.25*v,0.25*w), (0.0,0.5*w), (0.0,w)]

        for speed, turn in commands:
            if (abs(speed) > 0.015 or abs(turn) > 0.06) and self.command_clear(points, speed, turn):
                self.move_ttbot(speed, turn)
                return True

        self.status('Path follower: LiDAR rejected motion')

        if self.now()-self.last_motion_report > 2.0:
            px, py = points
            inside = (px > -0.23) & (px < 0.12) & (np.abs(py) < 0.18)
            self.get_logger().info(f'Points inside footprint: {np.count_nonzero(inside)}, v: {v:.2f}, w: {w:.2f}')
            self.last_motion_report = self.now()

        return False

    def recovery_clear(self, pose, points, v, w):
        # Check the map as well as LiDAR before moving along a wall
        if v != 0.0:
            end = (pose[0]+v*self.predictionTime*math.cos(pose[2]), pose[1]+v*self.predictionTime*math.sin(pose[2]))
            start, cell = self.world_to_grid(*pose[:2]), self.world_to_grid(*end)

            if not self.line_clear(pose[:2], end, self.free) or self.distance[cell] < self.distance[start]:
                return False

        return self.command_clear(points, v, w)

    def recover(self, pose, points):
        start = self.world_to_grid(*pose[:2])
        now = self.now()

        if self.recovery_count >= 3 or now-self.last_recovery < 2.0:
            self.move_ttbot(0.0, 0.0)
            return

        # Try a short translation near walls before rotating
        commands = []
        full_scan = abs(self.scan.angle_increment)*(len(self.scan.ranges)-1) > 5.5

        if self.is_safe(start, self.free) and self.distance[start] < 0.40:
            commands = [(-0.10,0.0), (0.10,0.0)] if full_scan else [(0.10,0.0)]

        if np.any(self.raw_frontiers):
            commands += [(0.0,0.40), (0.0,-0.40)]

        for v, w in commands:
            if self.recovery_clear(pose, points, v, w):
                self.recovery_cmd = (v, w)
                self.recovery_until = now + (self.predictionTime if v else 1.5)
                self.last_recovery = now
                self.recovery_count += 1
                self.status('Recovering near wall' if v else 'Recovery rotation')
                self.move_ttbot(v, w)
                return

        self.move_ttbot(0.0, 0.0)

    def move_ttbot(self, v, w):
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.publisher.publish(cmd)

    def reset_path(self, reached=False):
        # Temporarily exclude the previous destination
        if self.path:
            self.failed.append((*self.path[-1], self.now() + (8.0 if reached else 12.0)))

        self.path = []
        self.debug_dirty = True
        self.move_ttbot(0.0, 0.0)

    def timer_cb(self):
        now = self.now()

        # Wait for map and LiDAR data
        if self.map is None or self.scan is None or now-self.scan_time > 1.0:
            self.move_ttbot(0.0, 0.0)
            return

        pose, points = self.get_robot_pose(), self.scan_points()

        if pose is None or points is None:
            self.move_ttbot(0.0, 0.0)
            return

        # Continue recovery if necessary
        if not self.path and now < self.recovery_until:
            if self.recovery_clear(pose, points, *self.recovery_cmd):
                self.move_ttbot(*self.recovery_cmd)
            else:
                self.recovery_until = 0.0
                self.move_ttbot(0.0, 0.0)
            return

        start = self.world_to_grid(*pose[:2])
        mask = self.planning_mask(start, self.narrow)

        # Generate a new path if there is no current destination
        if not self.path:
            if now-self.last_plan < 1.0:
                self.recover(pose, points)
                return

            self.move_ttbot(0.0, 0.0)
            self.last_plan = now

            start_time = time.perf_counter()
            self.path = self.path_planner(pose)
            elapsed = time.perf_counter()-start_time

            mask = self.planning_mask(start, self.narrow)
            self.publish_debug(pose, mask)

            if self.path or now-self.last_plan_report > 4.0:
                clearance = float(self.distance[start]) if self.is_safe(start, self.free) else 0.0
                self.get_logger().info(f'Planning: {elapsed:.3f} s, wall clearance: {clearance:.2f} m, narrow: {self.narrow}, candidates: {self.debug_count}')
                self.last_plan_report = now

            if not self.path:
                self.recover(pose, points)
                return

            self.progress_pose, self.last_progress = pose[:2], now
            self.status(f'Exploring frontier at {self.path[-1]} (narrow: {self.narrow})')
            return

        # Update the RViz visualization when a new map is received
        if self.debug_dirty:
            self.publish_debug(pose, mask)

        # Check if the robot has reached its destination
        if math.dist(pose[:2], self.path[-1]) < self.goalTolerance:
            self.reset_path(reached=True)
            return

        # Check whether the robot is making progress
        if math.dist(pose[:2], self.progress_pose) > 0.10:
            self.progress_pose, self.last_progress = pose[:2], now
            self.recovery_count = 0

        # Select a different destination if the robot is stuck
        if now-self.last_progress > 9.0:
            self.status('Robot stuck; replanning')
            self.reset_path()
            self.recover(pose, points)

        elif not self.path_follower(pose, points, mask):
            self.reset_path()
            self.recover(pose, points)

def main(args=None):
    rclpy.init(args=args)
    task1 = Task1()

    try:
        rclpy.spin(task1)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            task1.move_ttbot(0.0, 0.0)

        task1.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
