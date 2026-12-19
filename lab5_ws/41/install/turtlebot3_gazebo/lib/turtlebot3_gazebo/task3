#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Image, CameraInfo
from geometry_msgs.msg import Twist, PoseStamped, Point
from nav_msgs.msg import OccupancyGrid, Path
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener, TransformException
import numpy as np
import cv2
import math
import heapq
import time


class Task3(Node):
    def __init__(self):
        super().__init__('task3_node')

        # Navigation parameters
        self.maxLinearVel = 0.50
        self.maxAngularVel = 1.5
        self.kp_linear, self.kp_angular = 1.5, 2.0
        self.clearance, self.narrowClearance = 0.26, 0.20
        self.dynamicClearance, self.narrowDynamicClearance = 0.30, 0.26
        self.wallTolerance, self.obstacleMemory = 0.18, 30.0
        self.narrowSpeed, self.openClearance = 0.30, 0.30
        self.lookahead, self.narrowLookahead = 0.75, 0.40
        self.preferredClearance = 0.40
        self.predictionTime, self.goalTolerance = 0.80, 0.10

        # Search and camera parameters
        self.ballRadius = 0.15
        self.cameraHeight = 0.117
        self.searchSpacing, self.searchRange = 1.2, 2.0
        self.coverageSpacing = 0.75
        self.spinSpeed = 1.0

        self.map = self.scan = self.image = self.camera = None
        self.scan_time = self.image_time = self.last_update = -math.inf
        self.last_plan = self.last_recovery = self.last_progress = -math.inf
        self.path, self.goal, self.goal_idx = [], None, None
        self.narrow = False
        self.progress_pose = None
        self.recovery_until, self.recovery_cmd = 0.0, (0.0,0.0)
        self.recovery_count = 0

        self.viewpoints, self.seen, self.visited, self.failed = [], set(), set(), {}
        self.spin_left, self.spin_yaw = 0.0, None
        self.spin_deadline = 0.0
        self.scanning = False
        self.started = False

        self.last_image = None
        self.last_vision = -math.inf
        self.samples = {c: [] for c in ('red','blue','green')}
        self.found = {}
        self.last_status = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.image_callback, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.camera_callback, qos_profile_sensor_data)

        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/global_plan', 10)
        self.debug_pub = self.create_publisher(MarkerArray, '/task3_debug', map_qos)
        self.ball_pub = {c: self.create_publisher(Point, '/'+c+'_pos', map_qos) for c in self.samples}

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
        if not msg.info.width or not msg.info.height or msg.info.resolution <= 0:
            return

        self.map, self.frame = msg, msg.header.frame_id or 'map'
        self.res, self.origin = msg.info.resolution, msg.info.origin.position
        self.angle = self.yaw(msg.info.origin.orientation)

        grid = np.array(msg.data).reshape(msg.info.height, msg.info.width)

        self.free = (grid >= 0) & (grid <= 25)
        self.static_distance = cv2.distanceTransform((grid <= 25).astype(np.uint8), cv2.DIST_L2, 5)*self.res

        self.observed = np.full(grid.shape, -np.inf)
        self.dynamic = np.zeros(grid.shape, dtype=bool)
        self.dynamic_distance = np.full(grid.shape, np.inf)
        self.distance = self.static_distance.copy()
        self.open_space = self.free & (self.distance >= self.openClearance)

        self.path, self.goal, self.goal_idx = [], None, None
        self.seen, self.visited, self.failed = set(), set(), {}
        self.last_update = -math.inf

        self.scanning = False
        self.started = False
        self.coverage_points = self.make_viewpoints(self.coverageSpacing)
        self.setup_search(self.searchSpacing)

    def scan_callback(self, msg):
        self.scan, self.scan_time = msg, self.now()

    def camera_callback(self, msg):
        self.camera = msg

    def image_callback(self, msg):
        # Keep a few images per second instead of processing every frame
        if self.now()-self.image_time >= 0.20:
            self.image, self.image_time = msg, self.now()

    def get_pose(self, frame='base_footprint', stamp=None):
        try:
            t = self.tf_buffer.lookup_transform(self.frame, frame, Time() if stamp is None else Time.from_msg(stamp))
            p = t.transform.translation
            return p.x, p.y, self.yaw(t.transform.rotation)

        except TransformException:
            return None

    def world_to_grid(self, x, y):
        dx, dy = x-self.origin.x, y-self.origin.y
        c, s = math.cos(self.angle), math.sin(self.angle)

        return math.floor((-s*dx+c*dy)/self.res), math.floor((c*dx+s*dy)/self.res)

    def grid_to_world(self, r, c):
        x, y = (c+0.5)*self.res, (r+0.5)*self.res
        co, si = math.cos(self.angle), math.sin(self.angle)

        return self.origin.x+co*x-si*y, self.origin.y+si*x+co*y

    def is_safe(self, cell, mask):
        r,c = cell
        return 0 <= r < mask.shape[0] and 0 <= c < mask.shape[1] and mask[r,c]

    def scan_points(self, frame):
        try:
            t = self.tf_buffer.lookup_transform(frame, self.scan.header.frame_id, Time.from_msg(self.scan.header.stamp))

        except TransformException:
            return None

        r = np.array(self.scan.ranges)
        a = self.scan.angle_min+np.arange(len(r))*self.scan.angle_increment

        valid = np.isfinite(r) & (r >= self.scan.range_min) & (r <= self.scan.range_max)

        if not np.any(valid) and not np.any(np.isposinf(r)):
            return None

        a = a[valid]+self.yaw(t.transform.rotation)
        p = t.transform.translation

        return p.x+r[valid]*np.cos(a), p.y+r[valid]*np.sin(a)

    def update_obstacles(self, points):
        now = self.now()

        # Remember newly detected LiDAR obstacles
        for x,y in zip(*points):
            cell = self.world_to_grid(x,y)

            if self.is_safe(cell,self.free) and self.static_distance[cell] > self.wallTolerance:
                self.observed[cell] = now

        self.dynamic = now-self.observed < self.obstacleMemory

        # Also keep confirmed balls in the obstacle map
        balls = np.zeros(self.free.shape, dtype=np.uint8)

        for x,y in self.found.values():
            r,c = self.world_to_grid(x,y)
            cv2.circle(balls, (c,r), math.ceil(self.ballRadius/self.res), 1, -1)

        self.dynamic |= balls.astype(bool)

        self.dynamic_distance = cv2.distanceTransform((~self.dynamic).astype(np.uint8),cv2.DIST_L2,5)*self.res
        self.distance = np.minimum(self.static_distance,self.dynamic_distance)
        self.open_space = self.free & (self.distance >= self.openClearance)

        self.last_update = now

    def planning_mask(self, start, narrow=False):
        clearance = self.narrowClearance if narrow else self.clearance
        dc = self.narrowDynamicClearance if narrow else self.dynamicClearance

        free = self.free & ~self.dynamic
        mask = free & (self.static_distance >= clearance) & (self.dynamic_distance >= dc)

        if self.is_safe(start,mask) or not self.is_safe(start,free):
            return mask

        # Allow local escape from inflated regions
        sm = max(0.19,min(clearance,float(self.static_distance[start])-0.02))
        dm = max(0.24,min(dc,float(self.dynamic_distance[start])-0.02))

        r,c = start
        rr,cc = np.ogrid[:mask.shape[0],:mask.shape[1]]
        local = (rr-r)**2+(cc-c)**2 <= (0.45/self.res)**2

        return mask | (local & free & (self.static_distance >= sm) & (self.dynamic_distance >= dm))

    def a_star(self, start, goal, mask):
        if not self.is_safe(start,mask) or not self.is_safe(goal,mask):
            return []

        queue = [(math.dist(start,goal),0.0,start)]
        costs, parent = {start:0.0}, {}

        moves = [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]
        deadline = time.perf_counter()+0.5

        while queue and time.perf_counter() < deadline:
            _,cost,cell = heapq.heappop(queue)

            if cost > costs[cell]:
                continue

            if cell == goal:
                path = [self.grid_to_world(*cell)]

                while cell != start:
                    cell = parent[cell]
                    path.append(self.grid_to_world(*cell))

                return path[::-1][1:] or path

            r,c = cell

            for dr,dc in moves:
                n = (r+dr,c+dc)

                if not self.is_safe(n,mask) or (dr and dc and not (mask[r+dr,c] and mask[r,c+dc])):
                    continue

                penalty = 1+2*max(0.0,(self.preferredClearance-self.distance[n])/self.preferredClearance)
                new_cost = cost+math.hypot(dr,dc)*penalty

                if new_cost < costs.get(n,math.inf):
                    costs[n],parent[n] = new_cost,cell
                    heapq.heappush(queue,(new_cost+math.dist(n,goal),new_cost,n))

        return []

    def line_clear(self,a,b,mask):
        n = max(1,math.ceil(math.dist(a,b)/(0.25*self.res)))
        previous = self.world_to_grid(*a)

        if not self.is_safe(previous,mask):
            return False

        for i in range(1,n+1):
            cell = self.world_to_grid(a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n)

            if not self.is_safe(cell,mask) or not mask[previous[0],cell[1]] or not mask[cell[0],previous[1]]:
                return False

            previous = cell

        return True

    def make_viewpoints(self, spacing):
        # Choose one open point in each section of the map
        step = max(1,round(spacing/self.res))
        points = []

        for r in range(0,self.free.shape[0],step):
            for c in range(0,self.free.shape[1],step):

                d = self.static_distance[r:r+step,c:c+step]
                free = self.free[r:r+step,c:c+step]

                score = np.where(free,d,-1)
                i,j = np.unravel_index(np.argmax(score),score.shape)

                if score[i,j] >= self.narrowClearance:
                    points.append(self.grid_to_world(r+i,c+j))

        return points

    def visible_points(self, position, free):
        # Search points that can be observed without a wall in the way
        visible = []
        for i,p in enumerate(self.coverage_points):
            if math.dist(position,p) <= self.searchRange and self.line_clear(position,p,free):
                visible.append(i)
        return visible

    def setup_search(self, spacing):
        self.viewpoints = self.make_viewpoints(spacing)
        self.seen, self.visited, self.failed = set(), set(), {}
        # Estimate the area visible from each viewpoint using the static map
        self.view_coverage = [self.visible_points(p,self.free) for p in self.viewpoints]
        self.get_logger().info(f'{len(self.viewpoints)} search points generated')

    def update_seen(self, camera_pose, half_fov):
        # Mark search points visible from the camera, not points behind walls
        x,y,theta = camera_pose
        free = self.free & ~self.dynamic

        for i,p in enumerate(self.coverage_points):

            if i in self.seen or math.dist((x,y),p) > self.searchRange:
                continue

            bearing = self.wrap(math.atan2(p[1]-y,p[0]-x)-theta)

            if abs(bearing) < half_fov and self.line_clear((x,y),p,free):
                self.seen.add(i)

    def plan_search(self, pose):
        start = self.world_to_grid(*pose[:2])
        now = self.now()

        # Favor viewpoints that reveal more unseen area with less travel
        gain = [sum(i not in self.seen for i in visible) for visible in self.view_coverage]
        distances = [math.dist(pose[:2],p) for p in self.viewpoints]
        order = sorted(range(len(self.viewpoints)),
                       key=lambda i: (-gain[i]/(1+distances[i]),distances[i]))

        masks = [self.planning_mask(start,n) for n in (False,True)]

        # Determine which parts of the map are reachable
        reachable = []

        for mask in masks:
            region = mask.astype(np.uint8)

            if self.is_safe(start,mask):
                cv2.floodFill(region,None,(start[1],start[0]),2,flags=4)

            reachable.append(region == 2)

        attempts = 0

        for i in order:

            if i in self.visited:
                continue

            cell = self.world_to_grid(*self.viewpoints[i])

            if not any(self.is_safe(cell,m) for m in reachable):
                continue

            if self.failed.get(i,-math.inf) > now:
                continue

            for narrow,mask in enumerate(masks):

                if not self.is_safe(cell,reachable[narrow]):
                    continue

                path = self.a_star(start,cell,mask)

                if path:
                    self.goal_idx,self.goal,self.path = i,self.viewpoints[i],path
                    self.narrow = bool(narrow)
                    self.progress_pose,self.last_progress = pose[:2],now

                    self.publish_path(pose)
                    self.status(f'Searching at {self.goal[0]:.2f}, {self.goal[1]:.2f}')

                    return True

            self.failed[i] = now+20.0
            attempts += 1

            if attempts >= 2:
                break

        return False

    def detect_balls(self):
        msg = self.image

        if msg is None or self.camera is None or self.now()-self.image_time > 0.8:
            return False

        stamp = (msg.header.stamp.sec,msg.header.stamp.nanosec)

        if stamp == self.last_image:
            return True

        pose = self.get_pose('camera_rgb_frame',msg.header.stamp)

        if pose is None:
            return self.now()-self.last_vision < 0.6

        if not self.camera.width or not self.camera.height or self.camera.k[0] <= 0 or self.camera.k[4] <= 0:
            return False

        if msg.encoding not in ('rgb8','bgr8') or msg.step < msg.width*3:
            self.status('Unsupported camera image encoding')
            return False

        # Resize the image and scale the camera calibration
        im = np.frombuffer(bytes(msg.data),dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)

        w,h = 640,max(1,round(msg.height*640/msg.width))
        im = cv2.resize(im,(w,h),interpolation=cv2.INTER_AREA)

        fx,fy = self.camera.k[0]*w/self.camera.width,self.camera.k[4]*h/self.camera.height
        cx,cy = self.camera.k[2]*w/self.camera.width,self.camera.k[5]*h/self.camera.height

        hsv = cv2.cvtColor(im,cv2.COLOR_RGB2HSV if msg.encoding == 'rgb8' else cv2.COLOR_BGR2HSV)

        self.last_image = stamp
        self.last_vision = self.now()

        self.update_seen(pose,math.atan(w/(2*fx))*0.85)

        # HSV thresholds for each color
        ranges = {
            'red': [(0,10),(170,179)],
            'blue': [(100,135)],
            'green': [(40,90)]
        }

        for color,limits in ranges.items():

            if color in self.found:
                continue

            mask = np.zeros((h,w),dtype=np.uint8)

            for lo,hi in limits:
                mask |= cv2.inRange(hsv,np.array([lo,100,45]),np.array([hi,255,255]))

            mask = cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))

            contours,_ = cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)

            for cnt in sorted(contours,key=cv2.contourArea,reverse=True):

                area,perim = cv2.contourArea(cnt),cv2.arcLength(cnt,True)

                # Filter small or non-circular objects
                if area < 120 or perim == 0 or 4*math.pi*area/perim**2 < 0.65:
                    continue

                u,v,bw,bh = cv2.boundingRect(cnt)

                # Ignore objects cut off by the image boundary
                if min(bw,bh)/max(bw,bh) < 0.72 or u < 2 or v < 2 or u+bw >= w-2 or v+bh >= h-2:
                    continue

                # Determine angular size using the left and right edges
                left = np.array([1.0,-(u-cx)/fx,-(v+bh/2-cy)/fy])
                right = np.array([1.0,-(u+bw-cx)/fx,-(v+bh/2-cy)/fy])

                left /= np.linalg.norm(left)
                right /= np.linalg.norm(right)

                alpha = 0.5*math.acos(float(np.clip(left@right,-1,1)))

                if alpha <= 0:
                    continue

                # Calculate distance to the center of the ball
                d = self.ballRadius/math.sin(alpha)

                if not 0.35 <= d <= 3.0:
                    continue

                ray = left+right
                ray /= np.linalg.norm(ray)

                # Reject colored objects far above the floor
                if not -0.05 <= self.cameraHeight+d*ray[2] <= 0.30:
                    continue

                # Transform the ball position into the map frame
                x,y,theta = pose

                bx = x+d*(ray[0]*math.cos(theta)-ray[1]*math.sin(theta))
                by = y+d*(ray[0]*math.sin(theta)+ray[1]*math.cos(theta))

                if not self.is_safe(self.world_to_grid(bx,by),self.free):
                    continue

                # Require three consistent observations
                samples = self.samples[color]

                if samples and math.dist((bx,by),np.median(samples,axis=0)) > 0.20:
                    samples.clear()

                samples.append((bx,by))

                if len(samples) >= 3:
                    self.found[color] = tuple(np.median(samples,axis=0))
                    self.get_logger().info(f'{color} ball found: {self.found[color]}')

                    self.publish_balls()
                    self.last_update = -math.inf

                break

        return True

    def publish_balls(self):
        markers = MarkerArray()

        colors = {
            'red': (1.,0.,0.),
            'blue': (0.,0.,1.),
            'green': (0.,1.,0.)
        }

        for i,(color,(x,y)) in enumerate(self.found.items()):

            # Publish the required ball coordinates
            self.ball_pub[color].publish(Point(x=float(x),y=float(y),z=0.0))

            # Display the estimated position in RViz
            m = Marker()
            m.header.frame_id,m.header.stamp = self.frame,self.get_clock().now().to_msg()
            m.ns,m.id,m.type,m.action = 'balls',i,Marker.SPHERE,Marker.ADD

            m.pose.position = Point(x=float(x),y=float(y),z=self.ballRadius)
            m.pose.orientation.w = 1.0

            m.scale.x = m.scale.y = m.scale.z = 2*self.ballRadius
            m.color.r,m.color.g,m.color.b = colors[color]
            m.color.a = 1.0

            markers.markers.append(m)

        self.debug_pub.publish(markers)

    def command_clear(self,pose,points,v,w,mask):
        px,py = points
        c,s = math.cos(pose[2]),math.sin(pose[2])

        balls = [(c*(bx-pose[0])+s*(by-pose[1]),-s*(bx-pose[0])+c*(by-pose[1])) for bx,by in self.found.values()]

        # Predict the robot footprint over the next 0.8 seconds
        for t in np.linspace(0.05,self.predictionTime,9):
            a = w*t

            dx = v*t if abs(w) < 1e-6 else v*math.sin(a)/w
            dy = 0.0 if abs(w) < 1e-6 else v*(1-math.cos(a))/w

            x = np.cos(a)*(px-dx)+np.sin(a)*(py-dy)
            y = -np.sin(a)*(px-dx)+np.cos(a)*(py-dy)

            if np.any((x > -0.23) & (x < 0.12) & (np.abs(y) < 0.18)):
                return False

            # Check the footprint against visually localized balls too
            for bx,by in balls:

                xx = math.cos(a)*(bx-dx)+math.sin(a)*(by-dy)
                yy = -math.sin(a)*(bx-dx)+math.cos(a)*(by-dy)

                if math.hypot(max(-0.23-xx,0.,xx-0.12),max(abs(yy)-0.18,0.)) < self.ballRadius:
                    return False

            if v and not self.is_safe(self.world_to_grid(pose[0]+c*dx-s*dy,pose[1]+s*dx+c*dy),mask):
                return False

        return True

    def path_follower(self,pose,points,mask):
        x,y,theta = pose

        lookahead = self.lookahead if self.is_safe(self.world_to_grid(x,y),self.open_space) else self.narrowLookahead

        index = None

        for i,p in enumerate(self.path):
            rho = math.dist((x,y),p)

            if (i > 0 and rho > lookahead) or not self.line_clear((x,y),p,mask):
                break

            if rho > 0.045 or i == len(self.path)-1:
                index = i

        if index is None:
            return False

        self.path = self.path[index:]

        gx,gy = self.path[0]

        rho = math.hypot(gx-x,gy-y)
        alpha = self.wrap(math.atan2(gy-y,gx-x)-theta)

        near = not self.line_clear((x,y),(gx,gy),self.open_space)
        limit = self.narrowSpeed if near else self.maxLinearVel

        direction = 1.0

        if near and abs(alpha) > 2.1 and self.full_scan():
            direction,alpha,limit = -1.0,self.wrap(alpha-math.pi),0.20

        # Proportional velocity controller
        v = direction*min(limit,self.kp_linear*rho)*max(0.0,math.cos(alpha))**2
        w = float(np.clip(self.kp_angular*alpha,-self.maxAngularVel,self.maxAngularVel))

        if abs(alpha) > (0.55 if near else 0.85):
            v = 0.0

        for speed,turn in [(v,w),(0.5*v,w),(0.5*v,0.5*w),(0.5*v,0.25*w),(0.25*v,0.25*w),(0.,0.5*w),(0.,w)]:

            if (abs(speed)>0.015 or abs(turn)>0.06) and self.command_clear(pose,points,speed,turn,mask):
                self.move_ttbot(speed,turn)
                return True

        return False

    def full_scan(self):
        return abs(self.scan.angle_increment)*(len(self.scan.ranges)-1)>5.5

    def recovery_clear(self,pose,points,v,w):
        free = self.free & ~self.dynamic

        if v:
            end = (pose[0]+v*self.predictionTime*math.cos(pose[2]),pose[1]+v*self.predictionTime*math.sin(pose[2]))

            start,cell = self.world_to_grid(*pose[:2]),self.world_to_grid(*end)

            if not self.line_clear(pose[:2],end,free) or self.distance[cell] < self.distance[start]:
                return False

        return self.command_clear(pose,points,v,w,free)

    def recover(self,pose,points):
        now = self.now()

        if self.recovery_count >= 3 or now-self.last_recovery < 2.0:
            return

        commands = [(-0.10,0.),(0.10,0.)] if self.full_scan() else [(0.10,0.)]

        for v,w in commands+[(0.,0.4),(0.,-0.4)]:

            if self.recovery_clear(pose,points,v,w):

                self.recovery_cmd,self.recovery_until = (v,w),now+0.8
                self.last_recovery = now
                self.recovery_count += 1

                self.move_ttbot(v,w)
                return

    def move_ttbot(self,v,w):
        cmd = Twist()
        cmd.linear.x,cmd.angular.z = float(v),float(w)
        self.publisher.publish(cmd)

    def publish_path(self,pose=None):
        msg = Path()
        msg.header.frame_id,msg.header.stamp = self.frame,self.get_clock().now().to_msg()

        points = [pose[:2]]+self.path if pose is not None and self.path else self.path

        for x,y in points:

            p = PoseStamped()
            p.header = msg.header

            p.pose.position.x,p.pose.position.y = float(x),float(y)
            p.pose.orientation.w = 1.0

            msg.poses.append(p)

        self.path_pub.publish(msg)

    def start_scan(self,pose):
        # Inspect all directions at each search point
        self.scanning = True
        self.spin_left,self.spin_yaw = 2*math.pi,pose[2]
        self.spin_deadline = self.now()+14.0
        self.move_ttbot(0.,0.)

    def scan_surroundings(self,pose,points,mask):
        self.spin_left -= max(0.,self.wrap(pose[2]-self.spin_yaw))
        self.spin_yaw = pose[2]

        if self.spin_left <= 0:
            self.scanning = False
            self.clear_goal()
        elif self.now() >= self.spin_deadline or not self.command_clear(pose,points,0.,self.spinSpeed,mask):
            # Retry an incomplete scan later rather than marking it visited
            self.scanning = False
            self.clear_goal(failed=True)
        else:
            self.move_ttbot(0.,self.spinSpeed)

    def clear_goal(self,failed=False):
        if self.goal_idx is not None:

            if failed:
                self.failed[self.goal_idx] = self.now()+20.0

            else:
                self.visited.add(self.goal_idx)

        self.goal,self.goal_idx,self.path = None,None,[]

        self.publish_path()
        self.move_ttbot(0.,0.)

    def timer_cb(self):
        now = self.now()

        # Stop once all three balls have been localized
        if len(self.found) == 3:
            self.move_ttbot(0.,0.)
            self.status('All three balls found')
            return

        # Wait for map, LiDAR and localization
        if self.map is None or self.scan is None or now-self.scan_time > 0.5:
            self.move_ttbot(0.,0.)
            return

        pose,points = self.get_pose(),self.scan_points('base_footprint')

        if pose is None or points is None:
            self.move_ttbot(0.,0.)
            self.status('Waiting for localization and LiDAR')
            return

        # Update the obstacle map
        if now-self.last_update >= 0.25:
            world_points = self.scan_points(self.frame)

            if world_points is None:
                self.move_ttbot(0.,0.)
                return

            self.update_obstacles(world_points)

        # Look for balls while navigating
        if not self.detect_balls():
            self.move_ttbot(0.,0.)
            self.status('Waiting for camera data or transform')
            return

        if len(self.found) == 3:
            self.move_ttbot(0.,0.)
            return

        start = self.world_to_grid(*pose[:2])
        mask = self.planning_mask(start,self.narrow)

        # Inspect the surroundings at the starting position
        if not self.started:
            self.started = True
            self.start_scan(pose)

        # Inspect the surroundings while checking for collisions
        if self.scanning:
            self.scan_surroundings(pose,points,mask)
            return

        # Continue a recovery maneuver
        if now < self.recovery_until:

            if self.recovery_clear(pose,points,*self.recovery_cmd):
                self.move_ttbot(*self.recovery_cmd)

            else:
                self.recovery_until = 0.
                self.move_ttbot(0.,0.)

            return

        # Scan the surroundings when a search destination is reached
        if self.goal is not None and math.dist(pose[:2],self.goal) < self.goalTolerance:
            self.path = []
            self.publish_path()
            self.start_scan(pose)
            return

        # Replan if an obstacle blocks the current path
        if self.path and (not self.is_safe(start,mask) or any(not self.is_safe(self.world_to_grid(*p),mask) for p in self.path)):
            self.path = []
            self.status('Path blocked; replanning')

        # Generate a path or select a new search destination
        if not self.path:

            self.move_ttbot(0.,0.)

            if now-self.last_plan < 0.5:
                return

            self.last_plan = now

            if self.goal is not None:

                for narrow in (False,True):

                    self.path = self.a_star(start,self.world_to_grid(*self.goal),self.planning_mask(start,narrow))

                    if self.path:
                        self.narrow = narrow
                        self.progress_pose,self.last_progress = pose[:2],now

                        self.publish_path(pose)

                        return

                self.clear_goal(failed=True)

            if not self.plan_search(pose):
                if self.viewpoints and len(self.visited) == len(self.viewpoints):
                    self.status('Search complete; some balls not found')
                else:
                    self.status('No reachable search point; waiting or recovering')
                    if not self.is_safe(start,self.planning_mask(start,True)):
                        self.recover(pose,points)

            return

        # Check whether the robot is making progress
        if math.dist(pose[:2],self.progress_pose)>0.10:
            self.progress_pose,self.last_progress = pose[:2],now
            self.recovery_count = 0

        # Recover if motion is blocked
        if now-self.last_progress > 8.0 or not self.path_follower(pose,points,mask):

            self.clear_goal(failed=True)
            self.status('Motion blocked; recovering')
            self.recover(pose,points)


def main(args=None):
    rclpy.init(args=args)
    node = Task3()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.move_ttbot(0.,0.)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()