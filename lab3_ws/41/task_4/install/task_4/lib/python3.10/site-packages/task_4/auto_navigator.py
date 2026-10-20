import sys
import os
import numpy as np

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Pose, Twist
from std_msgs.msg import Float32

from copy import copy

from PIL import Image, ImageOps
import yaml
import pandas as pd


class Map():
    def __init__(self, map_name):
        self.map_im, self.map_df, self.limits = self.__open_map(map_name)
        self.image_array = self.__get_obstacle_map(self.map_im, self.map_df)

    def __open_map(self, map_name):
        f = open(map_name + '.yaml', 'r')
        map_df = pd.json_normalize(yaml.safe_load(f))

        map_name = map_df.image[0]
        im = Image.open(map_name)

        original_width = im.size[0]

        size = 200, 200
        im.thumbnail(size)
        scale = original_width / im.size[0]
        map_df['resolution'] = map_df['resolution'] * scale
        im = ImageOps.grayscale(im)

        xmin = map_df.origin[0][0]
        xmax = map_df.origin[0][0] + im.size[0] * map_df.resolution[0]

        ymin = map_df.origin[0][1]
        ymax = map_df.origin[0][1] + im.size[1] * map_df.resolution[0]

        return im, map_df, [xmin, xmax, ymin, ymax]

    def __get_obstacle_map(self, map_im, map_df):
        img_array = np.reshape(
            list(self.map_im.getdata()),
            (self.map_im.size[1], self.map_im.size[0])
        )

        up_thresh = self.map_df.occupied_thresh[0] * 255
        low_thresh = self.map_df.free_thresh[0] * 255

        for j in range(self.map_im.size[0]):
            for i in range(self.map_im.size[1]):

                if img_array[i, j] > up_thresh:
                    img_array[i, j] = 255
                else:
                    img_array[i, j] = 0

        return img_array


class Queue():
    def __init__(self, init_queue=[]):
        self.queue = copy(init_queue)
        self.start = 0
        self.end = len(self.queue) - 1

    def __len__(self):
        return len(self.queue)

    def sort(self, key=str.lower):
        self.queue = sorted(self.queue, key=key)

    def push(self, data):
        self.queue.append(data)
        self.end += 1

    def pop(self):
        p = self.queue.pop(self.start)
        self.end = len(self.queue) - 1
        return p


class GraphNode():
    def __init__(self, name):
        self.name = name
        self.children = []
        self.weight = []

    def add_children(self, node, w=None):
        if w is None:
            w = [1] * len(node)

        self.children.extend(node)
        self.weight.extend(w)


class Tree():
    def __init__(self, name):
        self.name = name
        self.root = 0
        self.end = 0
        self.g = {}

    def add_node(self, node, start=False, end=False):
        self.g[node.name] = node

        if start:
            self.root = node.name
        elif end:
            self.end = node.name

class MapProcessor():
    def __init__(self, name):
        self.map = Map(name)
        self.inf_map_img_array = np.zeros(self.map.image_array.shape)
        self.map_graph = Tree(name)

    def __modify_map_pixel(self, map_array, i, j, value, absolute):
        if ((i >= 0) and
            (i < map_array.shape[0]) and
            (j >= 0) and
            (j < map_array.shape[1])):

            if absolute:
                map_array[i][j] = value
            else:
                map_array[i][j] += value

    def __inflate_obstacle(self, kernel, map_array, i, j, absolute):
        dx = int(kernel.shape[0] // 2)
        dy = int(kernel.shape[1] // 2)

        if (dx == 0) and (dy == 0):
            self.__modify_map_pixel(
                map_array,
                i,
                j,
                kernel[0][0],
                absolute
            )
        else:
            for k in range(i - dx, i + dx):
                for l in range(j - dy, j + dy):
                    self.__modify_map_pixel(
                        map_array,
                        k,
                        l,
                        kernel[k - i + dx][l - j + dy],
                        absolute
                    )

    def inflate_map(self, kernel, absolute=True):
        self.inf_map_img_array = np.zeros(self.map.image_array.shape)

        for i in range(self.map.image_array.shape[0]):
            for j in range(self.map.image_array.shape[1]):

                if self.map.image_array[i][j] == 0:
                    self.__inflate_obstacle(
                        kernel,
                        self.inf_map_img_array,
                        i,
                        j,
                        absolute
                    )

        r = np.max(self.inf_map_img_array) - np.min(self.inf_map_img_array)

        if r == 0:
            r = 1

        self.inf_map_img_array = (
            self.inf_map_img_array -
            np.min(self.inf_map_img_array)
        ) / r

    def get_graph_from_map(self):
        for i in range(self.map.image_array.shape[0]):
            for j in range(self.map.image_array.shape[1]):

                if self.inf_map_img_array[i][j] == 0:
                    node = GraphNode('%d,%d' % (i, j))
                    self.map_graph.add_node(node)

        for i in range(self.map.image_array.shape[0]):
            for j in range(self.map.image_array.shape[1]):

                if self.inf_map_img_array[i][j] == 0:

                    if i > 0:
                        if self.inf_map_img_array[i - 1][j] == 0:
                            child_up = self.map_graph.g[
                                '%d,%d' % (i - 1, j)
                            ]
                            self.map_graph.g[
                                '%d,%d' % (i, j)
                            ].add_children([child_up], [1])

                    if i < (self.map.image_array.shape[0] - 1):
                        if self.inf_map_img_array[i + 1][j] == 0:
                            child_dw = self.map_graph.g[
                                '%d,%d' % (i + 1, j)
                            ]
                            self.map_graph.g[
                                '%d,%d' % (i, j)
                            ].add_children([child_dw], [1])

                    if j > 0:
                        if self.inf_map_img_array[i][j - 1] == 0:
                            child_lf = self.map_graph.g[
                                '%d,%d' % (i, j - 1)
                            ]
                            self.map_graph.g[
                                '%d,%d' % (i, j)
                            ].add_children([child_lf], [1])

                    if j < (self.map.image_array.shape[1] - 1):
                        if self.inf_map_img_array[i][j + 1] == 0:
                            child_rg = self.map_graph.g[
                                '%d,%d' % (i, j + 1)
                            ]
                            self.map_graph.g[
                                '%d,%d' % (i, j)
                            ].add_children([child_rg], [1])

                    if (i > 0) and (j > 0):
                        if self.inf_map_img_array[i - 1][j - 1] == 0:
                            child_up_lf = self.map_graph.g[
                                '%d,%d' % (i - 1, j - 1)
                            ]
                            self.map_graph.g[
                                '%d,%d' % (i, j)
                            ].add_children(
                                [child_up_lf],
                                [np.sqrt(2)]
                            )

                    if (i > 0) and (
                        j < self.map.image_array.shape[1] - 1
                    ):
                        if self.inf_map_img_array[i - 1][j + 1] == 0:
                            child_up_rg = self.map_graph.g[
                                '%d,%d' % (i - 1, j + 1)
                            ]
                            self.map_graph.g[
                                '%d,%d' % (i, j)
                            ].add_children(
                                [child_up_rg],
                                [np.sqrt(2)]
                            )

                    if (
                        i < self.map.image_array.shape[0] - 1
                    ) and (j > 0):
                        if self.inf_map_img_array[i + 1][j - 1] == 0:
                            child_dw_lf = self.map_graph.g[
                                '%d,%d' % (i + 1, j - 1)
                            ]
                            self.map_graph.g[
                                '%d,%d' % (i, j)
                            ].add_children(
                                [child_dw_lf],
                                [np.sqrt(2)]
                            )

                    if (
                        i < self.map.image_array.shape[0] - 1
                    ) and (
                        j < self.map.image_array.shape[1] - 1
                    ):
                        if self.inf_map_img_array[i + 1][j + 1] == 0:
                            child_dw_rg = self.map_graph.g[
                                '%d,%d' % (i + 1, j + 1)
                            ]
                            self.map_graph.g[
                                '%d,%d' % (i, j)
                            ].add_children(
                                [child_dw_rg],
                                [np.sqrt(2)]
                            )

    def rect_kernel(self, size, value):
        m = np.ones(shape=(size, size))
        return m

class AStar():
    def __init__(self,in_tree):
        self.in_tree = in_tree
        self.q = Queue()
        self.dist = {name:np.inf for name,node in in_tree.g.items()}
        self.h = {name:0 for name,node in in_tree.g.items()}

        for name,node in in_tree.g.items():
            start = tuple(map(int, name.split(',')))
            end = tuple(map(int, self.in_tree.end.split(',')))
            self.h[name] = np.sqrt((end[0]-start[0])**2 + (end[1]-start[1])**2)

        self.via = {name:0 for name,node in in_tree.g.items()}
        for __,node in in_tree.g.items():
            self.q.push(node)

    def __get_f_score(self,node):
        return self.dist[node.name] + self.h[node.name]

    def solve(self, sn, en):
        self.dist[sn.name] = 0
        while len(self.q) > 0:
            self.q.sort(key=self.__get_f_score)
            u = self.q.pop()
            #print(u.name,self.q.queue)
            if u.name == en.name:
                break
            for i in range(len(u.children)):
                c = u.children[i]
                w = u.weight[i]
                new_dist = self.dist[u.name] + w
                if new_dist < self.dist[c.name]:
                    self.dist[c.name] = new_dist
                    self.via[c.name] = u.name

    def reconstruct_path(self,sn,en):
        start_key = sn.name
        end_key = en.name
        dist = self.dist[end_key]
        u = end_key
        path = [u]
        while u != start_key:
            u = self.via[u]
            path.append(u)
        path.reverse()
        return path,dist

class Navigation(Node):
    """! Navigation node class.
    This class should serve as a template to implement the path planning and
    path follower components to move the turtlebot from position A to B.
    """

    def world_to_grid(self, x, y):
        origin_x = self.map_processor.map.map_df.origin[0][0]
        origin_y = self.map_processor.map.map_df.origin[0][1]
        resolution = self.map_processor.map.map_df.resolution[0]

        height = self.map_processor.map.image_array.shape[0]

        col = int((x - origin_x) / resolution)
        row = height - 1 - int((y - origin_y) / resolution)

        return row, col

    def grid_to_world(self, row, col):
        origin_x = self.map_processor.map.map_df.origin[0][0]
        origin_y = self.map_processor.map.map_df.origin[0][1]
        resolution = self.map_processor.map.map_df.resolution[0]

        height = self.map_processor.map.image_array.shape[0]

        x = origin_x + col * resolution
        y = origin_y + (height - 1 - row) * resolution

        return x, y

    def __init__(self, node_name='Navigation'):
        """! Class constructor.
        @param  None.
        @return An instance of the Navigation class.
        """
        super().__init__(node_name)
        # Path planner/follower related variables
        self.path = Path()
        self.goal_pose = PoseStamped()
        self.ttbot_pose = PoseStamped()
        self.start_time = 0.0

        self.current_idx = 0
        self.pose_received = False
        self.new_goal = False

        # Set up map and graph for A*
        self.map_processor = MapProcessor('sync_classroom_map')
        kr = self.map_processor.rect_kernel(5, 1)
        self.map_processor.inflate_map(kr, True)
        self.map_processor.get_graph_from_map()


        # Subscribers
        self.create_subscription(PoseStamped, '/move_base_simple/goal', self.__goal_pose_cbk, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.__ttbot_pose_cbk, 10)

        # Publishers
        self.path_pub = self.create_publisher(Path, 'global_plan', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.calc_time_pub = self.create_publisher(Float32, 'astar_time',10) #DO NOT MODIFY

        # Node rate
        self.rate = self.create_rate(10)

    def __goal_pose_cbk(self, data):
        """! Callback to catch the goal pose.
        @param  data    PoseStamped object from RVIZ.
        @return None.
        """
        self.goal_pose = data
        self.get_logger().info(
            'goal_pose: {:.4f}, {:.4f}'.format(self.goal_pose.pose.position.x, self.goal_pose.pose.position.y))
        self.new_goal = True

    def __ttbot_pose_cbk(self, data):
        """! Callback to catch the position of the vehicle.
        @param  data    PoseWithCovarianceStamped object from amcl.
        @return None.
        """
        self.ttbot_pose.pose = data.pose.pose
        self.get_logger().info(
            'ttbot_pose: {:.4f}, {:.4f}'.format(self.ttbot_pose.pose.position.x, self.ttbot_pose.pose.position.y))
        self.pose_received = True

    def a_star_path_planner(self, start_pose, end_pose):
        """! A Start path planner.
        @param  start_pose    PoseStamped object containing the start of the path to be created.
        @param  end_pose      PoseStamped object containing the end of the path to be created.
        @return path          Path object containing the sequence of waypoints of the created path.
        """
        path = Path()
        path.header.frame_id = 'map'
        self.get_logger().info(
            'A* planner.\n> start: {},\n> end: {}'.format(start_pose.pose.position, end_pose.pose.position))    
        self.start_time = self.get_clock().now().nanoseconds*1e-9 #Do not edit this line (required for autograder)
        
        # Get start position in world coordinates
        start_x = start_pose.pose.position.x
        start_y = start_pose.pose.position.y

        # Get goal position in world coordinates
        goal_x = end_pose.pose.position.x
        goal_y = end_pose.pose.position.y

        # Convert world coordinates to grid coordinates
        start_row, start_col = self.world_to_grid(start_x, start_y)
        goal_row, goal_col = self.world_to_grid(goal_x, goal_y)

        # Convert grid coordinates to the string format used by the graph
        start_name = f"{start_row},{start_col}"
        goal_name = f"{goal_row},{goal_col}"

        self.get_logger().info(f"Start exists: {start_name in self.map_processor.map_graph.g}")
        self.get_logger().info(f"Goal exists: {goal_name in self.map_processor.map_graph.g}")

        if start_name not in self.map_processor.map_graph.g:
            self.get_logger().warn("Start position is not in the graph")
            return path

        if goal_name not in self.map_processor.map_graph.g:
            self.get_logger().warn("Goal position is not in the graph")
            return path

        # Set the start and goal nodes in the graph
        self.map_processor.map_graph.root = start_name
        self.map_processor.map_graph.end = goal_name

        # Create A* planner using the map graph
        astar = AStar(self.map_processor.map_graph)

        # Get the corresponding graph nodes
        start_node = self.map_processor.map_graph.g[start_name]
        goal_node = self.map_processor.map_graph.g[goal_name]

        # Run A*
        astar.solve(start_node, goal_node)

        # Reconstruct the resulting path
        grid_path, dist = astar.reconstruct_path(start_node, goal_node)

        for node_name in grid_path:
            row, col = map(int, node_name.split(','))

            x, y = self.grid_to_world(row, col)

            waypoint = PoseStamped()
            waypoint.header.frame_id = 'map'
            waypoint.pose.position.x = x
            waypoint.pose.position.y = y
            waypoint.pose.orientation.w = 1.0

            path.poses.append(waypoint)

        # Do not edit below (required for autograder)
        self.astarTime = Float32()
        self.astarTime.data = float(self.get_clock().now().nanoseconds*1e-9-self.start_time)
        self.calc_time_pub.publish(self.astarTime)
        
        return path

    def get_path_idx(self, path, vehicle_pose):
        """! Path follower.
        @param  path                  Path object containing the sequence of waypoints of the created path.
        @param  vehicle_pose     PoseStamped object containing the current vehicle position.
        @return idx                   Position in the path pointing to the next goal pose to follow.
        """
        idx = self.current_idx

        robot_x = vehicle_pose.pose.position.x
        robot_y = vehicle_pose.pose.position.y

        # Move forward through any waypoints that have already been reached
        while idx < len(path.poses) - 1:

            waypoint_x = path.poses[idx].pose.position.x
            waypoint_y = path.poses[idx].pose.position.y

            dist = np.sqrt(
                (waypoint_x - robot_x)**2 +
                (waypoint_y - robot_y)**2
            )

            # If we are close enough to this waypoint, move onto the next one. Otherwise, break and return the current index.
            if dist < 0.10:
                idx += 1
            else:
                break

        self.current_idx = idx

        return idx

    def path_follower(self, vehicle_pose, current_goal_pose):
        """! Path follower.
        @param  vehicle_pose           PoseStamped object containing the current vehicle pose.
        @param  current_goal_pose      PoseStamped object containing the current target from the created path. This is different from the global target.
        @return path                   Path object containing the sequence of waypoints of the created path.
        """
        speed = 0.0
        heading = 0.0

        # Get robot position
        robot_x = vehicle_pose.pose.position.x
        robot_y = vehicle_pose.pose.position.y

        # Get waypoint position
        goal_x = current_goal_pose.pose.position.x
        goal_y = current_goal_pose.pose.position.y

        # Calculate position differences
        dx = goal_x - robot_x
        dy = goal_y - robot_y

        # Calculate rho (distance to waypoint)
        rho = np.sqrt(dx**2 + dy**2)

        # Get current robot orientation (theta)
        q = vehicle_pose.pose.orientation
        theta = np.arctan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

        # Calculate alpha (heading error)
        alpha = np.arctan2(dy, dx) - theta

        # Normalize alpha between -pi and pi
        alpha = np.arctan2(np.sin(alpha), np.cos(alpha))

        # Proportional controller
        speed = 0.5 * rho
        heading = 1.5 * alpha

        # Turn toward the waypoint before moving forward
        if abs(alpha) > 0.5:
            speed = 0.0

        # Limit velocities
        speed = float(np.clip(speed, 0.0, 0.15))
        heading = float(np.clip(heading, -1.0, 1.0))

        return speed, heading

    def move_ttbot(self, speed, heading):
        """! Function to move turtlebot passing directly a heading angle and the speed.
        @param  speed     Desired speed.
        @param  heading   Desired yaw angle.
        @return path      object containing the sequence of waypoints of the created path.
        """
        cmd_vel = Twist()

        cmd_vel.linear.x = speed
        cmd_vel.angular.z = heading

        self.cmd_vel_pub.publish(cmd_vel)

    def run(self):
        """! Main loop of the node. You need to wait until a new pose is published, create a path and then
        drive the vehicle towards the final pose.
        @param none
        @return none
        """
        self.get_logger().info("Navigation loop started")
        
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

            # 1. Create a new path when a goal is received
            if self.new_goal and self.pose_received:
                self.path = self.a_star_path_planner(self.ttbot_pose, self.goal_pose)
                self.current_idx = 0
                self.new_goal = False
                self.path_pub.publish(self.path)

            # 2. Follow the path
            if len(self.path.poses) > 0 and self.pose_received:
                idx = self.get_path_idx(self.path, self.ttbot_pose)
                current_goal = self.path.poses[idx]

                # Stop when the final goal is reached
                final_goal = self.path.poses[-1]
                dx = final_goal.pose.position.x - self.ttbot_pose.pose.position.x
                dy = final_goal.pose.position.y - self.ttbot_pose.pose.position.y

                if np.sqrt(dx**2 + dy**2) < 0.10:
                    self.move_ttbot(0.0, 0.0)
                    self.path = Path()
                    continue

                speed, heading = self.path_follower(self.ttbot_pose, current_goal)
                self.move_ttbot(speed, heading)

            #self.rate.sleep()


def main(args=None):
    rclpy.init(args=args)
    nav = Navigation(node_name='Navigation')

    try:
        nav.run()
    except KeyboardInterrupt:
        pass
    finally:
        nav.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()