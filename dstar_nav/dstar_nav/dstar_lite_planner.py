
import math
import heapq
from collections import deque
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
import tf2_ros
from tf2_ros import TransformException

INF = float('inf')

_NEIGHBOR_OFFSETS = [
    (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
    (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
    (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)),
]

class DStarLite:

    def __init__(self, width, height):
        self.width = width
        self.height = height
        n = width * height
        self.terrain_cost = [1.0] * n
        self.g = [INF] * n
        self.rhs = [INF] * n
        self.in_queue = [False] * n
        self.node_key = [None] * n
        self.heap = []
        self.start = None
        self.goal = None
        self.km = 0.0

    def idx(self, x, y):
        return y * self.width + x

    def xy(self, i):
        return i % self.width, i // self.width

    def in_bounds(self, x, y):
        return 0 <= x < self.width and 0 <= y < self.height

    def neighbors(self, i):
        x, y = self.xy(i)
        for dx, dy, dist in _NEIGHBOR_OFFSETS:
            nx, ny = x + dx, y + dy
            if self.in_bounds(nx, ny):
                yield self.idx(nx, ny), dist

    def cost(self, u, v, dist):
        tv = self.terrain_cost[v]
        if tv == INF:
            return INF
        return dist * tv

    def _octile(self, a, b):
        ax, ay = self.xy(a)
        bx, by = self.xy(b)
        dx = abs(ax - bx)
        dy = abs(ay - by)
        return (dx + dy) + (math.sqrt(2) - 2.0) * min(dx, dy)

    def heuristic(self, i):
        return self._octile(self.start, i)

    def calculate_key(self, i):
        m = min(self.g[i], self.rhs[i])
        return (m + self.heuristic(i) + self.km, m)

    def push(self, i):
        key = self.calculate_key(i)
        self.node_key[i] = key
        self.in_queue[i] = True
        heapq.heappush(self.heap, (key[0], key[1], i))

    def top_key(self):
        while self.heap:
            k1, k2, i = self.heap[0]
            if self.in_queue[i] and self.node_key[i] == (k1, k2):
                return (k1, k2)
            heapq.heappop(self.heap)
        return (INF, INF)

    def pop(self):
        while self.heap:
            k1, k2, i = heapq.heappop(self.heap)
            if self.in_queue[i] and self.node_key[i] == (k1, k2):
                self.in_queue[i] = False
                return (k1, k2), i
        return None, None

    def update_vertex(self, i):
        if i != self.goal:
            best = INF
            for v, dist in self.neighbors(i):
                c = self.cost(i, v, dist)
                if c == INF:
                    continue
                cand = c + self.g[v]
                if cand < best:
                    best = cand
            self.rhs[i] = best
        if self.in_queue[i]:
            self.in_queue[i] = False
        if self.g[i] != self.rhs[i]:
            self.push(i)

    def compute_shortest_path(self, max_expansions=500000):
        expansions = 0
        while True:
            start_key = self.calculate_key(self.start)
            top = self.top_key()
            if not (top < start_key) and self.rhs[self.start] == self.g[self.start]:
                break
            if expansions >= max_expansions:
                break
            expansions += 1
            k_old, u = self.pop()
            if u is None:
                break
            k_new = self.calculate_key(u)
            if k_old < k_new:
                self.push(u)
                continue
            if self.g[u] > self.rhs[u]:
                self.g[u] = self.rhs[u]
                for v, _ in self.neighbors(u):
                    self.update_vertex(v)
            else:
                self.g[u] = INF
                self.update_vertex(u)
                for v, _ in self.neighbors(u):
                    self.update_vertex(v)
        return expansions

    def set_terrain_cost(self, i, new_cost):
        if self.terrain_cost[i] == new_cost:
            return
        self.terrain_cost[i] = new_cost
        self.update_vertex(i)
        for v, _ in self.neighbors(i):
            self.update_vertex(v)

    def move_start(self, new_start):
        if self.start is not None and new_start != self.start:
            self.km += self._octile(self.start, new_start)
        self.start = new_start

    def extract_path(self, max_len=2000):
        if self.start is None or self.g[self.start] == INF:
            return []
        # Hard cap at 2000 cells to prevent thread freezing
        max_len = 2000
        current = self.start
        path = [current]
        visited = {current}
        while current != self.goal:
            best_next, best_cost = None, INF
            for v, dist in self.neighbors(current):
                c = self.cost(current, v, dist)
                if c == INF:
                    continue
                cand = c + self.g[v]
                if cand < best_cost:
                    best_cost, best_next = cand, v
            if best_next is None or self.g[best_next] == INF or best_next in visited:
                return []
            path.append(best_next)
            visited.add(best_next)
            current = best_next
            if len(path) > max_len:
                return []
        return path

class DStarLitePlannerNode(Node):
    def __init__(self):
        super().__init__('dstar_lite_planner_node')

        self.declare_parameter('use_sim_time', True)
        self.declare_parameter('inflation_radius', 0.25)
        self.declare_parameter('treat_unknown_as_lethal', True)
        self.declare_parameter('replan_period', 0.5)
        self.declare_parameter('goal_tolerance', 0.15)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_footprint')

        self.inflation_radius_m = self.get_parameter('inflation_radius').value
        self.treat_unknown_as_lethal = self.get_parameter('treat_unknown_as_lethal').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.map_frame = self.get_parameter('map_frame').value
        self.robot_base_frame = self.get_parameter('robot_base_frame').value

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.map_msg = None
        self.map_dirty = False
        self.prev_terrain = None
        self.resolution = None
        self.origin = None
        self.width = None
        self.height = None

        self.planner = None
        self.goal_pose = None
        self.have_goal = False
        self.last_start_idx = None

        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.path_pub = self.create_publisher(Path, '/global_plan', 10)

        period = self.get_parameter('replan_period').value
        self.timer = self.create_timer(period, self.plan_step)
        self.get_logger().info("D* Lite Planner Initialized.")

    def goal_callback(self, msg):
        if msg.header.frame_id != self.map_frame:
            self.get_logger().error(f"Ignored goal: frame_id '{msg.header.frame_id}' does not match '{self.map_frame}'.")
            return
            
        self.goal_pose = msg.pose
        self.have_goal = True
        self.planner = None
        self.get_logger().info("New goal received; (re)initializing D* Lite.")

    def map_callback(self, msg):
        self.map_msg = msg
        self.map_dirty = True

    def get_robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.robot_base_frame, Time())
        except TransformException as ex:
            self.get_logger().warn(
                f"TF lookup {self.map_frame}->{self.robot_base_frame} failed: {ex}",
                throttle_duration_sec=2.0)
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return t.x, t.y, yaw

    def world_to_grid(self, x, y):
        gx = int((x - self.origin.position.x) / self.resolution)
        gy = int((y - self.origin.position.y) / self.resolution)
        return gx, gy

    def grid_to_world(self, x, y):
        wx = (x + 0.5) * self.resolution + self.origin.position.x
        wy = (y + 0.5) * self.resolution + self.origin.position.y
        return wx, wy

    def _raw_lethal_mask(self, msg):
        data = msg.data
        lethal = bytearray(len(data))
        for i, v in enumerate(data):
            if v > 50 or (self.treat_unknown_as_lethal and v == -1):
                lethal[i] = 1
        return lethal

    def _inflate(self, lethal_mask, width, height, inflation_cells):
        terrain = [1.0] * (width * height)
        dist = [-1] * (width * height)
        q = deque()
        for i, v in enumerate(lethal_mask):
            if v:
                terrain[i] = INF
                dist[i] = 0
                q.append(i)
        while q:
            i = q.popleft()
            d = dist[i]
            if d >= inflation_cells:
                continue
            x, y = i % width, i // width
            for dx, dy, _ in _NEIGHBOR_OFFSETS:
                nx, ny = x + dx, y + dy
                if 0 <= nx < width and 0 <= ny < height:
                    ni = ny * width + nx
                    if dist[ni] == -1:
                        dist[ni] = d + 1
                        terrain[ni] = INF
                        q.append(ni)
        return terrain

    def plan_step(self):
        if self.map_msg is None or not self.have_goal:
            return

        pose = self.get_robot_pose()
        if pose is None:
            return
        robot_x, robot_y, _ = pose

        dx = robot_x - self.goal_pose.position.x
        dy = robot_y - self.goal_pose.position.y
        if math.hypot(dx, dy) < self.goal_tolerance:
            self.get_logger().info("Goal reached.")
            self.have_goal = False
            self.planner = None
            return

        msg = self.map_msg
        width, height = msg.info.width, msg.info.height
        self.resolution = msg.info.resolution
        self.origin = msg.info.origin

        rebuild_costmap = self.map_dirty or self.planner is None
        self.map_dirty = False

        if self.planner is None or self.width != width or self.height != height:
            self.width, self.height = width, height
            inflation_cells = max(1, int(round(self.inflation_radius_m / self.resolution)))
            lethal = self._raw_lethal_mask(msg)
            terrain = self._inflate(lethal, width, height, inflation_cells)

            gx, gy = self.world_to_grid(self.goal_pose.position.x, self.goal_pose.position.y)
            sx, sy = self.world_to_grid(robot_x, robot_y)

            if not (0 <= gx < width and 0 <= gy < height) or not (0 <= sx < width and 0 <= sy < height):
                self.get_logger().error("Start or goal is outside the map boundaries.")
                self.have_goal = False
                return

            self.planner = DStarLite(width, height)
            self.planner.terrain_cost = terrain
            goal_i = self.planner.idx(gx, gy)
            start_i = self.planner.idx(sx, sy)

            if terrain[goal_i] == INF or terrain[start_i] == INF:
                self.get_logger().error(
                    "Start or goal falls inside an obstacle/inflation zone. "
                    "Move the robot or goal further from walls.")
                self.have_goal = False
                self.planner = None
                return

            self.planner.goal = goal_i
            self.planner.start = start_i
            self.last_start_idx = start_i
            self.planner.rhs[goal_i] = 0.0
            self.planner.push(goal_i)
            self.prev_terrain = terrain
            self.get_logger().info("D* Lite: full (re)initialization done.")
        else:
            sx, sy = self.world_to_grid(robot_x, robot_y)
            if not (0 <= sx < width and 0 <= sy < height):
                self.get_logger().warn("Robot pose is currently outside the map bounds.")
                return
            new_start = self.planner.idx(sx, sy)
            if new_start != self.last_start_idx:
                self.planner.move_start(new_start)
                self.last_start_idx = new_start

            if rebuild_costmap:
                inflation_cells = max(1, int(round(self.inflation_radius_m / self.resolution)))
                lethal = self._raw_lethal_mask(msg)
                new_terrain = self._inflate(lethal, width, height, inflation_cells)
                
                # Convert to numpy arrays for instant vectorized diffing
                new_terrain_np = np.array(new_terrain)
                prev_terrain_np = np.array(self.prev_terrain)
                
                # Find the exact indices where the map changed
                changed_indices = np.where(new_terrain_np != prev_terrain_np)[0]
                
                for i in changed_indices:
                    self.planner.set_terrain_cost(int(i), float(new_terrain_np[i]))
                    
                self.prev_terrain = new_terrain
                if len(changed_indices) > 0:
                    self.get_logger().info(f"Costmap delta detected: {len(changed_indices)} cells changed, replanning.")

            if self.planner.terrain_cost[self.planner.start] == INF:
                self.get_logger().error("Robot is currently inside a lethal/inflated cell; holding last plan.")
                return

        self.planner.compute_shortest_path()

        raw_path = self.planner.extract_path()
        if not raw_path:
            self.get_logger().warn("D* Lite: no path currently exists to the goal.")
            return

        ros_path = Path()
        ros_path.header.frame_id = self.map_frame
        ros_path.header.stamp = self.get_clock().now().to_msg()
        for i in raw_path:
            x, y = self.planner.xy(i)
            wx, wy = self.grid_to_world(x, y)
            p = PoseStamped()
            p.header.frame_id = self.map_frame
            p.pose.position.x = wx
            p.pose.position.y = wy
            p.pose.position.z = 0.0
            p.pose.orientation.w = 1.0
            ros_path.poses.append(p)
        self.path_pub.publish(ros_path)

def main(args=None):
    rclpy.init(args=args)
    node = DStarLitePlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
