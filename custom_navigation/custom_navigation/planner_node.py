import heapq, math, rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped

class IAStarPlannerNode(Node):
    def __init__(self):
        super().__init__('ia_star_planner')
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)
        self.path_pub = self.create_publisher(Path, '/planned_path', 10)

        self.res = 0.10
        self.ox, self.oy = -5.0, -4.0
        self.W, self.H = 100, 80
        self.spawn_x, self.spawn_y = -2.0, -0.5
        self.robot_xy = (self.spawn_x, self.spawn_y)
        self.blocked = self._build_house_obstacles(margin=0.40)
        self.get_logger().info(f'IAStarPlannerNode ready ({len(self.blocked)} inflated obstacle cells)!')

    def _build_house_obstacles(self, margin=0.40):
        boxes = [
            (-4.0, -4.0, 2.0, 0.15), (1.5, -4.0, 7.0, 0.15), (0.0, 4.0, 10.0, 0.15),
            (-5.0, 0.0, 0.15, 8.0), (5.0, 0.0, 0.15, 8.0),
            (0.0, -3.2, 0.15, 1.6), (0.0, 3.2, 0.15, 1.6),
            (1.5, 0.0, 1.5, 0.15), (4.2, 0.0, 1.6, 0.15),
            (-3.6, 2.9, 1.8, 0.8), (-3.6, 1.6, 1.0, 0.5), (-4.8, 0.0, 0.35, 1.4),
            (-1.5, 3.7, 1.0, 0.35), (-2.5, -2.6, 1.4, 0.8),
            (-3.2, -2.6, 0.4, 0.4), (-1.8, -2.6, 0.4, 0.4),
            (3.0, 3.6, 2.6, 0.6), (4.6, 2.2, 0.7, 0.7), (2.5, 1.8, 1.0, 0.7),
            (3.8, -2.6, 2.0, 1.5), (1.0, -3.7, 1.2, 0.5), (2.4, -3.5, 0.5, 0.5),
            (-4.6, 3.6, 0.4, 0.4), (4.6, -0.7, 0.4, 0.4),
        ]
        blocked = set()
        for cx, cy, sx, sy in boxes:
            x0, x1 = cx - sx / 2.0 - margin, cx + sx / 2.0 + margin
            y0, y1 = cy - sy / 2.0 - margin, cy + sy / 2.0 + margin
            for gx in range(max(0, int((x0 - self.ox) / self.res)), min(self.W, int((x1 - self.ox) / self.res) + 1)):
                for gy in range(max(0, int((y0 - self.oy) / self.res)), min(self.H, int((y1 - self.oy) / self.res) + 1)):
                    blocked.add((gx, gy))
        return blocked

    def odom_cb(self, msg):
        self.robot_xy = (self.spawn_x + msg.pose.pose.position.x, self.spawn_y + msg.pose.pose.position.y)

    def to_grid(self, wx, wy):
        gx = max(1, min(self.W - 2, int((wx - self.ox) / self.res)))
        gy = max(1, min(self.H - 2, int((wy - self.oy) / self.res)))
        return (gx, gy)

    def to_world(self, gx, gy):
        return (self.ox + (gx + 0.5) * self.res, self.oy + (gy + 0.5) * self.res)

    def nearest_free(self, cell):
        cx, cy = cell
        if (cx, cy) not in self.blocked:
            return (cx, cy)
        for r in range(1, 20):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    nx, ny = cx + dx, cy + dy
                    if 0 <= nx < self.W and 0 <= ny < self.H and (nx, ny) not in self.blocked:
                        return (nx, ny)
        return (cx, cy)

    def goal_cb(self, msg):
        rx, ry = self.robot_xy
        gx_w = self.spawn_x + msg.pose.position.x
        gy_w = self.spawn_y + msg.pose.position.y
        s = self.nearest_free(self.to_grid(rx, ry))
        g = self.nearest_free(self.to_grid(gx_w, gy_w))
        goal_x, goal_y = g

        self.get_logger().info(f'Planning collision-free A* from ({rx:.2f}, {ry:.2f}) to ({gx_w:.2f}, {gy_w:.2f})...')
        open_set = [(0.0, 0.0, s)]
        came_from, g_score = {}, {s: 0.0}
        world_wps = []

        while open_set:
            _, gc, curr = heapq.heappop(open_set)
            if curr == g:
                pts = []
                while curr in came_from:
                    pts.append(self.to_world(*curr))
                    curr = came_from[curr]
                pts.append(self.to_world(*s))
                world_wps = list(reversed(pts))
                break
            cx, cy = curr
            for dx, dy, c in [(-1,0,1.0),(1,0,1.0),(0,-1,1.0),(0,1,1.0),(-1,-1,1.414),(-1,1,1.414),(1,-1,1.414),(1,1,1.414)]:
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < self.W and 0 <= ny < self.H and (nx, ny) not in self.blocked:
                    nc = gc + c
                    if nc < g_score.get((nx, ny), 1e9):
                        g_score[(nx, ny)] = nc
                        came_from[(nx, ny)] = curr
                        heapq.heappush(open_set, (nc + math.hypot(goal_x - nx, goal_y - ny), nc, (nx, ny)))

        if not world_wps:
            self.get_logger().warning('Goal unreachable inside obstacle—aborting move!')
            return

        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'
        for wx, wy in world_wps:
            ps = PoseStamped(header=path.header)
            ps.pose.position.x = float(wx - self.spawn_x)
            ps.pose.position.y = float(wy - self.spawn_y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)
        self.get_logger().info(f'Published collision-free /planned_path ({len(path.poses)} waypoints)')

def main(args=None):
    rclpy.init(args=args); n = IAStarPlannerNode(); rclpy.spin(n); n.destroy_node(); rclpy.shutdown()
