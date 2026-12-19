import math, re, time, json, heapq, queue, shutil, subprocess, threading, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import String

# ---------------- tunables ----------------
SPAWN_X, SPAWN_Y = -2.0, -0.5       # robot spawn pose in house.sdf (odom starts at 0,0 there)

REACH_DIST = 0.9        # robot counts as "reached" when it is this close to the person (m)
NEAR_END_DIST = 1.6     # if the person stands where the robot cannot fit, "reached" at the end of the route within this
CRUISE = 0.30           # driving speed (m/s)
SLOW_NEAR = 0.20        # speed when within 2 m of the person
LOST_GRACE_S = 30.0     # keep going to where a person was last seen for this long before giving up (sim seconds)
CHASE_MAX_S = 150.0     # stop chasing one person after this long (a runner cannot be caught by a slow robot)
ADOPT_DIST = 2.0        # a person appearing this close to where the target was is taken to be the same person
RUN_ALERT_EVERY_S = 20.0
IGNORE_REACHED_S = 45.0
HOLD_S = 2.0
STOP_DIST = 0.40        # lidar: stop if something is this close in front
SLOW_DIST = 0.90
SIDE_DIST = 0.45
STUCK_T = 8.0

# Where the robot waits and roams when nobody is visible: a loop around the middle of the house.
ROUTE = [(-2.4, 0.2), (-0.6, -1.0), (1.5, -1.0), (2.83, -0.9),
         (2.83, 0.9), (1.4, 0.8), (-0.4, 0.9)]

# Everything solid (and the visible furniture) from house.sdf: (centre x, centre y, size x, size y)
OBSTACLES = [
    (-4.0, -4.0, 2.0, 0.15), (1.5, -4.0, 7.0, 0.15), (0.0, 4.0, 10.0, 0.15), (-5.0, 0.0, 0.15, 8.0),
    (5.0, 0.0, 0.15, 8.0), (0.0, -3.2, 0.15, 1.6), (0.0, 3.2, 0.15, 1.6), (1.5, 0.0, 1.5, 0.15),
    (4.2, 0.0, 1.6, 0.15),                                            # walls
    (-3.6, 2.9, 1.8, 0.8), (-3.6, 1.6, 1.0, 0.5), (-4.8, 0.0, 0.35, 1.4), (-1.5, 3.7, 1.0, 0.35),
    (-2.5, -2.6, 1.4, 0.8), (3.0, 3.6, 2.6, 0.6), (4.6, 2.2, 0.7, 0.7), (2.5, 1.8, 1.0, 0.7),
    (3.8, -2.6, 2.0, 1.5), (1.0, -3.7, 1.2, 0.5),                     # furniture
    (-3.2, -2.6, 0.4, 0.4), (-1.8, -2.6, 0.4, 0.4), (2.4, -3.5, 0.5, 0.5),
    (-4.6, 3.6, 0.4, 0.4), (4.6, -0.7, 0.4, 0.4),                     # chairs, nightstand, plants
]
SOLID = OBSTACLES[:19]  # walls and furniture the lidar can see (chairs, plants, nightstand are visual only)
INFLATE = 0.33          # keep the robot centre this far from any obstacle
GRID = 0.25
X0, Y0, NX, NY = -5.0, -4.0, 40, 32
# ------------------------------------------


class Speaker:
    """Speaks short messages out loud, one at a time, in the background.
    Uses the Windows voice (through powershell.exe, which works from WSL) or espeak-ng if installed."""

    def __init__(self):
        self.ps = shutil.which('powershell.exe')
        self.es = shutil.which('espeak-ng') or shutil.which('espeak')
        self.q = queue.Queue(maxsize=4)
        self.engine = 'Windows voice' if self.ps else ('espeak' if self.es else None)
        if self.engine:
            threading.Thread(target=self.worker, daemon=True).start()

    def say(self, text):
        if not self.engine:
            return
        try:
            self.q.put_nowait(re.sub(r"[^A-Za-z0-9 .,#-]", "", text))
        except queue.Full:
            pass

    def worker(self):
        while True:
            text = self.q.get()
            try:
                if self.ps:
                    cmd = [self.ps, '-NoProfile', '-Command',
                           "Add-Type -AssemblyName System.Speech; "
                           "(New-Object System.Speech.Synthesis.SpeechSynthesizer).Speak('%s')" % text]
                else:
                    cmd = [self.es, text]
                subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
            except Exception:
                pass


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def rect_dist(px, py, b):
    return math.hypot(max(abs(px - b[0]) - b[2] / 2.0, 0.0), max(abs(py - b[1]) - b[3] / 2.0, 0.0))


def ray_range(px, py, ang, maxr):
    """Distance a lidar beam from (px,py) in direction ang would measure in the known house."""
    dx, dy = math.cos(ang), math.sin(ang)
    best = maxr
    for cx, cy, sx, sy in SOLID:
        tmin, tmax, ok = 0.0, best, True
        for p, d, lo, hi in ((px, dx, cx - sx / 2, cx + sx / 2), (py, dy, cy - sy / 2, cy + sy / 2)):
            if abs(d) < 1e-9:
                if p < lo or p > hi:
                    ok = False
                    break
            else:
                t1, t2 = (lo - p) / d, (hi - p) / d
                if t1 > t2:
                    t1, t2 = t2, t1
                tmin, tmax = max(tmin, t1), min(tmax, t2)
                if tmin > tmax:
                    ok = False
                    break
        if ok and tmin < best:
            best = tmin
    return best


def min_obstacle_dist(px, py):
    return min(rect_dist(px, py, b) for b in OBSTACLES)


class Planner:
    """A* on a 0.25 m grid with every obstacle grown by the robot's size."""

    def __init__(self):
        self.blocked = [[False] * NX for _ in range(NY)]
        self.strict = [[False] * NX for _ in range(NY)]
        for j in range(NY):
            for i in range(NX):
                x, y = self.center(i, j)
                d = min_obstacle_dist(x, y)
                self.blocked[j][i] = d < INFLATE
                self.strict[j][i] = d < INFLATE + 0.12

    @staticmethod
    def center(i, j):
        return X0 + (i + 0.5) * GRID, Y0 + (j + 0.5) * GRID

    @staticmethod
    def cell(x, y):
        return clamp(int((x - X0) // GRID), 0, NX - 1), clamp(int((y - Y0) // GRID), 0, NY - 1)

    def nearest_free(self, x, y):
        ci, cj = self.cell(x, y)
        best, bd = None, 1e9
        for r in range(0, 14):
            for j in range(max(0, cj - r), min(NY, cj + r + 1)):
                for i in range(max(0, ci - r), min(NX, ci + r + 1)):
                    if self.blocked[j][i]:
                        continue
                    cx, cy = self.center(i, j)
                    d = math.hypot(cx - x, cy - y)
                    if d < bd:
                        best, bd = (i, j), d
            if best is not None and bd <= r * GRID:
                break
        return best

    def seg_free(self, a, b):
        n = int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.1) + 1
        for k in range(n + 1):
            t = k / float(n)
            i, j = self.cell(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            if self.strict[j][i]:
                return False
        return True

    def plan(self, start, goal):
        s = self.nearest_free(*start)
        g = self.nearest_free(*goal)
        if s is None or g is None:
            return None
        openq = [(0.0, s)]
        came, cost = {s: None}, {s: 0.0}
        while openq:
            _, cur = heapq.heappop(openq)
            if cur == g:
                break
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    if di == 0 and dj == 0:
                        continue
                    ni, nj = cur[0] + di, cur[1] + dj
                    if not (0 <= ni < NX and 0 <= nj < NY) or self.blocked[nj][ni]:
                        continue
                    if di != 0 and dj != 0 and (self.blocked[cur[1]][ni] or self.blocked[nj][cur[0]]):
                        continue
                    c = cost[cur] + (1.4142 if di and dj else 1.0)
                    if c < cost.get((ni, nj), 1e9):
                        cost[(ni, nj)] = c
                        came[(ni, nj)] = cur
                        h = max(abs(ni - g[0]), abs(nj - g[1])) + 0.4142 * min(abs(ni - g[0]), abs(nj - g[1]))
                        heapq.heappush(openq, (c + h, (ni, nj)))
        if g not in came:
            return None
        cells, cur = [], g
        while cur is not None:
            cells.append(cur)
            cur = came[cur]
        cells.reverse()
        pts = [self.center(i, j) for i, j in cells]
        # pull the string tight where there is plenty of room
        out, k = [pts[0]], 0
        while k < len(pts) - 1:
            m = len(pts) - 1
            while m > k + 1 and not self.seg_free(pts[k], pts[m]):
                m -= 1
            out.append(pts[m])
            k = m
        return out


class SmartPathController(Node):
    def __init__(self):
        super().__init__('smart_path_controller')

        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(String, '/person_world', self.people_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)   # display only
        self.status_pub = self.create_publisher(String, '/robot_status', 10)
        self.speech_pub = self.create_publisher(String, '/robot_speech', 10)

        self.create_timer(0.05, self.loop)
        self.create_timer(0.5, self.publish_status)

        self.planner = Planner()
        self.voice = Speaker()
        self.alerted = {}
        self.approach_t0 = 0.0
        self.goal_shown = None          # (x, y, time) of the last goal shown on the dashboard

        self.have_odom = False
        self.calibrated = False
        self.raw = (0.0, 0.0)
        self.scan_data = None
        self.t_sim = 0.0
        self.off = (0.0, 0.0)
        self.wx = self.wy = self.yaw = 0.0

        self.f = self.fl = self.fr = self.l = self.r = self.b = 10.0
        self.turn_dir = 1.0

        self.state = 'PATROL'          # PATROL / APPROACH / REACHED
        self.wp_i = 0
        self.target_id = None
        self.target_pos = (0.0, 0.0)
        self.target_seen = 0.0
        self.hold_until = 0.0
        self.ignore = {}
        self.reached_spots = []        # (x, y, until)
        self.reached_count = 0
        self.people, self.people_t = [], -1e9

        self.path = None
        self.path_goal = (0.0, 0.0)
        self.path_t = -1e9
        self.last_log = 0.0

        self.anchor = None
        self.anchor_seen = None
        self.recover_until = 0.0
        self.recover_start = 0.0
        self.recover_dir = 1.0
        self.get_logger().info('SmartPathController v8 ready: CCTV positions -> planned route -> REACHED')
        self.get_logger().info(f'Voice: {self.voice.engine or "none found (install espeak-ng or run in WSL with Windows interop)"}')

    # ---------- callbacks ----------
    def odom_cb(self, msg):
        ox, oy = msg.pose.pose.position.x, msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.t_sim = st if st > 0.0 else time.time()

        self.raw = (ox, oy)
        self.have_odom = True
        self.wx, self.wy = ox + self.off[0], oy + self.off[1]

    def people_cb(self, msg):
        try:
            d = json.loads(msg.data)
            self.people = d.get('people', [])
            self.people_t = float(d.get('t', self.t_sim))
        except Exception:
            pass

    def scan_cb(self, msg):
        f = fl = fr = l = r = b = 10.0
        a = msg.angle_min
        rmin = max(0.08, msg.range_min)
        for rng in msg.ranges:
            if rmin <= rng <= msg.range_max:
                d = math.degrees(wrap(a))
                if abs(d) <= 30.0:
                    f = min(f, rng)
                elif 30.0 < d <= 70.0:
                    fl = min(fl, rng)
                elif -70.0 <= d < -30.0:
                    fr = min(fr, rng)
                elif 70.0 < d <= 110.0:
                    l = min(l, rng)
                elif -110.0 <= d < -70.0:
                    r = min(r, rng)
                elif abs(d) >= 150.0:
                    b = min(b, rng)
            a += msg.angle_increment
        self.f, self.fl, self.fr, self.l, self.r, self.b = f, fl, fr, l, r, b
        self.turn_dir = 1.0 if (fl + l) >= (fr + r) else -1.0
        if not self.calibrated:
            self.scan_data = (msg.angle_min, msg.angle_increment, list(msg.ranges), msg.range_min, msg.range_max)

    # ---------- which coordinate frame is odometry in? ----------
    def try_calibrate(self):
        """Odometry is either already in world coordinates, or starts at 0,0 where the robot spawned.
        Compare the first lidar scan with what each case predicts from the known house, keep the better."""
        if not self.have_odom or self.scan_data is None:
            return
        a0, inc, ranges, rmin, rmax = self.scan_data
        rmax = rmax if rmax and rmax < 50 else 3.5
        if not ranges:
            return
        ox, oy = self.raw
        results = []
        for name, off in (('odom is in world coordinates', (0.0, 0.0)),
                          ('odom starts at the spawn point', (SPAWN_X, SPAWN_Y))):
            px, py = ox + off[0], oy + off[1]
            err, n = 0.0, 0
            for k in range(0, len(ranges), max(1, len(ranges) // 72)):
                m = ranges[k]
                m = m if (m == m and rmin <= m <= rmax) else rmax
                err += abs(ray_range(px, py, self.yaw + a0 + k * inc, rmax) - m)
                n += 1
            results.append((err / max(n, 1), name, off))
        world, spawn = results
        pick = spawn if spawn[0] + 0.15 < world[0] else world     # prefer "world" unless clearly worse
        self.off = pick[2]
        self.wx, self.wy = ox + self.off[0], oy + self.off[1]
        self.calibrated = True
        self.get_logger().info(
            f'Frame check: {world[1]} error {world[0]:.2f} m, {spawn[1]} error {spawn[0]:.2f} m -> using "{pick[1]}". '
            f'Robot is at ({self.wx:.2f},{self.wy:.2f}).')

    # ---------- helpers ----------
    def publish_status(self):
        if self.state == 'APPROACH':
            txt = f'TRACKING PERSON #{self.target_id}'
        elif self.state == 'REACHED':
            txt = f'REACHED TARGET #{self.target_id}'
        else:
            txt = f'PATROLLING & SCANNING (reached: {self.reached_count})'
        self.status_pub.publish(String(data=txt))

    def say(self, text):
        self.get_logger().info(f'ROBOT SAYS: {text}')
        self.speech_pub.publish(String(data=text))
        self.voice.say(text)

    def alert_running(self, now):
        """Voice alert when the surveillance camera sees someone running."""
        if (now - self.people_t) > 3.0:
            return
        for p in self.people:
            if p.get('act') != 'Running':
                continue
            pid = p.get('id')
            if now - self.alerted.get(pid, -1e9) >= RUN_ALERT_EVERY_S:
                self.alerted[pid] = now
                self.say(f'Alert. Person {pid} is running.')

    def publish_goal(self, x, y):
        """Show a goal on the dashboard map and let the planner draw a path to it (display only).
        The dashboard and the planner expect goals relative to the spawn point (the odom frame)."""
        g = PoseStamped()
        g.header.stamp = self.get_clock().now().to_msg()
        g.header.frame_id = 'map'
        g.pose.position.x = float(x - self.off[0])
        g.pose.position.y = float(y - self.off[1])
        g.pose.orientation.w = 1.0
        self.goal_pub.publish(g)

    def send_raw(self, lin, ang):
        t = Twist()
        t.linear.x, t.angular.z = float(lin), float(ang)
        self.cmd_pub.publish(t)

    def send_safe(self, lin, ang):
        f, fl, fr, l, r, b = self.f, self.fl, self.fr, self.l, self.r, self.b
        td = self.turn_dir
        if f < 0.50 and l < 0.60 and r < 0.60:
            lin = -0.12 if b > 0.40 else 0.0           # boxed in: back out
            ang = 0.9 * td
        elif lin > 0.0:
            if f < 0.80 and fl < 0.80 and fr < 0.80:
                lin = 0.0                               # heading into a corner: turn away
                ang = 0.9 * td
            else:
                if f < STOP_DIST:
                    lin = 0.0
                    ang = 0.9 * td
                elif f < SLOW_DIST:
                    lin = min(lin, 0.06 + 0.24 * (f - STOP_DIST) / (SLOW_DIST - STOP_DIST))
                if fl < 0.55 or l < SIDE_DIST:
                    ang -= 0.7
                if fr < 0.55 or r < SIDE_DIST:
                    ang += 0.7
        self.send_raw(lin, clamp(ang, -2.0, 2.0))

    # ---------- driving along a planned route ----------
    def follow(self, now, goal, speed):
        """Drive toward goal along an obstacle-free route. Returns False if no route exists."""
        if (self.path is None or (now - self.path_t) > 2.0
                or math.hypot(goal[0] - self.path_goal[0], goal[1] - self.path_goal[1]) > 0.6):
            self.path = self.planner.plan((self.wx, self.wy), goal)
            self.path_goal = goal
            self.path_t = now
        if not self.path:
            return False
        while len(self.path) > 1 and math.hypot(self.path[0][0] - self.wx, self.path[0][1] - self.wy) < 0.35:
            self.path.pop(0)
        tx, ty = self.path[0]
        err = wrap(math.atan2(ty - self.wy, tx - self.wx) - self.yaw)
        ang = clamp(1.6 * err, -1.2, 1.2)
        lin = 0.0 if abs(err) > 0.7 else speed * max(0.3, math.cos(err))
        self.send_safe(lin, ang)
        return True

    def at_path_end(self):
        return bool(self.path) and len(self.path) == 1 and \
            math.hypot(self.path[0][0] - self.wx, self.path[0][1] - self.wy) < 0.35

    # ---------- people ----------
    def fresh_people(self, now):
        if (now - self.people_t) > 3.0:
            return []
        out = []
        for p in self.people:
            pid = p.get('id')
            if self.ignore.get(pid, 0.0) > now:
                continue
            x, y = float(p['x']), float(p['y'])
            if any(u > now and math.hypot(x - sx, y - sy) < 1.2 for sx, sy, u in self.reached_spots):
                continue
            out.append(p)
        self.reached_spots = [s for s in self.reached_spots if s[2] > now]
        return out

    def begin_approach(self, p, now):
        self.state = 'APPROACH'
        self.target_id = p['id']
        self.target_pos = (float(p['x']), float(p['y']))
        self.target_seen = now
        self.approach_t0 = now
        self.path = None
        self.get_logger().info(f'Person {self.target_id} seen by CCTV at ({p["x"]:.2f},{p["y"]:.2f}), {p.get("act", "?")} -> going to them')
        self.say(f'Target {self.target_id} detected. Moving towards it.')
        self.show_goal(now, self.target_pos, force=True)

    def show_goal(self, now, pos, force=False):
        g = self.goal_shown
        if force or g is None or (now - g[2] > 4.0 and math.hypot(pos[0] - g[0], pos[1] - g[1]) > 0.5):
            self.publish_goal(pos[0], pos[1])
            self.goal_shown = (pos[0], pos[1], now)

    def approach(self, now):
        people = self.fresh_people(now)
        tx, ty = self.target_pos
        cur = next((p for p in people if p['id'] == self.target_id), None)

        if cur is None and (now - self.target_seen) > 0.5:
            # the same person may have been given a new ID, or come back after being hidden for a moment
            near = [p for p in people if math.hypot(float(p['x']) - tx, float(p['y']) - ty) < ADOPT_DIST]
            if near:
                cur = min(near, key=lambda p: math.hypot(float(p['x']) - tx, float(p['y']) - ty))
                self.get_logger().info(f'Person {self.target_id} is now seen as {cur["id"]}, still following')
                self.target_id = cur['id']

        if cur is not None:
            self.target_pos = (float(cur['x']), float(cur['y']))
            self.target_seen = now
            tx, ty = self.target_pos

        if cur is not None:
            self.show_goal(now, self.target_pos)

        lost_for = now - self.target_seen
        if lost_for > LOST_GRACE_S or (now - self.approach_t0) > CHASE_MAX_S:
            why = 'could not be found again' if lost_for > LOST_GRACE_S else 'was not caught in time'
            self.ignore[self.target_id] = now + (5.0 if lost_for > LOST_GRACE_S else 20.0)
            self.state = 'PATROL'
            self.path = None
            self.get_logger().info(f'Person {self.target_id} {why} -> back to patrol')
            return

        dist = math.hypot(tx - self.wx, ty - self.wy)

        if (now - self.last_log) > 2.0:
            self.last_log = now
            seen = 'seen now' if lost_for < 1.0 else f'NOT seen for {lost_for:.0f} s, going to last known spot'
            self.get_logger().info(f'APPROACH #{self.target_id}: person at ({tx:.2f},{ty:.2f}) [{seen}], robot at ({self.wx:.2f},{self.wy:.2f}), distance {dist:.2f} m')

        if lost_for < 2.0 and (dist <= REACH_DIST or (dist <= NEAR_END_DIST and self.at_path_end())):
            self.on_reached(now, dist)
            return

        if lost_for >= 1.0 and dist < 0.7:
            self.send_safe(0.0, 0.8)                 # at the last known spot and nobody there: look around
            return

        if not self.follow(now, (tx, ty), SLOW_NEAR if dist < 2.0 else CRUISE):
            self.ignore[self.target_id] = now + 10.0
            self.state = 'PATROL'
            self.get_logger().info(f'No route to person {self.target_id}, back to patrol')
        elif self.at_path_end() and dist > NEAR_END_DIST and lost_for < 1.0:
            self.ignore[self.target_id] = now + 10.0
            self.state = 'PATROL'
            self.path = None
            self.get_logger().info(f'Cannot get closer than {dist:.1f} m to person {self.target_id}, trying another')

    def on_reached(self, now, dist):
        self.state = 'REACHED'
        self.hold_until = now + HOLD_S
        self.reached_count += 1
        self.ignore[self.target_id] = now + IGNORE_REACHED_S
        self.reached_spots.append((self.target_pos[0], self.target_pos[1], now + 10.0))
        self.send_raw(0.0, 0.0)
        self.say(f'Reached target {self.target_id}')
        self.get_logger().info(f'REACHED person {self.target_id}: {dist:.2f} m away')

    # ---------- patrol ----------
    def patrol(self, now):
        gx, gy = ROUTE[self.wp_i]
        if math.hypot(gx - self.wx, gy - self.wy) < 0.5:
            self.wp_i = (self.wp_i + 1) % len(ROUTE)
            self.path = None
            gx, gy = ROUTE[self.wp_i]
            self.publish_goal(gx, gy)
            self.get_logger().info(f'Patrol -> waypoint {self.wp_i} {ROUTE[self.wp_i]}')
        if not self.follow(now, (gx, gy), CRUISE):
            self.wp_i = (self.wp_i + 1) % len(ROUTE)
            self.path = None

    # ---------- stuck recovery ----------
    def check_stuck(self, now, driving):
        if self.anchor_seen is not None and (now - self.anchor_seen) > 2.0:
            self.anchor = None
        self.anchor_seen = now
        if not driving or self.anchor is None:
            self.anchor = (now, self.wx, self.wy, self.yaw)
            return False
        t0, ax, ay, ayaw = self.anchor
        if math.hypot(self.wx - ax, self.wy - ay) > 0.30 or abs(wrap(self.yaw - ayaw)) > 0.5:
            self.anchor = (now, self.wx, self.wy, self.yaw)
            return False
        if (now - t0) > STUCK_T:
            self.anchor = (now, self.wx, self.wy, self.yaw)
            return True
        return False

    def do_recover(self, now):
        if (now - self.recover_start) < 1.5 and self.b > 0.35:
            self.send_raw(-0.15, 0.0)
        else:
            self.send_raw(0.0, 0.9 * self.recover_dir)

    # ---------- main loop ----------
    def loop(self):
        if not self.have_odom:
            return
        if not self.calibrated:
            self.try_calibrate()
            return
        now = self.t_sim

        self.alert_running(now)

        if now < self.recover_until:
            self.do_recover(now)
            return

        if self.state == 'REACHED':
            self.send_raw(0.0, 0.0)
            if now >= self.hold_until:
                self.state = 'PATROL'
                self.path = None
                self.get_logger().info('Looking for the next person...')
            return

        if self.check_stuck(now, True):
            self.recover_start = now
            self.recover_until = now + 3.5
            self.recover_dir = self.turn_dir
            self.path = None
            self.get_logger().info('Stuck -> backing out and re-planning')
            return

        if self.state == 'APPROACH':
            self.approach(now)
            return

        people = self.fresh_people(now)
        if people:
            nearest = min(people, key=lambda p: math.hypot(float(p['x']) - self.wx, float(p['y']) - self.wy))
            self.begin_approach(nearest, now)
            self.approach(now)
            return

        self.patrol(now)


def main(args=None):
    rclpy.init(args=args)
    n = SmartPathController()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
