import numpy as np
from scipy.interpolate import CubicSpline
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

class PathSmoother(Node):
    def __init__(self):
        super().__init__('path_smoother')
        self.sub = self.create_subscription(Path, '/planned_path', self.path_cb, 10)
        self.pub = self.create_publisher(Path, '/smoothed_path', 10)
        self.get_logger().info('PathSmoother ready.')

    def path_cb(self, msg: Path):
        pts = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
        if len(pts) < 3:
            self.pub.publish(msg)
            return

        diffs = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        keep = np.insert(diffs > 1e-4, 0, True)
        pts = pts[keep]
        if len(pts) < 3:
            self.pub.publish(msg)
            return

        s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))))
        cs_x = CubicSpline(s, pts[:, 0], bc_type='natural')
        cs_y = CubicSpline(s, pts[:, 1], bc_type='natural')

        s_fine = np.linspace(0.0, s[-1], 200)
        smooth_x = cs_x(s_fine)
        smooth_y = cs_y(s_fine)

        out = Path()
        out.header = msg.header
        for x, y in zip(smooth_x, smooth_y):
            ps = PoseStamped()
            ps.header = out.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            out.poses.append(ps)

        self.pub.publish(out)
        self.get_logger().info('Published 200-point /smoothed_path')

def main(args=None):
    rclpy.init(args=args)
    node = PathSmoother()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
