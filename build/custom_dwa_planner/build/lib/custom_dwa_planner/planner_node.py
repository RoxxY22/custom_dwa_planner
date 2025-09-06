import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray


class PlannerNode(Node):
    def __init__(self):
        super().__init__('custom_dwa_planner')
        # --- Declare parameters ---
        self.declare_parameters(
            namespace='',
            parameters=[
                ('control_rate', 10.0),
                ('dt', 0.1),
                ('sim_time', 2.0),
                ('v_min', 0.0),
                ('v_max', 0.26),
                ('w_min', -1.82),
                ('w_max', 1.82),
                ('acc_lim_v', 2.5),
                ('acc_lim_w', 3.2),
                ('num_samples_v', 5),
                ('num_samples_w', 10),
                ('robot_radius', 0.105),
                ('w_heading', 1.0),
                ('w_obstacle', 1.5),
                ('w_velocity', 0.2),
                ('w_smooth', 0.2),
                ('collision_threshold', 0.12),
                ('slowdown_dist', 0.5),
                ('goal_tolerance', 0.1)
            ]
        )

        # --- Retrieve parameters into variables ---
        self.control_rate = self.get_parameter('control_rate').value
        self.dt = self.get_parameter('dt').value
        self.sim_time = self.get_parameter('sim_time').value
        self.v_min = self.get_parameter('v_min').value
        self.v_max = self.get_parameter('v_max').value
        self.w_min = self.get_parameter('w_min').value
        self.w_max = self.get_parameter('w_max').value
        self.acc_lim_v = self.get_parameter('acc_lim_v').value
        self.acc_lim_w = self.get_parameter('acc_lim_w').value
        self.num_samples_v = self.get_parameter('num_samples_v').value
        self.num_samples_w = self.get_parameter('num_samples_w').value
        self.robot_radius = self.get_parameter('robot_radius').value
        self.w_heading = self.get_parameter('w_heading').value
        self.w_obstacle = self.get_parameter('w_obstacle').value
        self.w_velocity = self.get_parameter('w_velocity').value
        self.w_smooth = self.get_parameter('w_smooth').value
        self.collision_threshold = self.get_parameter('collision_threshold').value
        self.slowdown_dist = self.get_parameter('slowdown_dist').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value

        self.get_logger().info("Parameters loaded into planner node.")

        # Timer loop for control
        timer_period = 1.0 / self.control_rate
        self.timer = self.create_timer(timer_period, self.control_loop)


        # --- Subscribers ---
        self.sub_odom = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.sub_scan = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.sub_goal = self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_callback, 10)

        # --- Publishers ---
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/dwa_trajs', 10)

        # --- Internal state ---
        self.current_odom = None
        self.current_scan = None
        self.goal_pose = None

        self.get_logger().info("Custom DWA Planner Node started and interfaces ready!")

    # --- Callbacks ---
    def odom_callback(self, msg: Odometry):
        self.current_odom = msg

    def scan_callback(self, msg: LaserScan):
        self.current_scan = msg

    def goal_callback(self, msg: PoseStamped):
        self.goal_pose = msg
        self.get_logger().info(f"Received new goal: x={msg.pose.position.x:.2f}, y={msg.pose.position.y:.2f}")

    def control_loop(self):
        # Require odom, scan, and goal
        if self.current_odom is None or self.current_scan is None or self.goal_pose is None:
            return

        best_twist = self.compute_dwa_command()
        self.pub_cmd.publish(best_twist)

        self.get_logger().info(
            f"Published cmd_vel: v={best_twist.linear.x:.2f}, w={best_twist.angular.z:.2f}"
        )


    def compute_dwa_command(self):
        from math import sqrt

        best_score = float('inf')
        best_twist = Twist()

        # Current velocity (from odom)
        v_current = self.current_odom.twist.twist.linear.x
        w_current = self.current_odom.twist.twist.angular.z

        # Dynamic window: sample velocities
        v_samples = [self.v_min + i*(self.v_max-self.v_min)/max(1,self.num_samples_v-1)
                     for i in range(self.num_samples_v)]
        w_samples = [self.w_min + i*(self.w_max-self.w_min)/max(1,self.num_samples_w-1)
                     for i in range(self.num_samples_w)]

        # Goal
        gx = self.goal_pose.pose.position.x
        gy = self.goal_pose.pose.position.y

        # Robot pose (from odom, simplified)
        rx = self.current_odom.pose.pose.position.x
        ry = self.current_odom.pose.pose.position.y
        import math
        q = self.current_odom.pose.pose.orientation
        yaw = math.atan2(2.0*(q.w*q.z + q.x*q.y),
                         1.0 - 2.0*(q.y*q.y + q.z*q.z))

        # Evaluate trajectories
        for v in v_samples:
            for w in w_samples:
                traj = self.rollout_trajectory(rx, ry, yaw, v, w)
                if traj is None:
                    continue
                score = self.evaluate_trajectory(traj, (gx, gy), v, w, (v_current, w_current))
                if score < best_score:
                    best_score = score
                    best_twist.linear.x = v
                    best_twist.angular.z = w

        return best_twist


    def rollout_trajectory(self, x, y, yaw, v, w):
        import math
        traj = []
        time = 0.0
        while time <= self.sim_time:
            x += v * math.cos(yaw) * self.dt
            y += v * math.sin(yaw) * self.dt
            yaw += w * self.dt
            traj.append((x, y))

            # Check collision
            if self.check_collision(x, y):
                return None

            time += self.dt
        return traj


    def check_collision(self, x, y):
        import math
        if self.current_scan is None:
            return False
        angle = self.current_scan.angle_min
        for r in self.current_scan.ranges:
            if r < self.current_scan.range_min or r > self.current_scan.range_max:
                angle += self.current_scan.angle_increment
                continue
            obs_x = r * math.cos(angle)
            obs_y = r * math.sin(angle)
            dist = math.sqrt((x-obs_x)**2 + (y-obs_y)**2)
            if dist <= self.robot_radius + self.collision_threshold:
                return True
            angle += self.current_scan.angle_increment
        return False


    def evaluate_trajectory(self, traj, goal, v, w, current_vel):
        import math
        gx, gy = goal
        lx, ly = traj[-1]
        heading_cost = math.sqrt((gx-lx)**2 + (gy-ly)**2)
        obstacle_cost = 0.0
        velocity_cost = (self.v_max - v)
        smooth_cost = abs(v - current_vel[0]) + abs(w - current_vel[1])
        return (self.w_heading * heading_cost +
                self.w_obstacle * obstacle_cost +
                self.w_velocity * velocity_cost +
                self.w_smooth * smooth_cost)
    

def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
