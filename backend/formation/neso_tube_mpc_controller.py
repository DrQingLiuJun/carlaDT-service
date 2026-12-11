#!/usr/bin/env python3
# coding=utf-8

import math
import re
from math import sin, cos, atan2, sqrt, radians

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32, Int32, Float32MultiArray, Bool
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

# ROS2 中常见迁移写法：
# from tf_transformations import euler_from_quaternion
from tf_transformations import euler_from_quaternion


def wrap_to_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class PIDController(object):
    def __init__(self, kp, ki, kd, max_output):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_output = max_output
        self.integral = 0.0
        self.pre_error = 0.0
        self.pre_time = None

    def reset(self):
        self.integral = 0.0
        self.pre_error = 0.0
        self.pre_time = None

    def update(self, error, now_time):
        if self.pre_time is None:
            self.pre_time = now_time
            self.pre_error = error
            out = self.kp * error
            return max(-self.max_output, min(self.max_output, out))

        dt = now_time - self.pre_time
        if dt <= 1e-6:
            return 0.0

        self.integral += error * dt
        derivative = (error - self.pre_error) / dt

        out = self.kp * error + self.ki * self.integral + self.kd * derivative
        out = max(-self.max_output, min(self.max_output, out))

        self.pre_error = error
        self.pre_time = now_time
        return out


class CarTrajectoryFollower(Node):
    def __init__(self):
        super().__init__('leader_controller')

        # =========================
        # 1) ROS2 参数声明
        # =========================
        self.declare_parameter('wheelbase', 0.20)
        self.declare_parameter('max_steer_deg', 35.0)

        self.declare_parameter('timestep', 0.10)
        self.declare_parameter('traj_step_m', 0.01)
        self.declare_parameter('lookahead', 0.15)
        self.declare_parameter('goal_tolerance', 0.08)
        self.declare_parameter('autostart', True)

        self.declare_parameter('twist_use_steer_angle', False)
        self.declare_parameter('mocap_unit_is_mm', True)

        self.declare_parameter('pose_topic', 'pose')
        self.declare_parameter('odom_topic', 'odom')
        self.declare_parameter('cmd_topic', 'cmd_vel')

        self.declare_parameter('yaw_bias', 0.0)

        self.declare_parameter('v_kp', 0.8)
        self.declare_parameter('v_ki', 0.0)
        self.declare_parameter('v_kd', 0.01)
        self.declare_parameter('v_max', 0.11)

        self.declare_parameter('w_kp', 2.0)
        self.declare_parameter('w_ki', 0.0)
        self.declare_parameter('w_kd', 0.02)
        self.declare_parameter('w_max', 2.0)

        self.declare_parameter('enable_leader_pub', True)
        self.declare_parameter('leader_speed_topic', 'leader_speed')
        self.declare_parameter('leader_traj_topic', 'leader_traj_point')

        self.declare_parameter('ds_jump_thresh_m', 0.20)
        self.declare_parameter('v_lpf_alpha', 0.30)
        self.declare_parameter('leader_speed_max', 0.30)

        self.declare_parameter('obstacle_pose_topic', '/obstacle_pose')
        self.declare_parameter('obstacle_valid_topic', '/obstacle_valid')
        self.declare_parameter('obstacle_timeout_s', 0.35)

        self.declare_parameter('lane_width', 0.30)
        self.declare_parameter('merge_forward_dist', 0.80)
        self.declare_parameter('path_safe_dist', 0.20)
        self.declare_parameter('block_check_dist', 0.80)
        self.declare_parameter('block_lane_thresh', 0.15)
        self.declare_parameter('stabilize_time_s', 1.0)
        self.declare_parameter('return_after_obstacle_lost_s', 1.5)

        self.declare_parameter('points_file', '')
        self.declare_parameter('inner_points_file', '')

        # =========================
        # 2) 读取 ROS2 参数
        # =========================
        self.L = self.get_parameter('wheelbase').value
        max_steer_deg = self.get_parameter('max_steer_deg').value
        self.max_steer_rad = radians(max_steer_deg)

        self.timestep = self.get_parameter('timestep').value
        self.traj_step_m = self.get_parameter('traj_step_m').value
        self.lookahead_dist = self.get_parameter('lookahead').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.autostart = self.get_parameter('autostart').value

        self.twist_use_steer_angle = self.get_parameter('twist_use_steer_angle').value
        self.mocap_unit_is_mm = self.get_parameter('mocap_unit_is_mm').value

        self.pose_topic = self.get_parameter('pose_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.cmd_topic = self.get_parameter('cmd_topic').value

        self.yaw_bias = self.get_parameter('yaw_bias').value

        v_kp = self.get_parameter('v_kp').value
        v_ki = self.get_parameter('v_ki').value
        v_kd = self.get_parameter('v_kd').value
        v_max = self.get_parameter('v_max').value

        w_kp = self.get_parameter('w_kp').value
        w_ki = self.get_parameter('w_ki').value
        w_kd = self.get_parameter('w_kd').value
        w_max = self.get_parameter('w_max').value

        self.enable_leader_pub = self.get_parameter('enable_leader_pub').value
        self.leader_speed_topic = self.get_parameter('leader_speed_topic').value
        self.leader_traj_topic = self.get_parameter('leader_traj_topic').value

        self.ds_jump_thresh_m = self.get_parameter('ds_jump_thresh_m').value
        self.v_lpf_alpha = self.get_parameter('v_lpf_alpha').value
        self.leader_speed_max = self.get_parameter('leader_speed_max').value

        self.obstacle_pose_topic = self.get_parameter('obstacle_pose_topic').value
        self.obstacle_valid_topic = self.get_parameter('obstacle_valid_topic').value
        self.obstacle_timeout_s = self.get_parameter('obstacle_timeout_s').value

        self.lane_width = self.get_parameter('lane_width').value
        self.merge_forward_dist = self.get_parameter('merge_forward_dist').value
        self.path_safe_dist = self.get_parameter('path_safe_dist').value
        self.block_check_dist = self.get_parameter('block_check_dist').value
        self.block_lane_thresh = self.get_parameter('block_lane_thresh').value
        self.stabilize_time_s = self.get_parameter('stabilize_time_s').value
        self.return_after_obstacle_lost_s = self.get_parameter('return_after_obstacle_lost_s').value

        points_file = self.get_parameter('points_file').value
        inner_points_file = self.get_parameter('inner_points_file').value

        self.linear_pid = PIDController(v_kp, v_ki, v_kd, v_max)
        self.angular_pid = PIDController(w_kp, w_ki, w_kd, w_max)

        # =========================
        # 状态变量
        # =========================
        self.car_pos = [0.0, 0.0, 0.0]  # x(m), y(m), yaw(deg)
        self.have_pose = False
        self.last_pose_time = None
        self.last_delta = 0.0

        self.now_vel = [0.0, 0.0]

        self.ref_pos = []
        self.avoid_pos = []

        # leader 发布相关状态
        self._prev_pose_xy = None
        self._prev_pose_t = None
        self._s_acc = 0.0
        self._v_filt = 0.0

        # obstacle
        self.obstacle_is_valid = False
        self.obs_x = None
        self.obs_y = None
        self.last_obs_time = None

        # =========================
        # 状态机
        # =========================
        self.LANE_KEEP = 0
        self.LANE_CHANGE = 1
        self.LANE_STABILIZE = 2
        self.LANE_RETURN = 3

        self.drive_state = self.LANE_KEEP

        self.current_lane_name = "outer"
        self.target_lane_name = None
        self.home_lane_name = "outer"

        self.lane_change_path = []

        self.last_outer_idx = 0
        self.last_inner_idx = 0
        self.last_lc_idx = 0

        self.stabilize_count = 0
        self.stabilize_start_time = None

        # =========================
        # 3) ROS2 Publisher
        # =========================
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.state_pub = self.create_publisher(Float32MultiArray, 'leader_state', 10)
        self.target_pub = self.create_publisher(Int32, 'leader_target_idx', 10)
        self.ref_path_pub = self.create_publisher(Path, '/reference_path', 1)

        self.leader_speed_pub = self.create_publisher(Float32, self.leader_speed_topic, 10)
        self.leader_traj_pub = self.create_publisher(Float32MultiArray, self.leader_traj_topic, 50)

        # =========================
        # 4) ROS2 Subscription
        # =========================
        pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.pose_sub = self.create_subscription(
            PoseStamped,
            self.pose_topic,
            self.pose_cb,
            pose_qos
        )
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_cb, 10
        )
        self.obstacle_pose_sub = self.create_subscription(
            PoseStamped, self.obstacle_pose_topic, self.cb_obstacle_pose, 10
        )
        self.obstacle_valid_sub = self.create_subscription(
            Bool, self.obstacle_valid_topic, self.cb_obstacle_valid, 10
        )

        # =========================
        # 轨迹初始化
        # =========================
        if points_file:
            point_set_mm = self.load_points_from_txt(points_file)
            self.get_logger().info(
                f"Loaded OUTER points from file: {points_file}, count={len(point_set_mm)}"
            )
        else:
            point_set_mm = [
                [2582.9,126.6,-0.8],
                [6044.4,125.3,-1.0],
                [6336.6,127.6,-1.3],
                [6397.0,126.7,0.83],
                [6500.0,147.2,10.3],
                [6623.0,216.3,32.0],
                [6712.0,347.5,60.3],
                [6730.0,400.0,68.2],
                [6742.0,540.5,86.3],
                [6753.8,715.4,86.2],
                [6748.0,909.5,91.0],
                [6756.0,1365.7,89.5],
                [6729.2,1515.7,100.5],
                [6665.5,1635.5,120.2],
                [6304.8,1760.0,176.0],
                [5584.0,1754.1,179.0],
                [2671.8,1759.5,180.5],
                [809.8,1768.8,179.5],
                [426.3,1463.6,244.5],
                [374.8,1087.0,-93.5],
                [372.0,465.3,-98.8],
                [436.9,302.1,-65.4],
                [601.3,173.5,-31.9],
                [755.9,146.7,-9.1],
                [923.3,152.6,1.0],
                [1090.7,139.5,-3.5],
                [1485.1,129.2,0.9],
                [2288.2,140.9,1.2],

            ]

        self.ref_pos = self.generate_trajectory_mm_to_m(point_set_mm, self.traj_step_m)
        self.get_logger().info(f"Generated OUTER trajectory points: {len(self.ref_pos)}")

        if inner_points_file:
            inner_set_mm = self.load_points_from_txt(inner_points_file)
            self.get_logger().info(
                f"Loaded INNER points from file: {inner_points_file}, count={len(inner_set_mm)}"
            )
        else:
            inner_set_mm = [
                [2670.6, 427.5, -1.5],
                [6064.7, 445.3, -1.3],
                [6184.1, 468.1, 4.7],
                [6301.4, 520.1, 15.4],
                [6368.6, 576.5, 24.2],
                [6410.4, 642.3, 36.1],
                [6433.8, 744.4, 54.1],
                [6430.8, 815.9, 66.9],
                [6431.6, 888.1, 74.5],
                [6436.2, 960.6, 78.5],
                [6443.6, 1051.3, 82.9],
                [6437.0, 1109.7, 86.1],
                [6438.3, 1190.9, 87.6],
                [6413.7, 1292.6, 94.6],
                [6380.0, 1355.8, 103.6],
                [6297.1, 1439.6, 115.6],
                [6170.1, 1484.9, 139.5],
                [6093.6, 1488.5, 152.3],
                [5988.0, 1504.1, 160.2],
                [5852.3, 1510.3, 168.6],
                [5752.8, 1502.2, 174.6],
                [5602.7, 1507.5, 175.4],
                [5501.1, 1494.5, 180.3],
                [5299.5, 1499.9, 178.6],
                [1015.2, 1485.5, 178.1],
                [770.5, 1504.6, 174.4],
                [630.0, 1482.9, 182.5],
                [484.5, 1385.4, 203.1],
                [434.6, 1261.1, 227.8],
                [426.3, 1152.1, 245.5],
                [421.6, 592.6, -89.5],
                [449.9, 509.3, -82.6],
                [517.0, 428.7, -67.4],
                [672.2, 363.6, -39.2],
                [793.1, 360.7, -20.5],
                [870.1, 381.1, -8.1],
                [971.3, 402.9, 0.3],
                [1113.0, 424.9, 4.1],
                [1486.8, 432.1, -1.0],
                [2261.4, 436.1, -1.9],
            ]

        self.avoid_pos = self.generate_trajectory_mm_to_m(inner_set_mm, self.traj_step_m)
        self.get_logger().info(f"Generated INNER trajectory points: {len(self.avoid_pos)}")

        self.outer_to_inner = self.build_lane_mapping(
            self.ref_pos,
            self.avoid_pos,
            lane_width=self.lane_width,
            l_max=0.30
        )

        self.inner_to_outer = self.build_lane_mapping(
            self.avoid_pos,
            self.ref_pos,
            lane_width=self.lane_width,
            l_max=0.30
        )

        self.get_logger().info(f"outer_to_inner size: {len(self.outer_to_inner)}")
        self.get_logger().info(f"inner_to_outer size: {len(self.inner_to_outer)}")

        self.current_ref_path = self.ref_pos
        self.current_lane_path = self.ref_pos

        self.get_logger().info(f"pose_topic={self.pose_topic}, cmd_topic={self.cmd_topic}")
        self.get_logger().info(
            f"traj_step_m={self.traj_step_m:.3f}, lookahead={self.lookahead_dist:.3f}"
        )
        self.get_logger().info(
            f"obstacle_pose_topic={self.obstacle_pose_topic} "
            f"obstacle_valid_topic={self.obstacle_valid_topic} "
            f"timeout={self.obstacle_timeout_s:.2f}s"
        )

        # =========================
        # 5) ROS2 定时器，替代 rospy.Rate + while
        # =========================
        self.timer = self.create_timer(self.timestep, self.timer_callback)

    # -------- file loader --------
    def load_points_from_txt(self, txt_path):
        with open(txt_path, 'r', encoding='utf-8') as f:
            s = f.read()

        pattern = r"\[\s*([-+]?\d+(?:\.\d+)?)\s*,\s*([-+]?\d+(?:\.\d+)?)\s*,\s*([-+]?\d+(?:\.\d+)?)\s*\]"
        matches = re.findall(pattern, s)
        pts = []
        for x_mm, y_mm, yaw_deg in matches:
            pts.append([float(x_mm), float(y_mm), float(yaw_deg)])
        if len(pts) < 2:
            raise ValueError("points_file 解析失败或点数太少")
        return pts

    # -------- callbacks --------
    def odom_cb(self, msg):
        self.now_vel[0] = msg.twist.twist.linear.x
        self.now_vel[1] = msg.twist.twist.angular.z

    def cb_obstacle_pose(self, msg):
        x = msg.pose.position.x
        y = msg.pose.position.y
        if self.mocap_unit_is_mm:
            x *= 0.001
            y *= 0.001
        self.obs_x = x
        self.obs_y = y
        self.last_obs_time = self.get_clock().now()

    def cb_obstacle_valid(self, msg):
        self.obstacle_is_valid = bool(msg.data)

    def obstacle_ok(self):
        if (not self.obstacle_is_valid) or (self.last_obs_time is None):
            return False
        dt = (self.get_clock().now() - self.last_obs_time).nanoseconds / 1e9
        if dt > self.obstacle_timeout_s:
            return False
        if self.obs_x is None or self.obs_y is None:
            return False
        return True

    def pose_cb(self, msg):
        x = msg.pose.position.x
        y = msg.pose.position.y
        if self.mocap_unit_is_mm:
            x *= 0.001
            y *= 0.001

        q = (
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w
        )
        yaw = wrap_to_pi(euler_from_quaternion(q)[2])
        yaw_deg = math.degrees(yaw)

        self.car_pos = [x, y, yaw_deg]
        self.have_pose = True
        self.last_pose_time = self.get_clock().now()

        # ===== leader 速度/弧长 发布 =====
        if self.enable_leader_pub:
            now = self.get_clock().now()

            if self._prev_pose_xy is None:
                self._prev_pose_xy = (x, y)
                self._prev_pose_t = now
            else:
                dt = (now - self._prev_pose_t).nanoseconds / 1e9
                dx = x - self._prev_pose_xy[0]
                dy = y - self._prev_pose_xy[1]
                ds = math.hypot(dx, dy)

                if dt > 1e-6 and ds < self.ds_jump_thresh_m:
                    v_raw = ds / dt
                    self._s_acc += ds
                    self._v_filt = (1.0 - self.v_lpf_alpha) * self._v_filt + self.v_lpf_alpha * v_raw

                self._prev_pose_xy = (x, y)
                self._prev_pose_t = now

            v_pub = max(0.0, min(self._v_filt, self.leader_speed_max))
            self.leader_speed_pub.publish(Float32(data=float(v_pub)))

            arr = Float32MultiArray()
            arr.data = [float(self._s_acc), float(x), float(y), float(yaw_deg), float(v_pub)]
            self.leader_traj_pub.publish(arr)

    # -------- trajectory tools --------
    def generate_trajectory_mm_to_m(self, point_set_mm, step_m):
        out = []
        for i in range(len(point_set_mm) - 1):
            x0_mm, y0_mm, yaw0 = point_set_mm[i]
            x1_mm, y1_mm, yaw1 = point_set_mm[i + 1]

            x0 = x0_mm * 0.001
            y0 = y0_mm * 0.001
            x1 = x1_mm * 0.001
            y1 = y1_mm * 0.001

            dist = math.hypot(x1 - x0, y1 - y0)
            n = max(1, int(dist / max(1e-6, step_m)))

            for k in range(n):
                r = float(k) / float(n)
                x = x0 + r * (x1 - x0)
                y = y0 + r * (y1 - y0)
                yaw = yaw0 + r * (yaw1 - yaw0)
                out.append([x, y, yaw])

        x_last = point_set_mm[-1][0] * 0.001
        y_last = point_set_mm[-1][1] * 0.001
        yaw_last = point_set_mm[-1][2]
        out.append([x_last, y_last, yaw_last])
        return out

    def find_nearest_ref_index(self, path, x, y):
        min_dist = None
        min_idx = 0
        for i, p in enumerate(path):
            dx = p[0] - x
            dy = p[1] - y
            d = math.hypot(dx, dy)
            if min_dist is None or d < min_dist:
                min_dist = d
                min_idx = i
        return min_idx, min_dist if min_dist is not None else 0.0

    def find_lookahead_index(self, path, nearest_idx, lookahead_dist):
        x0, y0, _ = path[nearest_idx]
        for i in range(nearest_idx, len(path)):
            x, y, _ = path[i]
            if math.hypot(x - x0, y - y0) >= lookahead_dist:
                return i
        return len(path) - 1

    def publish_state_and_target(self, target_idx):
        s = Float32MultiArray()
        s.data = [self.car_pos[0], self.car_pos[1], self.car_pos[2]]
        self.state_pub.publish(s)

        t = Int32()
        t.data = target_idx
        self.target_pub.publish(t)

    def stop_robot(self):
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0

        # ROS2 里不再像 ROS1 那样循环发布多次也能写，但先保留兼容思路
        for _ in range(5):
            self.cmd_pub.publish(cmd)

    def publish_current_ref_path(self):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"

        for pt in self.current_ref_path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = pt[0]
            pose.pose.position.y = pt[1]
            pose.pose.position.z = 0.0
            msg.poses.append(pose)

        self.ref_path_pub.publish(msg)

    def find_closest_point(self, path, x, y, last_idx=0, search_window=30):
        if len(path) == 0:
            return -1

        start = max(0, last_idx - search_window)
        end = min(len(path), last_idx + search_window + 1)

        best_idx = start
        best_dist = float("inf")

        for i in range(start, end):
            dx = path[i][0] - x
            dy = path[i][1] - y
            dist2 = dx * dx + dy * dy

            if dist2 < best_dist:
                best_dist = dist2
                best_idx = i

        return best_idx

    def find_corresponding_point_by_normal(self, src_path, dst_path, src_idx, lane_width, l_max=0.30):
        if src_idx < 0 or src_idx >= len(src_path):
            return -1

        px, py, pyaw_deg = src_path[src_idx]
        pyaw = math.radians(pyaw_deg)

        tx = math.cos(pyaw)
        ty = math.sin(pyaw)
        nx = -math.sin(pyaw)
        ny = math.cos(pyaw)

        best_j = -1
        best_cost = float("inf")

        for j in range(len(dst_path)):
            qx, qy, _ = dst_path[j]

            dx = qx - px
            dy = qy - py

            l = dx * tx + dy * ty
            d = dx * nx + dy * ny

            if abs(l) > l_max:
                continue

            cost = 2.0 * abs(abs(d) - lane_width) + 1.0 * abs(l)

            if cost < best_cost:
                best_cost = cost
                best_j = j

        return best_j

    def build_lane_mapping(self, src_path, dst_path, lane_width, l_max=0.30):
        mapping = []

        for i in range(len(src_path)):
            j = self.find_corresponding_point_by_normal(
                src_path, dst_path, i, lane_width, l_max
            )
            mapping.append(j)

        return mapping

    def find_forward_index_by_distance(self, path, start_idx, forward_dist):
        if start_idx < 0 or start_idx >= len(path):
            return -1

        dist_sum = 0.0
        idx = start_idx

        while idx < len(path) - 1:
            x0, y0, _ = path[idx]
            x1, y1, _ = path[idx + 1]

            dist_sum += math.hypot(x1 - x0, y1 - y0)

            if dist_sum >= forward_dist:
                return idx + 1

            idx += 1

        return len(path) - 1

    def generate_lane_change_path(self, x0, y0, yaw0_deg, x1, y1, yaw1_deg, num_points=50):
        yaw0 = math.radians(yaw0_deg)
        yaw1 = math.radians(yaw1_deg)

        dist = math.hypot(x1 - x0, y1 - y0)

        L0 = 0.6 * dist
        L1 = 0.6 * dist

        p0x, p0y = x0, y0
        p1x = x0 + L0 * math.cos(yaw0)
        p1y = y0 + L0 * math.sin(yaw0)
        p2x = x1 - L1 * math.cos(yaw1)
        p2y = y1 - L1 * math.sin(yaw1)
        p3x, p3y = x1, y1

        path = []

        for k in range(num_points):
            u = k / float(num_points - 1)
            one_u = 1.0 - u

            x = (one_u ** 3) * p0x \
                + 3 * (one_u ** 2) * u * p1x \
                + 3 * one_u * (u ** 2) * p2x \
                + (u ** 3) * p3x

            y = (one_u ** 3) * p0y \
                + 3 * (one_u ** 2) * u * p1y \
                + 3 * one_u * (u ** 2) * p2y \
                + (u ** 3) * p3y

            path.append([x, y, 0.0])

        for i in range(len(path) - 1):
            dx = path[i + 1][0] - path[i][0]
            dy = path[i + 1][1] - path[i][1]
            path[i][2] = math.degrees(math.atan2(dy, dx))

        if len(path) >= 1:
            path[0][2] = yaw0_deg
            path[-1][2] = yaw1_deg

        return path

    def project_point_to_path(self, path, px, py):
        if path is None or len(path) == 0:
            return -1, 1e9

        best_idx = -1
        best_dist = 1e9

        for i, pt in enumerate(path):
            x, y = pt[0], pt[1]
            d = math.hypot(x - px, y - py)
            if d < best_dist:
                best_dist = d
                best_idx = i

        return best_idx, best_dist

    def is_obstacle_blocking_lane(self, path, ego_idx, obs_x, obs_y,
                                  check_dist=0.8, lane_block_thresh=0.15):
        if path is None or len(path) < 2:
            return False
        if ego_idx < 0 or ego_idx >= len(path):
            return False

        ego_x, ego_y, ego_yaw_deg = self.get_ego_pose()
        ego_yaw = math.radians(ego_yaw_deg)

        dx = obs_x - ego_x
        dy = obs_y - ego_y

        longi = dx * math.cos(ego_yaw) + dy * math.sin(ego_yaw)
        lateral = -dx * math.sin(ego_yaw) + dy * math.cos(ego_yaw)

        if longi < 0.0 or longi > check_dist:
            return False

        obs_idx, obs_dist = self.project_point_to_path(path, obs_x, obs_y)
        if obs_idx < 0:
            return False

        if obs_dist > lane_block_thresh:
            return False

        ds = (obs_idx - ego_idx) * self.traj_step_m

        # ROS2 暂时先不做 throttle，后续可自己加
        self.get_logger().info(
            f"block_check: ego_idx={ego_idx} obs_idx={obs_idx} "
            f"ds={ds:.3f} longi={longi:.3f} lateral={lateral:.3f} obs_dist={obs_dist:.3f}"
        )

        if ds < -0.05:
            return False
        if ds > check_dist + 0.10:
            return False

        return True

    def is_path_safe(self, path, obs_x, obs_y, safe_dist=0.20):
        for pt in path:
            dx = pt[0] - obs_x
            dy = pt[1] - obs_y
            d = math.hypot(dx, dy)
            if d < safe_dist:
                return False
        return True

    def get_ego_pose(self):
        ego_x = self.car_pos[0]
        ego_y = self.car_pos[1]
        ego_yaw_deg = self.car_pos[2]
        return ego_x, ego_y, ego_yaw_deg

    def should_return_home_lane(self):
        if self.current_lane_name == self.home_lane_name:
            return False

        now = self.get_clock().now()

        if self.obstacle_ok():
            ego_x, ego_y, ego_yaw_deg = self.get_ego_pose()
            ego_yaw = math.radians(ego_yaw_deg)

            dx = self.obs_x - ego_x
            dy = self.obs_y - ego_y

            longi = dx * math.cos(ego_yaw) + dy * math.sin(ego_yaw)

            self.get_logger().info(
                f"return_check: lane={self.current_lane_name} longi={longi:.3f}"
            )

            if longi < -0.20:
                return True
            return False

        if self.stabilize_start_time is not None:
            stabilize_elapsed = (now - self.stabilize_start_time).nanoseconds / 1e9
            if stabilize_elapsed >= self.return_after_obstacle_lost_s:
                self.get_logger().info("return_check: obstacle lost, allow return")
                return True

        return False

    # -------- avoid obstacle core --------
    def update_planner_state(self):
        ego_x, ego_y, ego_yaw = self.get_ego_pose()

        if self.drive_state == self.LANE_KEEP:
            if self.current_lane_name == "outer":
                self.current_ref_path = self.ref_pos
                lane_map = self.outer_to_inner
                target_lane_name = "inner"
                target_lane_path = self.avoid_pos

                ego_idx = self.find_closest_point(self.current_ref_path, ego_x, ego_y, self.last_outer_idx)
                self.last_outer_idx = ego_idx
            else:
                self.current_ref_path = self.avoid_pos
                lane_map = self.inner_to_outer
                target_lane_name = "outer"
                target_lane_path = self.ref_pos

                ego_idx = self.find_closest_point(self.current_ref_path, ego_x, ego_y, self.last_inner_idx)
                self.last_inner_idx = ego_idx

            if self.current_ref_path is None or len(self.current_ref_path) < 2:
                return

            blocked = False
            if self.obstacle_ok():
                blocked = self.is_obstacle_blocking_lane(
                    self.current_ref_path,
                    ego_idx,
                    self.obs_x,
                    self.obs_y,
                    check_dist=self.block_check_dist,
                    lane_block_thresh=self.block_lane_thresh
                )

            want_return_home = False
            if (self.current_lane_name != self.home_lane_name) and self.should_return_home_lane():
                want_return_home = True
                target_lane_name = self.home_lane_name
                target_lane_path = self.ref_pos if self.home_lane_name == "outer" else self.avoid_pos
                lane_map = self.inner_to_outer if self.current_lane_name == "inner" else self.outer_to_inner

            if not blocked and not want_return_home:
                return

            if ego_idx < 0 or ego_idx >= len(lane_map):
                self.get_logger().warn(f"No lane mapping for ego_idx={ego_idx}")
                return

            idx_on_target_lane = lane_map[ego_idx]
            if idx_on_target_lane < 0 or idx_on_target_lane >= len(target_lane_path):
                self.get_logger().warn(f"Mapped target index invalid: {idx_on_target_lane}")
                return

            merge_forward_pts = int(round(self.merge_forward_dist / max(self.traj_step_m, 1e-6)))
            idx_merge = min(idx_on_target_lane + merge_forward_pts, len(target_lane_path) - 1)

            target_x = target_lane_path[idx_merge][0]
            target_y = target_lane_path[idx_merge][1]
            target_yaw = target_lane_path[idx_merge][2]

            candidate_path = self.generate_lane_change_path(
                ego_x, ego_y, ego_yaw,
                target_x, target_y, target_yaw,
                num_points=50
            )

            if candidate_path is None or len(candidate_path) < 2:
                self.get_logger().warn("Failed to generate lane change path.")
                return

            safe = True
            if self.obstacle_ok():
                ego_x, ego_y, ego_yaw_deg = self.get_ego_pose()
                ego_yaw = math.radians(ego_yaw_deg)

                dx = self.obs_x - ego_x
                dy = self.obs_y - ego_y
                longi = dx * math.cos(ego_yaw) + dy * math.sin(ego_yaw)

                if longi > -0.1:
                    safe = self.is_path_safe(candidate_path, self.obs_x, self.obs_y, safe_dist=self.path_safe_dist)

            if not safe:
                self.get_logger().warn("Candidate path not safe.")
                return

            self.lane_change_path = candidate_path
            self.current_ref_path = self.lane_change_path
            self.target_lane_name = target_lane_name
            self.target_lane_path = target_lane_path
            self.drive_state = self.LANE_CHANGE

            if want_return_home:
                self.get_logger().warn(
                    f"Start return lane: {self.current_lane_name} -> {self.target_lane_name}"
                )
            else:
                self.get_logger().warn(
                    f"Obstacle detected, start lane change: {self.current_lane_name} -> {self.target_lane_name}"
                )

            return

        elif self.drive_state == self.LANE_CHANGE:
            self.current_ref_path = self.lane_change_path

            if self.current_ref_path is None or len(self.current_ref_path) < 2:
                self.get_logger().warn("Lane change path invalid, fallback to LANE_KEEP")
                self.drive_state = self.LANE_KEEP
                return

            ego_idx = self.find_closest_point(self.current_ref_path, ego_x, ego_y, self.last_lc_idx)
            self.last_lc_idx = ego_idx

            if ego_idx >= len(self.current_ref_path) - 8:
                self.current_lane_name = self.target_lane_name
                self.current_lane_path = self.target_lane_path
                self.current_ref_path = self.current_lane_path
                self.drive_state = self.LANE_STABILIZE
                self.stabilize_start_time = self.get_clock().now()

                new_idx = self.find_nearest_ref_index(self.current_lane_path, ego_x, ego_y)[0]
                if self.current_lane_name == "outer":
                    self.last_outer_idx = new_idx
                else:
                    self.last_inner_idx = new_idx

                self.get_logger().warn(
                    f"Lane change finished, enter stabilize on {self.current_lane_name}"
                )
                return

        elif self.drive_state == self.LANE_STABILIZE:
            self.current_ref_path = self.current_lane_path

            curr_idx = self.find_nearest_ref_index(self.current_lane_path, ego_x, ego_y)[0]
            if self.current_lane_name == "outer":
                self.last_outer_idx = curr_idx
            else:
                self.last_inner_idx = curr_idx

            if self.stabilize_start_time is None:
                self.stabilize_start_time = self.get_clock().now()

            stabilize_elapsed = (self.get_clock().now() - self.stabilize_start_time).nanoseconds / 1e9

            if stabilize_elapsed < self.stabilize_time_s:
                return

            if self.current_lane_name == self.home_lane_name:
                self.drive_state = self.LANE_KEEP
                self.get_logger().info(f"Back to LANE_KEEP on {self.current_lane_name}")
                return

            if self.should_return_home_lane():
                self.get_logger().info("Trigger return to home lane")
                self.drive_state = self.LANE_KEEP
                return

            return

    # -------- main control --------
    def control_once(self):
        if not self.have_pose:
            self.stop_robot()
            return

        x, y, yaw_deg = self.car_pos[0], self.car_pos[1], self.car_pos[2]

        path = self.current_ref_path
        if path is None or len(path) < 2:
            self.stop_robot()
            return

        if self.drive_state == self.LANE_CHANGE:
            nearest_idx = self.find_closest_point(path, x, y, self.last_lc_idx, search_window=10)
            self.last_lc_idx = nearest_idx
        elif self.current_lane_name == "outer":
            nearest_idx = self.find_closest_point(path, x, y, self.last_outer_idx, search_window=10)
            self.last_outer_idx = nearest_idx
        else:
            nearest_idx = self.find_closest_point(path, x, y, self.last_inner_idx, search_window=10)
            self.last_inner_idx = nearest_idx

        ref_nx, ref_ny, _ = path[nearest_idx]
        nearest_dist = math.hypot(ref_nx - x, ref_ny - y)

        lookahead = self.lookahead_dist
        if self.drive_state == self.LANE_CHANGE:
            lookahead = 0.10

        target_idx = self.find_lookahead_index(path, nearest_idx, lookahead)
        self.publish_state_and_target(target_idx)

        ref_x, ref_y, _ = path[target_idx]

        theta = radians(yaw_deg)
        dx = ref_x - x
        dy = ref_y - y
        ex = dx * cos(theta) + dy * sin(theta)
        ey = -dx * sin(theta) + dy * cos(theta)

        distance = sqrt(ex * ex + ey * ey)
        angle_error = atan2(ey, ex)
        angle_error = wrap_to_pi(angle_error + self.yaw_bias)

        if target_idx >= len(path) - 2 and distance < self.goal_tolerance:
            if self.drive_state == self.LANE_CHANGE:
                self.get_logger().info("Lane change path reached end.")
                return
            elif self.current_lane_name == "inner":
                self.get_logger().info("Inner lane target reached end. Stop.")
                self.stop_robot()
                return

        now_t = self.get_clock().now().nanoseconds / 1e9
        v_des = self.linear_pid.update(distance, now_t)
        w_des = self.angular_pid.update(angle_error, now_t)

        if abs(v_des) < 1e-4:
            delta = 0.0
        else:
            delta = atan2(w_des * self.L, v_des)

        if delta > self.max_steer_rad:
            delta = self.max_steer_rad
        if delta < -self.max_steer_rad:
            delta = -self.max_steer_rad

        max_delta_change = radians(8.0)
        dd = delta - self.last_delta
        if abs(dd) > max_delta_change:
            delta = self.last_delta + max_delta_change * (1.0 if dd > 0 else -1.0)
        self.last_delta = delta

        cmd = Twist()
        cmd.linear.x = v_des
        cmd.angular.z = delta if self.twist_use_steer_angle else w_des
        self.cmd_pub.publish(cmd)

    # -------- ROS2 timer callback --------
    def timer_callback(self):
        if not self.autostart:
            self.stop_robot()
            return

        self.update_planner_state()
        self.publish_current_ref_path()
        self.control_once()

        self.get_logger().info(
            f"drive_state={self.drive_state} "
            f"current_lane={self.current_lane_name} "
            f"ref_len={len(self.current_ref_path)} "
            f"obstacle_valid={self.obstacle_ok()}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = CarTrajectoryFollower()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
