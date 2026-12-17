import math
import time

from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from uav_obstacle_avoidance.metrics_logger import MetricsLogger
from uav_obstacle_avoidance.occupancy_map import OccupancyMapProcessor
from uav_obstacle_avoidance.path_follower import VelocityPathFollower
from uav_obstacle_avoidance.path_smoother import PathSmoother
from uav_obstacle_avoidance.planners import create_planner
from uav_obstacle_avoidance.safety_monitor import SafetyMonitor
from visualization_msgs.msg import Marker, MarkerArray


class R02MissionNode(Node):
    def __init__(self):
        super().__init__('r02_mission_node')
        self.declare_parameter('scenario_name', 'T3_static')
        self.declare_parameter('waypoints_dx', [5.2, 7.8, 8.2, 5.8, 4.0])
        self.declare_parameter('waypoints_dy', [-0.1, 0.8, -0.4, -1.1, 0.2])
        self.declare_parameter('offset_sign', -1.0)
        self.declare_parameter('flight_altitude', 1.5)
        self.declare_parameter('grid_resolution', 0.2)
        self.declare_parameter('map_width_m', 30.0)
        self.declare_parameter('map_height_m', 30.0)
        self.declare_parameter('safety_margin', 0.7)
        self.declare_parameter('planner_algorithm', 'weighted_a_star')
        self.declare_parameter('planner_connectivity', 8)
        self.declare_parameter('planner_heuristic', 'diagonal')
        self.declare_parameter('heuristic_weight', 1.5)
        self.declare_parameter('max_speed', 0.6)
        self.declare_parameter('waypoint_tolerance', 0.20)
        self.declare_parameter('smoothing_mode', 'until_converged')
        self.declare_parameter('lidar_stop_distance_m', 0.50)
        self.declare_parameter('replan_hover_s', 0.5)
        self.declare_parameter('sensor_timeout_s', 5.0)
        self.declare_parameter('takeoff_timeout_s', 30.0)
        self.declare_parameter('segment_timeout_s', 60.0)
        self.declare_parameter('no_path_timeout_s', 5.0)
        self.declare_parameter('mission_timeout_s', 240.0)
        self.declare_parameter('preflight_timeout_s', 35.0)
        self.declare_parameter('critical_distance_m', 0.30)
        self.declare_parameter('max_service_failures', 20)
        self.declare_parameter('preflight_only', False)
        self.declare_parameter('results_dir', 'results')

        self.scenario = str(self.get_parameter('scenario_name').value)
        self.dx_list = list(self.get_parameter('waypoints_dx').value)
        self.dy_list = list(self.get_parameter('waypoints_dy').value)
        self.offset_sign = float(self.get_parameter('offset_sign').value)
        self.alt = float(self.get_parameter('flight_altitude').value)
        self.smooth_mode = str(self.get_parameter('smoothing_mode').value)
        self.lidar_stop_dist = float(self.get_parameter('lidar_stop_distance_m').value)
        self.replan_hover_s = float(self.get_parameter('replan_hover_s').value)
        self.preflight_timeout_s = float(self.get_parameter('preflight_timeout_s').value)
        self.preflight_only = bool(self.get_parameter('preflight_only').value)

        self.grid_map = OccupancyMapProcessor(
            resolution=float(self.get_parameter('grid_resolution').value),
            width_m=float(self.get_parameter('map_width_m').value),
            height_m=float(self.get_parameter('map_height_m').value),
            safety_margin=float(self.get_parameter('safety_margin').value),
        )
        self.planner = create_planner(
            algorithm=str(self.get_parameter('planner_algorithm').value),
            heuristic_weight=float(self.get_parameter('heuristic_weight').value),
            connectivity=int(self.get_parameter('planner_connectivity').value),
            heuristic=str(self.get_parameter('planner_heuristic').value),
        )
        self.smoother = PathSmoother(self.smooth_mode)
        self.follower = VelocityPathFollower(
            max_speed=float(self.get_parameter('max_speed').value),
            waypoint_tolerance=float(self.get_parameter('waypoint_tolerance').value),
        )
        self.safety = SafetyMonitor(
            sensor_timeout_s=float(self.get_parameter('sensor_timeout_s').value),
            no_path_timeout_s=float(self.get_parameter('no_path_timeout_s').value),
            mission_timeout_s=float(self.get_parameter('mission_timeout_s').value),
            critical_distance_m=float(self.get_parameter('critical_distance_m').value),
            takeoff_timeout_s=float(self.get_parameter('takeoff_timeout_s').value),
            segment_timeout_s=float(self.get_parameter('segment_timeout_s').value),
            max_service_failures=int(self.get_parameter('max_service_failures').value),
        )
        self.metrics = MetricsLogger(str(self.get_parameter('results_dir').value))

        self.x, self.y, self.z, self.yaw = 0.0, 0.0, 0.0, 0.0
        self.start_xy = None
        self.targets = []
        self.target_idx = 0
        self.fcu_state = State()
        self.node_start_t = time.time()
        self.last_pose_t, self.last_scan_t = 0.0, 0.0
        self.mission_start_t = None
        self.takeoff_start_t = None
        self.segment_start_t = None
        self.leg_progress_m = 0.0
        self.prev_xy = None
        self.takeoff_sent = False
        self.path_found = True
        self.fsm_state = 'PREFLIGHT'
        self.cmd_tick = 0.0
        self.preflight_log_tick = 0.0
        self.replan_wait_until = 0.0
        self.last_min_scan = float('inf')
        self.last_scan_msg = None
        self.scan_count = 0
        self.service_failures = 0
        self.tf_ready = False
        self.mission_success = False
        self.mission_end_reason = ''
        self.summary_saved = False
        self.done = False
        self.actual_path_poses = []

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._broadcast_static_lidar_tf()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.pose_cb, qos)
        self.create_subscription(State, '/mavros/state', self.state_cb, 10)

        self.vel_pub = self.create_publisher(TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/planned_path', 10)
        self.actual_path_pub = self.create_publisher(Path, '/actual_path', 10)
        self.waypoints_pub = self.create_publisher(MarkerArray, '/mission_waypoints', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', 10)

        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.takeoff_cli = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')

        self.control_timer = self.create_timer(0.05, self.control_loop)
        self.map_timer = self.create_timer(1.0, self.publish_map)
        self.get_logger().info(
            f'Вузол R02 стартував | сценарій={self.scenario} | '
            f'згладжування={self.smooth_mode}'
        )

    def _broadcast_static_lidar_tf(self):
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = 'base_link'
        tf_msg.child_frame_id = 'lidar_link'
        tf_msg.transform.translation.x = 0.0
        tf_msg.transform.translation.y = 0.0
        tf_msg.transform.translation.z = 0.08
        tf_msg.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(tf_msg)

    def _on_mode_resp(self, mode_name: str, future):
        try:
            res = future.result()
            if res is not None and res.mode_sent:
                self.service_failures = 0
            else:
                self.service_failures += 1
                self.get_logger().warn(f'Сервіс set_mode({mode_name}) відхилив запит')
        except Exception as exc:
            self.service_failures += 1
            self.get_logger().error(f'Помилка сервісу set_mode({mode_name}): {exc}')

    def _on_cmd_resp(self, cmd_name: str, future):
        try:
            res = future.result()
            if res is not None and res.success:
                self.service_failures = 0
            else:
                self.service_failures += 1
                self.get_logger().warn(f'Сервіс {cmd_name} повернув відмову')
        except Exception as exc:
            self.service_failures += 1
            self.get_logger().error(f'Помилка сервісу {cmd_name}: {exc}')

    def state_cb(self, msg: State):
        self.fcu_state = msg

    def pose_cb(self, msg: PoseStamped):
        self.x, self.y, self.z = msg.pose.position.x, msg.pose.position.y, msg.pose.position.z
        q = msg.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.last_pose_t = time.time()

        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = 'map'
        tf_msg.child_frame_id = 'base_link'
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.translation.z = self.z
        tf_msg.transform.rotation = q
        self.tf_broadcaster.sendTransform(tf_msg)
        self.tf_ready = True

        if self.fsm_state in ('FOLLOWING', 'BLOCKED_REPLAN') and self.prev_xy is not None:
            step = math.hypot(self.x - self.prev_xy[0], self.y - self.prev_xy[1])
            self.metrics.actual_distance_m += step
            self.leg_progress_m += step
            if (not self.actual_path_poses or
                    math.hypot(self.x - self.actual_path_poses[-1].pose.position.x,
                               self.y - self.actual_path_poses[-1].pose.position.y) >= 0.10):
                ps = PoseStamped()
                ps.header.stamp = tf_msg.header.stamp
                ps.header.frame_id = 'map'
                ps.pose = msg.pose
                self.actual_path_poses.append(ps)
                actual_msg = Path()
                actual_msg.header = ps.header
                actual_msg.poses = self.actual_path_poses
                self.actual_path_pub.publish(actual_msg)
        self.prev_xy = (self.x, self.y)

    def scan_cb(self, msg: LaserScan):
        if self.last_pose_t <= 0.0:
            return
        self.last_scan_t = time.time()
        self.last_scan_msg = msg
        self.scan_count += 1
        do_raycast = (self.scan_count % 5 == 0)
        angle = msg.angle_min
        local_min = float('inf')
        in_flight = self.fsm_state in ('TAKEOFF', 'FOLLOWING', 'BLOCKED_REPLAN')
        for r in msg.ranges:
            if msg.range_min < r < msg.range_max and math.isfinite(r):
                if r < local_min:
                    local_min = r
                if in_flight and r < self.metrics.min_obstacle_dist_m:
                    self.metrics.min_obstacle_dist_m = r
                wx = self.x + r * math.cos(self.yaw + angle)
                wy = self.y + r * math.sin(self.yaw + angle)
                if do_raycast:
                    self.grid_map.mark_free_ray(self.x, self.y, wx, wy)
                self.grid_map.add_obstacle_point(wx, wy)
            angle += msg.angle_increment
        self.last_min_scan = local_min

    def publish_map(self):
        self.map_pub.publish(self.grid_map.to_occupancy_grid_msg(self.get_clock().now().to_msg()))
        if self.targets:
            self.publish_waypoint_markers()

    def publish_waypoint_markers(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for idx, (wx, wy) in enumerate(self.targets):
            sphere = Marker()
            sphere.header.stamp = stamp
            sphere.header.frame_id = 'map'
            sphere.ns = 'waypoints'
            sphere.id = idx
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = wx
            sphere.pose.position.y = wy
            sphere.pose.position.z = self.alt
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.30
            sphere.color.a = 0.9
            if idx < self.target_idx:
                sphere.color.r, sphere.color.g, sphere.color.b = 0.1, 0.9, 0.2
            elif idx == self.target_idx:
                sphere.color.r, sphere.color.g, sphere.color.b = 1.0, 0.85, 0.0
            else:
                sphere.color.r, sphere.color.g, sphere.color.b = 0.2, 0.6, 1.0
            arr.markers.append(sphere)

            label = Marker()
            label.header = sphere.header
            label.ns = 'waypoint_labels'
            label.id = 100 + idx
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = wx
            label.pose.position.y = wy
            label.pose.position.z = self.alt + 0.45
            label.pose.orientation.w = 1.0
            label.scale.z = 0.35
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f'P{idx + 1}'
            arr.markers.append(label)
        self.waypoints_pub.publish(arr)

    def publish_path(self, pts):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for px, py in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = px, py, self.alt
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def send_vel(self, vx: float, vy: float, vz: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = vx, vy, vz
        self.vel_pub.publish(msg)

    def plan_to_current_target(self, is_replan: bool) -> bool:
        goal = self.targets[self.target_idx]
        res = self.planner.plan(self.grid_map, (self.x, self.y), goal)
        self.path_found = res.success
        if not res.success:
            self.get_logger().warn(f'Шлях до точки P{self.target_idx + 1} не знайдено!')
            return False
        sm = self.smoother.smooth(self.grid_map, res.waypoints)
        self.follower.set_path(sm.waypoints)
        self.publish_path(sm.waypoints)
        self.metrics.record_plan(
            sm.length_m, res.planning_time_ms, res.expanded_cells,
            res.cardinal_steps, res.diagonal_steps, sm.turn_count, sm.iterations,
            is_replan=is_replan, target_idx=self.target_idx,
            leg_progress_m=self.leg_progress_m,
        )
        self.get_logger().info(
            f'[{"Перебудова" if is_replan else "План"} P{self.target_idx + 1}] '
            f'довжина={sm.length_m:.2f}м, клітин={res.expanded_cells}, '
            f'час={res.planning_time_ms:.2f}мс, ітерацій={sm.iterations}, '
            f'поворотів={sm.turn_count}'
        )
        return True

    def _save_summary_once(self):
        if self.summary_saved or self.preflight_only:
            return
        self.summary_saved = True
        elapsed = (time.time() - self.mission_start_t) if self.mission_start_t else 0.0
        summary = self.metrics.save_summary(
            self.scenario, self.smooth_mode, elapsed, self.mission_success
        )
        self.get_logger().info(f'Підсумок місії ({self.mission_end_reason}):\n{summary}')

    def begin_landing(self, success: bool, reason: str):
        self.send_vel(0.0, 0.0, 0.0)
        self.mission_success = success
        self.mission_end_reason = reason
        self.fsm_state = 'LANDING'
        self.cmd_tick = 0.0

    def control_loop(self):
        if self.done:
            return
        now = time.time()
        active = self.fsm_state in ('FOLLOWING', 'BLOCKED_REPLAN')
        ok, err_msg = self.safety.check(
            now=now,
            last_pose_t=self.last_pose_t,
            last_scan_t=self.last_scan_t,
            mission_start_t=self.mission_start_t,
            min_lidar_r=self.last_min_scan,
            path_found=self.path_found,
            armed=self.fcu_state.armed,
            active_flight=active,
            in_takeoff=(self.fsm_state == 'TAKEOFF'),
            takeoff_start_t=self.takeoff_start_t,
            segment_start_t=self.segment_start_t,
            service_failures=self.service_failures,
            tf_ready=self.tf_ready,
        )
        if not ok and self.fsm_state not in ('LANDING', 'COMPLETED'):
            self.get_logger().error(f'АВАРІЙНА ПОСАДКА: {err_msg}')
            self.begin_landing(False, err_msg)
            return

        if self.fsm_state == 'PREFLIGHT':
            ready_checks = {
                'FCU': self.fcu_state.connected,
                'Pose': self.last_pose_t > 0.0,
                'LiDAR': self.last_scan_t > 0.0,
                'TF': self.tf_ready,
                'set_mode': self.mode_cli.service_is_ready(),
                'arming': self.arm_cli.service_is_ready(),
                'takeoff': self.takeoff_cli.service_is_ready(),
            }
            if all(ready_checks.values()):
                self.start_xy = (self.x, self.y)
                self.targets = [
                    (
                        self.start_xy[0] + self.offset_sign * dx,
                        self.start_xy[1] + self.offset_sign * dy,
                    )
                    for dx, dy in zip(self.dx_list, self.dy_list)
                ]
                self.publish_map()
                pts_str = [(round(a, 2), round(b, 2)) for a, b in self.targets]
                self.get_logger().info(
                    f'PREFLIGHT OK | FCU={self.fcu_state.mode} | '
                    f'TF map->base_link->lidar_link OK | Точки R02: {pts_str}'
                )
                if self.preflight_only:
                    self.get_logger().info(
                        'Перевірка T1 пройдена: FCU, топіки, сервіси та TF працюють.'
                    )
                    self.fsm_state = 'COMPLETED'
                    self.done = True
                    return
                self.fsm_state = 'ARMING'
            else:
                if now - self.preflight_log_tick > 3.0:
                    self.preflight_log_tick = now
                    missing = [k for k, v in ready_checks.items() if not v]
                    self.get_logger().info(f'Чекаємо на готовність: {missing}')
                if (now - self.node_start_t) > self.preflight_timeout_s:
                    missing = [k for k, v in ready_checks.items() if not v]
                    self.get_logger().error(f'Не дочекались готовності: {missing}')
                    self.mission_success = False
                    self.mission_end_reason = f'Тайм-аут запуску: {missing}'
                    self._save_summary_once()
                    self.fsm_state = 'COMPLETED'
                    self.done = True

        elif self.fsm_state == 'ARMING' and now - self.cmd_tick > 2.0:
            self.cmd_tick = now
            if self.fcu_state.mode != 'GUIDED':
                req = SetMode.Request()
                req.custom_mode = 'GUIDED'
                fut = self.mode_cli.call_async(req)
                fut.add_done_callback(lambda f: self._on_mode_resp('GUIDED', f))
            elif not self.fcu_state.armed:
                req = CommandBool.Request()
                req.value = True
                fut = self.arm_cli.call_async(req)
                fut.add_done_callback(lambda f: self._on_cmd_resp('arming', f))
            elif not self.takeoff_sent:
                req = CommandTOL.Request()
                req.altitude = self.alt
                fut = self.takeoff_cli.call_async(req)
                fut.add_done_callback(lambda f: self._on_cmd_resp('takeoff', f))
                self.takeoff_sent = True
                self.mission_start_t = now
                self.takeoff_start_t = now
                self.fsm_state = 'TAKEOFF'
                self.get_logger().info(f'Зліт на висоту {self.alt} м...')

        elif self.fsm_state == 'TAKEOFF':
            if abs(self.z - self.alt) <= 0.20:
                self.segment_start_t = now
                self.leg_progress_m = 0.0
                if self.plan_to_current_target(is_replan=False):
                    self.fsm_state = 'FOLLOWING'
                else:
                    self.replan_wait_until = now + self.replan_hover_s
                    self.fsm_state = 'BLOCKED_REPLAN'

        elif self.fsm_state == 'FOLLOWING':
            if self.follower.is_path_blocked(self.grid_map, (self.x, self.y)):
                self.send_vel(0.0, 0.0, 0.0)
                self.get_logger().warn(
                    'На шляху зʼявилась перешкода — зупиняюсь і перебудовую маршрут...'
                )
                self.replan_wait_until = now + self.replan_hover_s
                self.fsm_state = 'BLOCKED_REPLAN'
                return

            vx, vy, vz, arrived = self.follower.compute_velocity(self.x, self.y, self.z, self.alt)
            if (not arrived and self.last_scan_msg is not None and
                    self.follower.is_lidar_blocked_ahead(
                        self.last_scan_msg.ranges,
                        self.last_scan_msg.angle_min,
                        self.last_scan_msg.angle_increment,
                        self.last_scan_msg.range_min,
                        self.last_scan_msg.range_max,
                        self.yaw, vx, vy, self.lidar_stop_dist,
                    )):
                self.send_vel(0.0, 0.0, 0.0)
                self.get_logger().warn(
                    f'LiDAR зафіксував перешкоду спереду (< {self.lidar_stop_dist:.2f} м), '
                    'зупиняюсь і перебудовую маршрут...'
                )
                self.replan_wait_until = now + self.replan_hover_s
                self.fsm_state = 'BLOCKED_REPLAN'
                return

            self.send_vel(vx, vy, vz)
            if arrived:
                self.send_vel(0.0, 0.0, 0.0)
                err = self.metrics.record_waypoint_error(
                    (self.x, self.y), self.targets[self.target_idx]
                )
                self.get_logger().info(f'Досягнуто P{self.target_idx + 1} (похибка={err:.3f} м)')
                self.target_idx += 1
                self.leg_progress_m = 0.0
                self.segment_start_t = now
                self.publish_waypoint_markers()
                if self.target_idx >= len(self.targets):
                    self.begin_landing(True, f'Усі {len(self.targets)} точок R02 пройдено')
                elif not self.plan_to_current_target(is_replan=False):
                    self.replan_wait_until = now + self.replan_hover_s
                    self.fsm_state = 'BLOCKED_REPLAN'

        elif self.fsm_state == 'BLOCKED_REPLAN':
            self.send_vel(0.0, 0.0, 0.0)
            if now < self.replan_wait_until:
                return
            if self.plan_to_current_target(is_replan=True):
                self.fsm_state = 'FOLLOWING'
            else:
                self.replan_wait_until = now + 0.25

        elif self.fsm_state == 'LANDING' and now - self.cmd_tick > 1.0:
            self.cmd_tick = now
            if not self.fcu_state.armed:
                self._save_summary_once()
                self.fsm_state = 'COMPLETED'
                self.done = True
                self.get_logger().info('Дрон сів, двигуни вимкнені. Місію завершено.')
            elif self.fcu_state.mode != 'LAND':
                req = SetMode.Request()
                req.custom_mode = 'LAND'
                fut = self.mode_cli.call_async(req)
                fut.add_done_callback(lambda f: self._on_mode_resp('LAND', f))
                self.get_logger().info('Починаю посадку...')


def main(args=None):
    rclpy.init(args=args)
    node = R02MissionNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        if not node.summary_saved and not node.preflight_only and node.mission_start_t is not None:
            node.mission_success = False
            node.mission_end_reason = 'Перервано користувачем'
            node._save_summary_once()
    finally:
        if rclpy.ok():
            node.send_vel(0.0, 0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
