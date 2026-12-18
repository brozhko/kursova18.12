"""Побудова повідомлень для RViz2: шлях і маркери контрольних точок."""
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray

COLOR_DONE = (0.1, 0.9, 0.2)
COLOR_CURRENT = (1.0, 0.85, 0.0)
COLOR_PENDING = (0.2, 0.6, 1.0)


def build_path_msg(points, altitude: float, stamp, frame_id: str = 'map') -> Path:
    msg = Path()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    for px, py in points:
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = px, py, altitude
        msg.poses.append(ps)
    return msg


def build_waypoint_markers(
    targets, target_idx: int, altitude: float, stamp, frame_id: str = 'map'
) -> MarkerArray:
    arr = MarkerArray()
    for idx, (wx, wy) in enumerate(targets):
        sphere = Marker()
        sphere.header.stamp = stamp
        sphere.header.frame_id = frame_id
        sphere.ns = 'waypoints'
        sphere.id = idx
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = wx
        sphere.pose.position.y = wy
        sphere.pose.position.z = altitude
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.30
        sphere.color.a = 0.9
        if idx < target_idx:
            rgb = COLOR_DONE
        elif idx == target_idx:
            rgb = COLOR_CURRENT
        else:
            rgb = COLOR_PENDING
        sphere.color.r, sphere.color.g, sphere.color.b = rgb
        arr.markers.append(sphere)

        label = Marker()
        label.header = sphere.header
        label.ns = 'waypoint_labels'
        label.id = 100 + idx
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = wx
        label.pose.position.y = wy
        label.pose.position.z = altitude + 0.45
        label.pose.orientation.w = 1.0
        label.scale.z = 0.35
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        label.text = f'P{idx + 1}'
        arr.markers.append(label)
    return arr
