#!/usr/bin/env python3
"""Publish tracked ARS548 objects as RViz markers in the radar frame."""

from math import cos, sin

import rclpy
from rclpy.node import Node

from ars548_messages.msg import ObjectList
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


class ObjectMarkersNode(Node):
    """Convert ObjectList messages to boxes, velocity arrows, and labels."""

    def __init__(self) -> None:
        super().__init__('ars548_object_markers')

        self.declare_parameter('object_topic', '/ObjectList')
        self.declare_parameter('marker_topic', '/radar/bev_markers')
        self.declare_parameter('min_existence_probability', 60.0)
        self.declare_parameter('default_object_height', 1.2)
        self.declare_parameter('min_object_length', 0.4)
        self.declare_parameter('min_object_width', 0.3)
        self.declare_parameter('velocity_scale', 1.0)
        self.declare_parameter('marker_lifetime_sec', 0.25)

        object_topic = self.get_parameter('object_topic').value
        marker_topic = self.get_parameter('marker_topic').value
        self._min_probability = float(
            self.get_parameter('min_existence_probability').value)
        self._default_height = float(
            self.get_parameter('default_object_height').value)
        self._min_length = float(self.get_parameter('min_object_length').value)
        self._min_width = float(self.get_parameter('min_object_width').value)
        self._velocity_scale = float(self.get_parameter('velocity_scale').value)
        self._lifetime_sec = float(self.get_parameter('marker_lifetime_sec').value)

        self._publisher = self.create_publisher(MarkerArray, marker_topic, 10)
        self._subscription = self.create_subscription(
            ObjectList, object_topic, self._object_list_callback, 10)
        self.get_logger().info(
            f'Listening on {object_topic}; publishing RViz markers on {marker_topic}.')

    def _object_list_callback(self, message: ObjectList) -> None:
        markers = MarkerArray()
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        markers.markers.append(delete_all)

        count = min(message.objectlist_numofobjects, len(message.objectlist_objects))
        for index, obj in enumerate(message.objectlist_objects[:count]):
            if obj.u_position_invalidflags != 0:
                continue
            if obj.u_existence_probability < self._min_probability:
                continue

            markers.markers.extend(self._object_markers(message, obj, index))

        self._publisher.publish(markers)

    def _object_markers(self, message: ObjectList, obj, index: int):
        frame_id = message.header.frame_id or 'ARS_548'
        namespace = 'ars548_objects'
        base_id = index * 3
        lifetime = self._marker_lifetime()

        length = max(float(obj.u_shape_length_edge_mean), self._min_length)
        width = max(float(obj.u_shape_width_edge_mean), self._min_width)
        yaw = float(obj.u_position_orientation)

        box = Marker()
        box.header = message.header
        box.header.frame_id = frame_id
        box.ns = namespace
        box.id = base_id
        box.type = Marker.CUBE
        box.action = Marker.ADD
        box.pose.position.x = float(obj.u_position_x)
        box.pose.position.y = float(obj.u_position_y)
        box.pose.position.z = float(obj.u_position_z)
        box.pose.orientation.z = sin(yaw * 0.5)
        box.pose.orientation.w = cos(yaw * 0.5)
        box.scale.x = length
        box.scale.y = width
        box.scale.z = self._default_height
        box.color.r = 1.0
        box.color.g = 0.05
        box.color.b = 0.05
        box.color.a = 0.65
        box.lifetime = lifetime

        arrow = Marker()
        arrow.header = message.header
        arrow.header.frame_id = frame_id
        arrow.ns = namespace
        arrow.id = base_id + 1
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        start = Point()
        start.x = float(obj.u_position_x)
        start.y = float(obj.u_position_y)
        start.z = float(obj.u_position_z) + self._default_height * 0.5
        end = Point()
        end.x = start.x + float(obj.f_dynamics_relvel_x) * self._velocity_scale
        end.y = start.y + float(obj.f_dynamics_relvel_y) * self._velocity_scale
        end.z = start.z
        arrow.points = [start, end]
        arrow.scale.x = 0.08
        arrow.scale.y = 0.16
        arrow.scale.z = 0.20
        arrow.color.r = 1.0
        arrow.color.g = 0.85
        arrow.color.b = 0.0
        arrow.color.a = 1.0
        arrow.lifetime = lifetime

        speed = (float(obj.f_dynamics_relvel_x) ** 2 +
                 float(obj.f_dynamics_relvel_y) ** 2) ** 0.5
        label = Marker()
        label.header = message.header
        label.header.frame_id = frame_id
        label.ns = namespace
        label.id = base_id + 2
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = float(obj.u_position_x)
        label.pose.position.y = float(obj.u_position_y)
        label.pose.position.z = float(obj.u_position_z) + self._default_height + 0.25
        label.pose.orientation.w = 1.0
        label.scale.z = 0.45
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0
        label.text = (
            f'ID {obj.u_id}  v={speed:.1f} m/s\\n'
            f'p={obj.u_existence_probability:.0f}%')
        label.lifetime = lifetime

        return [box, arrow, label]

    def _marker_lifetime(self):
        seconds = int(self._lifetime_sec)
        nanoseconds = int((self._lifetime_sec - seconds) * 1_000_000_000)
        lifetime = rclpy.duration.Duration(seconds=seconds, nanoseconds=nanoseconds)
        return lifetime.to_msg()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObjectMarkersNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
