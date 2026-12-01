#!/usr/bin/env python3
"""Mirror the sorting bench visuals in RViz without changing MoveIt collision objects."""

import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros_gz_interfaces.msg import LogicalCameraImage
from scipy.spatial.transform import Rotation
from visualization_msgs.msg import Marker, MarkerArray


def sdf_pose(element):
    values = list(map(float, element.findtext("pose", "0 0 0 0 0 0").split()))
    return values[:3], Rotation.from_euler("xyz", values[3:])


def compose(parent, child):
    origin, orientation = parent
    offset, rotation = child
    return origin + orientation.apply(offset), orientation * rotation


def set_pose(marker, pose):
    position, rotation = pose
    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, position)
    q = marker.pose.orientation
    q.x, q.y, q.z, q.w = map(float, rotation.as_quat())


class BenchMarkers(Node):
    def __init__(self):
        super().__init__("sorting_bench_markers")
        world = self.declare_parameter("world_file", "").value
        self.output = self.create_publisher(
            MarkerArray, "/sorting_bench/rviz_geometry",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.fixed = []
        self.cartons = {}
        for model in ET.parse(world).findall("world/model"):
            name = model.attrib["name"]
            for link in model.findall("link"):
                for visual in link.findall("visual"):
                    marker = self.read_visual(name, visual)
                    if marker is None:
                        continue
                    offset = compose(sdf_pose(link), sdf_pose(visual))
                    if name.startswith("box_"):
                        self.cartons[name] = (marker, offset)
                    elif model.findtext("static") == "true":
                        set_pose(marker, compose(sdf_pose(model), offset))
                        self.fixed.append(marker)

        self.output.publish(MarkerArray(markers=self.fixed))
        self.create_subscription(
            LogicalCameraImage, "/sorting_bench/carton_scene", self.update_cartons,
            qos_profile_sensor_data,
        )

    @staticmethod
    def read_visual(model, visual):
        size = visual.findtext("geometry/box/size")
        if size is None:
            return None
        marker = Marker(ns=f"{model}/{visual.attrib['name']}", type=Marker.CUBE, action=Marker.ADD)
        marker.header.frame_id = "world"
        marker.scale.x, marker.scale.y, marker.scale.z = map(float, size.split())
        color = visual.findtext("material/diffuse", "0.7 0.7 0.7 1")
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = map(float, color.split())
        return marker

    def update_cartons(self, message):
        # The logical camera reports each model relative to its own pose.
        # Compose the full quaternion so RViz also follows tilted, lifted boxes.
        p, q = message.pose.position, message.pose.orientation
        camera = ((p.x, p.y, p.z), Rotation.from_quat((q.x, q.y, q.z, q.w)))
        observed = {model.name: model.pose for model in message.model}
        markers = list(self.fixed)
        for name, (marker, offset) in self.cartons.items():
            if name in observed:
                p, q = observed[name].position, observed[name].orientation
                relative = ((p.x, p.y, p.z), Rotation.from_quat((q.x, q.y, q.z, q.w)))
                set_pose(marker, compose(compose(camera, relative), offset))
                marker.action = Marker.ADD
            else:
                marker.action = Marker.DELETE
            markers.append(marker)
        self.output.publish(MarkerArray(markers=markers))


def main():
    rclpy.init()
    node = BenchMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
