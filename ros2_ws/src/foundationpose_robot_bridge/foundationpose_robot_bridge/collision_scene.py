import os

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from moveit_msgs.msg import CollisionObject
from rclpy.node import Node
from shape_msgs.msg import Mesh, MeshTriangle
from std_msgs.msg import Bool

from .pose_receiver import load_registry


def load_obj_mesh(path, scale):
    path = os.path.abspath(os.path.expanduser(os.path.expandvars(path)))
    if "$" in path or not os.path.isfile(path):
        raise FileNotFoundError(f"Collision mesh was not found: {path}")
    scale = [float(value) for value in scale]
    if len(scale) != 3:
        raise ValueError("mesh_scale must contain exactly three values")

    mesh = Mesh()
    with open(path, "r", encoding="utf-8", errors="replace") as stream:
        for line in stream:
            if line.startswith("v "):
                values = line.split()
                point = Point()
                point.x = float(values[1]) * scale[0]
                point.y = float(values[2]) * scale[1]
                point.z = float(values[3]) * scale[2]
                mesh.vertices.append(point)
            elif line.startswith("f "):
                indices = [int(value.split("/")[0]) - 1 for value in line.split()[1:]]
                for index in range(1, len(indices) - 1):
                    triangle = MeshTriangle()
                    triangle.vertex_indices = [indices[0], indices[index], indices[index + 1]]
                    mesh.triangles.append(triangle)
    if not mesh.vertices or not mesh.triangles:
        raise ValueError(f"Collision OBJ contains no usable geometry: {path}")
    return mesh


class CollisionScene(Node):
    def __init__(self):
        super().__init__("foundationpose_collision_scene")
        self.declare_parameter("object_registry", "")
        self.declare_parameter("collision_topic", "/collision_object")
        self.declare_parameter("remove_when_invalid", False)
        registry_path = self.get_parameter("object_registry").value
        if not registry_path:
            raise ValueError("object_registry ROS parameter is required")
        self.objects = load_registry(registry_path)
        self.remove_when_invalid = self.get_parameter("remove_when_invalid").value
        self.publisher = self.create_publisher(
            CollisionObject, self.get_parameter("collision_topic").value, 10
        )

        self.meshes = {}
        self.latest_poses = {}
        self.valid = {object_id: False for object_id in self.objects}
        self.added = {object_id: False for object_id in self.objects}
        self.subscriptions = []
        for object_id, config in self.objects.items():
            self.meshes[object_id] = load_obj_mesh(
                config["collision_mesh"], config.get("mesh_scale", [1.0, 1.0, 1.0])
            )
            prefix = f"foundationpose/objects/{object_id}"
            self.subscriptions.append(
                self.create_subscription(
                    PoseStamped,
                    f"{prefix}/pose_base",
                    lambda message, oid=object_id: self.pose_callback(oid, message),
                    10,
                )
            )
            self.subscriptions.append(
                self.create_subscription(
                    Bool,
                    f"{prefix}/valid",
                    lambda message, oid=object_id: self.valid_callback(oid, message),
                    10,
                )
            )
        self.get_logger().warning(
            "MoveIt collision updates are enabled. Verify mesh alignment in RViz "
            "before permitting robot motion."
        )

    def pose_callback(self, object_id, message):
        self.latest_poses[object_id] = message
        if self.valid[object_id]:
            self.publish_collision(object_id)

    def valid_callback(self, object_id, message):
        self.valid[object_id] = bool(message.data)
        if message.data and object_id in self.latest_poses:
            self.publish_collision(object_id)
        elif not message.data and self.remove_when_invalid and self.added[object_id]:
            collision = CollisionObject()
            collision.id = object_id
            collision.header.frame_id = self.latest_poses[object_id].header.frame_id
            collision.operation = CollisionObject.REMOVE
            self.publisher.publish(collision)
            self.added[object_id] = False

    def publish_collision(self, object_id):
        pose = self.latest_poses[object_id]
        collision = CollisionObject()
        collision.header = pose.header
        collision.id = object_id
        if not self.added[object_id]:
            collision.meshes = [self.meshes[object_id]]
            collision.mesh_poses = [pose.pose]
            collision.operation = CollisionObject.ADD
            self.added[object_id] = True
        else:
            collision.mesh_poses = [pose.pose]
            collision.operation = CollisionObject.MOVE
        self.publisher.publish(collision)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CollisionScene()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
