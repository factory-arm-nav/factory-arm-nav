#!/usr/bin/env python3
"""Check collision-aware reach from the current UR10e state."""

import math

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, Constraints, MotionPlanRequest
from moveit_msgs.msg import OrientationConstraint, PlanningScene, PositionConstraint
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from shape_msgs.msg import SolidPrimitive
from std_srvs.srv import Trigger


# Coordinates match the standalone bench. Pallet goals are illustrative outer slots.
PALLETS = {
    "blue": (0.0, 0.66, math.pi / 2),
    "red": (-0.65, 0.22, 0.0),
    "green": (-0.65, -0.22, 0.0),
    "yellow": (0.0, -0.66, math.pi / 2),
}
TARGETS = {
    "center": (0.75, 0.0, 0.675, math.pi / 2),
    "inlet": (0.75, 0.35, 0.675, math.pi / 2),
    "outlet": (0.75, -0.35, 0.675, math.pi / 2),
    "rear_red": (-0.85, 0.305, 0.275, 0.0),
    "rear_green": (-0.85, -0.305, 0.275, 0.0),
}


def collision_box(name, center, size, yaw=0.0):
    box = CollisionObject()
    box.header.frame_id = "world"
    box.id = name
    box.operation = CollisionObject.ADD
    box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = center
    pose.orientation.z = math.sin(yaw / 2)
    pose.orientation.w = math.cos(yaw / 2)
    box.primitive_poses = [pose]
    return box


def goal_constraints(x, y, z, yaw):
    # UR's default IK chain ends at tool0. With tool Z pointing down, tool0
    # is 70 mm above the desired cup contact plane.
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, z + 0.070
    pose.orientation.x = math.cos(yaw / 2)
    pose.orientation.y = math.sin(yaw / 2)
    # A half turn about a horizontal axis points tool +Z down. ROS
    # initializes quaternion w to 1; leaving it there gives a side-facing tool.
    pose.orientation.w = 0.0

    position = PositionConstraint()
    position.header.frame_id = "world"
    position.link_name = "tool0"
    position.constraint_region.primitives = [
        SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.004]),
    ]
    position.constraint_region.primitive_poses = [pose]
    position.weight = 1.0

    orientation = OrientationConstraint()
    orientation.header.frame_id = "world"
    orientation.link_name = "tool0"
    orientation.orientation = pose.orientation
    orientation.absolute_x_axis_tolerance = 0.05
    orientation.absolute_y_axis_tolerance = 0.05
    orientation.absolute_z_axis_tolerance = 0.05
    orientation.weight = 1.0
    return Constraints(position_constraints=[position], orientation_constraints=[orientation])


def bench_collision_scene(pallets=PALLETS, factory=False):
    scene = ApplyPlanningScene.Request()
    belt_y, length = (0.50, 4.0) if factory else (4.125, 11.25)
    objects = [collision_box("conveyor", (0.75, belt_y, 0.50), (0.4, length, 0.1))]
    stands = (-1.25, 0.5, 2.25, 4.15, 6.20)
    for y in stands[:3] if factory else (*stands, 8.35):
        for x in (0.60, 0.90):
            objects.append(collision_box(
                f"conveyor_leg_{x}_{y}", (x, y, 0.225), (0.05, 0.05, 0.45),
            ))
    for name, (x, y, yaw) in pallets.items():
        objects.append(collision_box(name, (x, y, 0.075), (0.60 if factory else 0.68, 0.4, 0.15), yaw))
    scene.scene = PlanningScene(is_diff=True)
    scene.scene.world.collision_objects = objects
    return scene


class ReachCheck(Node):
    def __init__(self):
        super().__init__("sorting_reach_check")
        self.client_group = MutuallyExclusiveCallbackGroup()
        self.scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene", callback_group=self.client_group)
        self.plan = self.create_client(GetMotionPlan, "/plan_kinematic_path", callback_group=self.client_group)
        # Use separate callback groups so future responses can run while the
        # service callback waits in a multithreaded executor.
        self.reach_services = [
            self.create_service(
                Trigger, f"~/check_{name}", self.check_target(target),
            )
            for name, target in TARGETS.items()
        ]

    def check_target(self, target):
        def check(_, response):
            if not self.scene.service_is_ready() or not self.plan.service_is_ready():
                response.message = "MoveIt is not ready."
                return response

            scene = bench_collision_scene()
            try:
                if not self.scene.call(scene, timeout_sec=5.0).success:
                    response.message = "MoveIt rejected the collision scene."
                    return response

                request = GetMotionPlan.Request()
                request.motion_plan_request = MotionPlanRequest(
                    group_name="ur_manipulator", allowed_planning_time=4.0,
                    num_planning_attempts=3, goal_constraints=[goal_constraints(*target)],
                )
                request.motion_plan_request.start_state.is_diff = True
                result = self.plan.call(request, timeout_sec=8.0).motion_plan_response
            except TimeoutError:
                response.message = "Timed out waiting for MoveIt."
                return response
            response.success = result.error_code.val == 1
            response.message = f"MoveIt result: {result.error_code.val}"
            return response
        return check


def main():
    rclpy.init()
    node = ReachCheck()
    executor = rclpy.executors.MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
