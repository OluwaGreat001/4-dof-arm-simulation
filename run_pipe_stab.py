import sys
sys.path.insert(0, '/tmp')
from acm_helper import apply_pair_acm
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    PlanningScene,
    AllowedCollisionMatrix,
    AllowedCollisionEntry,
    Constraints,
    JointConstraint,
    AttachedCollisionObject,
    CollisionObject,
)


class PipeStabRunner(Node):
    def __init__(self):
        super().__init__('pipe_stab_runner')
        self._action_client = ActionClient(self, MoveGroup, '/move_action')
        self._attach_pub = self.create_publisher(
            AttachedCollisionObject, '/attached_collision_object', 10
        )
        self.get_logger().info('Waiting for MoveIt /move_action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Connected to MoveIt /move_action!')

    def move_to_joints(self, group_name, joint_targets, vel_scale=0.3, acc_scale=0.3):
        goal = MoveGroup.Goal()
        goal.request.group_name = group_name
        goal.request.num_planning_attempts = 10
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = vel_scale
        goal.request.max_acceleration_scaling_factor = acc_scale

        constraints = Constraints()
        for name, value in joint_targets.items():
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(value)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        goal.request.goal_constraints.append(constraints)

        goal.planning_options.plan_only = False
        goal.planning_options.replan = True

        self.get_logger().info(f'[{group_name}] Moving to {joint_targets}')
        send_future = self._action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if not goal_handle.accepted:
            self.get_logger().error(f'[{group_name}] Goal rejected!')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        res = result_future.result().result

        if res.error_code.val == 1:
            self.get_logger().info(f'[{group_name}] Reached target.')
            return True
        else:
            self.get_logger().error(f'[{group_name}] Failed with error code {res.error_code.val}')
            return False

    def attach_pipe(self):
        aco = AttachedCollisionObject()
        aco.link_name = 'gripper_base_Link'
        aco.touch_links = [
            'gripper_base_Link',
            'gripper_jaw_Link_1',
            'gripper_jaw_Link_2',
            'gripper_Link_1',
            'gripper_Link_2',
            'Link_3',
            'Link_2',
            'Link_1',
        ]
        aco.object.id = 'pvc_pipe'
        aco.object.operation = CollisionObject.ADD

        self.get_logger().info('Attaching pvc_pipe to gripper_base_Link...')
        for _ in range(3):
            self._attach_pub.publish(aco)
            rclpy.spin_once(self, timeout_sec=0.2)
        time.sleep(0.5)

    def set_pipe_acm(self, allowed: bool):
        links = ['pvc_pipe', 'gripper_base_Link', 'gripper_Link_1', 'gripper_Link_2', 'gripper_Link_3', 'gripper_jaw_Link_1', 'gripper_jaw_Link_2', 'jaw_connect_Link_1', 'jaw_connect_Link_2']
        apply_pair_acm(self, links, allowed)
        rclpy.spin_once(self, timeout_sec=0.2)
    def detach_pipe(self):
        aco = AttachedCollisionObject()
        aco.link_name = 'gripper_base_Link'
        aco.object.id = 'pvc_pipe'
        aco.object.operation = CollisionObject.REMOVE

        co = CollisionObject()
        co.header.frame_id = 'base_link'
        co.id = 'pvc_pipe'
        co.operation = CollisionObject.REMOVE

        self.get_logger().info('Detaching pvc_pipe at stabbing point...')
        for _ in range(3):
            self._attach_pub.publish(aco)
            rclpy.spin_once(self, timeout_sec=0.2)
        time.sleep(0.3)

        # Remove from world collision scene so jaws can pull clear cleanly
        pub_scene = self.create_publisher(CollisionObject, '/collision_object', 10)
        for _ in range(3):
            pub_scene.publish(co)
            rclpy.spin_once(self, timeout_sec=0.2)
        time.sleep(0.5)

    def run_sequence(self):
        home = {'waist': 0.0, 'shoulder': 0.0, 'elbow': 0.0, 'pitch': 0.0}
        pick = {'waist': 1.6272, 'shoulder': 1.7314, 'elbow': 1.3669, 'pitch': -1.5751}
        lift_pick = {'waist': 1.6272, 'shoulder': 1.0, 'elbow': 1.0, 'pitch': -1.0}
        above_place = {'waist': -1.5231, 'shoulder': 1.0, 'elbow': 1.0, 'pitch': -1.0}
        place = {'waist': -1.5231, 'shoulder': 1.52, 'elbow': 1.25, 'pitch': -1.30}

        steps = [
            ('0. Clear to HOME', lambda: self.move_to_joints('arm', home)),
            ('0b. Allow pipe contact', lambda: (self.set_pipe_acm(True), True)[1]),
            ('1. Move to PICK', lambda: self.move_to_joints('arm', pick)),
            ('2. Attach pipe', lambda: (self.attach_pipe(), True)[1]),
            ('3. Lift pipe off floor', lambda: self.move_to_joints('arm', lift_pick)),
            ('4. Swing above PLACE', lambda: self.move_to_joints('arm', above_place)),
            ('5. Descend to PLACE (stab)', lambda: self.move_to_joints('arm', place)),
            ('6. Detach pipe', lambda: (self.detach_pipe(), True)[1]),
            ('6b. Restore pipe ACM', lambda: (self.set_pipe_acm(False), True)[1]),
            ('7. Lift clear of funnel', lambda: self.move_to_joints('arm', above_place)),
            ('8. Return HOME', lambda: self.move_to_joints('arm', home)),
        ]

        for label, action in steps:
            self.get_logger().info(f'=== {label} ===')
            if not action():
                self.get_logger().error(f'Sequence aborted at: {label}')
                return
            time.sleep(0.5)

        self.get_logger().info('=== Pipe-stabbing sequence complete! ===')


def main():
    rclpy.init()
    node = PipeStabRunner()
    try:
        node.run_sequence()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
