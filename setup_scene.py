import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionFK
from moveit_msgs.msg import (
    CollisionObject,
    AttachedCollisionObject,
    PlanningScene,
    ObjectColor,
)
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
from std_msgs.msg import ColorRGBA


class SceneSetupNode(Node):
    def __init__(self):
        super().__init__('pipe_stabbing_scene_setup')
        self.pub = self.create_publisher(CollisionObject, '/collision_object', 10)
        self.scene_pub = self.create_publisher(PlanningScene, '/planning_scene', 10)
        self.att_pub = self.create_publisher(
            AttachedCollisionObject, '/attached_collision_object', 10
        )

    def make_object(self, obj_id, prim_type, dims, x, y, z):
        obj = CollisionObject()
        obj.header.frame_id = 'base_link'
        obj.id = obj_id
        obj.operation = CollisionObject.ADD

        prim = SolidPrimitive()
        prim.type = prim_type
        prim.dimensions = dims
        obj.primitives.append(prim)

        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        pose.orientation.w = 1.0
        obj.primitive_poses.append(pose)
        return obj

    def make_color(self, obj_id, r, g, b, a=1.0):
        oc = ObjectColor()
        oc.id = obj_id
        oc.color = ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))
        return oc

    def get_pipe_xy_at_joints(self, joints, jaw_offset=0.055):
        cli = self.create_client(GetPositionFK, '/compute_fk')
        if cli.wait_for_service(timeout_sec=5.0):
            req = GetPositionFK.Request()
            req.header.frame_id = 'base_link'
            req.fk_link_names = ['gripper_base_Link', 'gripper_jaw_Link_1', 'gripper_jaw_Link_2']
            req.robot_state.joint_state.name = ['waist', 'shoulder', 'elbow', 'pitch']
            req.robot_state.joint_state.position = joints

            future = cli.call_async(req)
            rclpy.spin_until_future_complete(self, future)
            res = future.result()
            if res and res.error_code.val == 1:
                base = res.pose_stamped[0].pose.position
                j1 = res.pose_stamped[1].pose.position
                j2 = res.pose_stamped[2].pose.position
                jx = (j1.x + j2.x) / 2.0
                jy = (j1.y + j2.y) / 2.0

                dx, dy = jx - base.x, jy - base.y
                length = (dx**2 + dy**2) ** 0.5
                if length > 1e-6:
                    return jx + (dx / length) * jaw_offset, jy + (dy / length) * jaw_offset
                return jx, jy

        return None, None

    def publish_scene(self):
        aco = AttachedCollisionObject()
        aco.link_name = 'gripper_base_Link'
        aco.object.id = 'pvc_pipe'
        aco.object.operation = CollisionObject.REMOVE
        for _ in range(2):
            self.att_pub.publish(aco)
            rclpy.spin_once(self, timeout_sec=0.2)

        pipe_len = 0.5
        pipe_z = -0.03 + (pipe_len / 2.0)

        pick_joints = [1.6272, 1.7314, 1.3669, -1.5751]
        place_joints = [-1.5231, 1.52, 1.25, -1.30]

        pipe_x, pipe_y = self.get_pipe_xy_at_joints(pick_joints)
        if pipe_x is None:
            pipe_x, pipe_y = -0.317, 0.015

        funnel_x, funnel_y = self.get_pipe_xy_at_joints(place_joints)
        if funnel_x is None:
            funnel_x, funnel_y = 0.420, -0.013

        floor = self.make_object('rig_floor', SolidPrimitive.BOX, [1.2, 1.2, 0.02], 0.0, 0.0, -0.04)
        pipe = self.make_object('pvc_pipe', SolidPrimitive.CYLINDER, [pipe_len, 0.02], pipe_x, pipe_y, pipe_z)
        funnel = self.make_object('stabbing_funnel', SolidPrimitive.CYLINDER, [0.06, 0.032], funnel_x, funnel_y, 0.0)

        for _ in range(3):
            for obj in (floor, pipe, funnel):
                self.pub.publish(obj)
            rclpy.spin_once(self, timeout_sec=0.2)

        # Apply custom colors via PlanningScene diff
        ps = PlanningScene()
        ps.is_diff = True
        ps.object_colors = [
            self.make_color('rig_floor', 0.25, 0.28, 0.30, 1.0),       # slate gray
            self.make_color('pvc_pipe', 0.95, 0.45, 0.10, 1.0),        # bright orange
            self.make_color('stabbing_funnel', 0.95, 0.80, 0.10, 1.0), # industrial yellow
        ]
        for _ in range(3):
            self.scene_pub.publish(ps)
            rclpy.spin_once(self, timeout_sec=0.2)

        self.get_logger().info(
            f'Published colored scene: pipe=({pipe_x:.3f}, {pipe_y:.3f}), funnel=({funnel_x:.3f}, {funnel_y:.3f})'
        )


def main():
    rclpy.init()
    node = SceneSetupNode()
    node.publish_scene()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
