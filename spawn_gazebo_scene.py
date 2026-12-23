import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity, DeleteEntity
from moveit_msgs.srv import GetPositionFK


def box_sdf(name, sx, sy, sz, rgba):
    return f"""
    <sdf version="1.6">
      <model name="{name}">
        <static>true</static>
        <link name="link">
          <collision name="collision">
            <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          </collision>
          <visual name="visual">
            <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
            <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
          </visual>
        </link>
      </model>
    </sdf>"""


def cyl_sdf(name, length, radius, rgba):
    return f"""
    <sdf version="1.6">
      <model name="{name}">
        <static>true</static>
        <link name="link">
          <collision name="collision">
            <geometry><cylinder><radius>{radius}</radius><length>{length}</length></cylinder></geometry>
          </collision>
          <visual name="visual">
            <geometry><cylinder><radius>{radius}</radius><length>{length}</length></cylinder></geometry>
            <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
          </visual>
        </link>
      </model>
    </sdf>"""


def get_fk_xy(node, joints, jaw_offset=0.055):
    cli = node.create_client(GetPositionFK, '/compute_fk')
    if not cli.wait_for_service(timeout_sec=3.0):
        return None, None
    req = GetPositionFK.Request()
    req.header.frame_id = 'base_link'
    req.fk_link_names = ['gripper_base_Link', 'gripper_jaw_Link_1', 'gripper_jaw_Link_2']
    req.robot_state.joint_state.name = ['waist', 'shoulder', 'elbow', 'pitch']
    req.robot_state.joint_state.position = joints

    future = cli.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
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


def main():
    rclpy.init()
    node = Node('spawn_gazebo_scene')
    del_cli = node.create_client(DeleteEntity, '/delete_entity')
    spn_cli = node.create_client(SpawnEntity, '/spawn_entity')

    if not spn_cli.wait_for_service(timeout_sec=10.0):
        node.get_logger().error('/spawn_entity not available')
        node.destroy_node()
        rclpy.shutdown()
        return

    pipe_len = 0.5
    pipe_z = -0.03 + (pipe_len / 2.0)

    pipe_x, pipe_y = get_fk_xy(node, [1.6272, 1.7314, 1.3669, -1.5751])
    if pipe_x is None:
        pipe_x, pipe_y = -0.317, 0.015

    funnel_x, funnel_y = get_fk_xy(node, [-1.5231, 1.52, 1.25, -1.30])
    if funnel_x is None:
        funnel_x, funnel_y = 0.420, -0.013

    items = [
        ('rig_floor', box_sdf('rig_floor', 1.2, 1.2, 0.02, '0.25 0.28 0.30 1'), 0.0, 0.0, -0.04),
        ('pvc_pipe', cyl_sdf('pvc_pipe', pipe_len, 0.02, '0.95 0.45 0.10 1'), pipe_x, pipe_y, pipe_z),
        ('stabbing_funnel', cyl_sdf('stabbing_funnel', 0.06, 0.032, '0.95 0.80 0.10 1'), funnel_x, funnel_y, 0.0),
    ]

    if del_cli.wait_for_service(timeout_sec=2.0):
        for name, _, _, _, _ in items:
            req = DeleteEntity.Request()
            req.name = name
            future = del_cli.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)

    for name, xml, x, y, z in items:
        req = SpawnEntity.Request()
        req.name = name
        req.xml = xml
        req.robot_namespace = ''
        req.reference_frame = 'world'
        req.initial_pose.position.x = x
        req.initial_pose.position.y = y
        req.initial_pose.position.z = z
        req.initial_pose.orientation.w = 1.0

        future = spn_cli.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        res = future.result()
        if res is None:
            node.get_logger().error(f'Spawn {name} timed out')
        else:
            node.get_logger().info(f'Spawned {name}: success={res.success} msg={res.status_message}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
