import time, rclpy
from moveit_msgs.msg import AllowedCollisionEntry, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene

def apply_pair_acm(node, links, allowed: bool):
    gc = getattr(node, '_gc', None) or node.create_client(GetPlanningScene, '/get_planning_scene')
    ac = getattr(node, '_ac', None) or node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    node._gc, node._ac = gc, ac
    if not (gc.wait_for_service(2.0) and ac.wait_for_service(2.0)):
        return
    req = GetPlanningScene.Request()
    req.components = PlanningSceneComponents(components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
    fut = gc.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
    if not fut.done() or not fut.result():
        return
    acm = fut.result().scene.allowed_collision_matrix
    names = list(acm.entry_names)
    rows = [list(r.enabled) for r in acm.entry_values]
    n = len(names)
    rows = (rows + [[False]*n for _ in range(max(0, n - len(rows)))])[:n]
    rows = [(r + [False]*n)[:n] for r in rows]
    for name in links:
        if name not in names:
            names.append(name); n += 1
            for r in rows: r.append(False)
            rows.append([False]*n)
    pipe_i = names.index('pvc_pipe')
    for name in links:
        if name == 'pvc_pipe': continue
        j = names.index(name)
        rows[pipe_i][j] = rows[j][pipe_i] = allowed
    acm.entry_names = names
    acm.entry_values = [AllowedCollisionEntry(enabled=r) for r in rows]
    areq = ApplyPlanningScene.Request()
    areq.scene.is_diff = True
    areq.scene.allowed_collision_matrix = acm
    afut = ac.call_async(areq)
    rclpy.spin_until_future_complete(node, afut, timeout_sec=2.0)
    time.sleep(0.2)
