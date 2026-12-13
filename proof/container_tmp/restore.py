import rclpy, time
from rclpy.node import Node
from rcl_interfaces.srv import SetParameters, GetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType

rclpy.init(); n = Node('t3_restore')
def dp(name, v):
    return Parameter(name=name, value=ParameterValue(
        type=ParameterType.PARAMETER_DOUBLE, double_value=float(v)))

for node, name, val in (('spline_planner', 'evasion_dist', 0.1),
                        ('controller', 'blind_trailing_speed', 1.5)):
    sc = n.create_client(SetParameters, f'/{node}/set_parameters')
    gc = n.create_client(GetParameters, f'/{node}/get_parameters')
    if not (sc.wait_for_service(timeout_sec=8.0) and gc.wait_for_service(timeout_sec=8.0)):
        print(f'{node}: services unavailable - node not running, nothing to restore'); continue
    g = gc.call_async(GetParameters.Request(names=[name]))
    rclpy.spin_until_future_complete(n, g, timeout_sec=8.0)
    before = g.result().values[0].double_value if g.result() else None
    f = sc.call_async(SetParameters.Request(parameters=[dp(name, val)]))
    rclpy.spin_until_future_complete(n, f, timeout_sec=8.0)
    ok = f.result().results[0].successful if f.result() else False
    g2 = gc.call_async(GetParameters.Request(names=[name]))
    rclpy.spin_until_future_complete(n, g2, timeout_sec=8.0)
    after = g2.result().values[0].double_value if g2.result() else None
    print(f'{node}.{name}: {before} -> set({val}) ok={ok} -> readback {after}  '
          f'{"VERIFIED" if after == val else "MISMATCH"}')
rclpy.shutdown()
