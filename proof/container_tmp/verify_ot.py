import rclpy, sys
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters

rclpy.init()
nd = Node('ot_verify')

# 1. node liveness
names = ['/'.join(filter(None,[ns,n])) if ns!='/' else '/'+n for n,ns in nd.get_node_names_and_namespaces()]
alive = [x for x in names if 'ot_interpolator' in x]
print('=== 1. ot_interpolator alive:', 'YES' if alive else 'NO', alive)

# 2. publisher on /global_waypoints/overtaking
pubs = dict(nd.get_topic_names_and_types())
print('=== 2. /global_waypoints/overtaking advertised:',
      '/global_waypoints/overtaking' in pubs,
      '| publishers:', nd.count_publishers('/global_waypoints/overtaking'))

# 3. replicate state_machine._get_ot_params()
cli = nd.create_client(GetParameters, '/ot_interpolator/get_parameters')
if not cli.wait_for_service(timeout_sec=10.0):
    print('=== 3. FAIL: /ot_interpolator/get_parameters not available'); sys.exit(1)

def get(names):
    req = GetParameters.Request(); req.names = names
    fut = cli.call_async(req); rclpy.spin_until_future_complete(nd, fut, timeout_sec=10.0)
    return fut.result()

r = get(['n_sectors', 'spline_len', 'yeet_factor'])
n = r.values[0].integer_value
print('=== 3. params from ot_interpolator: n_sectors=%d spline_len=%d yeet_factor=%.2f'
      % (n, r.values[1].integer_value, r.values[2].double_value))

starts=[f'Overtaking_sector{i}.start' for i in range(n)]
ends=[f'Overtaking_sector{i}.end' for i in range(n)]
flags=[f'Overtaking_sector{i}.ot_flag' for i in range(n)]
r = get(starts+ends+flags)
sectors=[]
for i in range(n):
    sectors.append({'start': r.values[i].integer_value,
                    'end': r.values[i+n].integer_value,
                    'ot_flag': r.values[i+2*n].bool_value})
print('=== 4. OT sectors as the state machine would read them:')
for i,s in enumerate(sectors):
    print('    sector%d %3d-%3d ot_flag=%s%s' % (i,s['start'],s['end'],s['ot_flag'],
          '   <== OVERTAKING ZONE' if s['ot_flag'] else ''))

# 5. _check_ot_sector() logic: which indices resolve to an OT zone
ot_idx=[i for i,s in enumerate(sectors) if s['ot_flag']]
print('=== 5. flagged sector ids:', ot_idx, '| expected: [6]',
      'PASS' if ot_idx==[6] else 'FAIL')
def in_ot(idx):
    return any(s['start']<=idx<=s['end'] and s['ot_flag'] for s in sectors)
probes=[0,100,149,150,180,217,218,258,282]
print('=== 6. waypoint -> in overtaking zone?')
print('   ', '  '.join('%d:%s'%(p,'YES' if in_ot(p) else 'no') for p in probes))
print('=== 7. sector8 (258-283) ot_flag =', sectors[8]['ot_flag'],
      'PASS (never flagged)' if not sectors[8]['ot_flag'] else 'FAIL')
rclpy.shutdown()
