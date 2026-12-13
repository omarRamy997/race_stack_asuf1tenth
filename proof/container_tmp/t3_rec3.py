#!/usr/bin/env python3
"""T3 recorder v2: one attempt, with health monitoring of the whole state
pipeline, blackout first-stopper attribution, and a safety stop that brakes
the car instead of letting it drive blind."""
import json, os, re, signal, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.duration import Duration
from std_msgs.msg import String, Bool
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import ObstacleArray, WpntArray
from rcl_interfaces.srv import SetParameters, GetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType, Log
import tf2_ros

ATTEMPT = int(sys.argv[1]) if len(sys.argv) > 1 else 1
HOLD_S = float(sys.argv[2]) if len(sys.argv) > 2 else 45.0
BINF = 0.25
REPORT = '/tmp/t3_attempt%d.json' % ATTEMPT
RE_INTEREST = re.compile(r'O_FREE|TRACKBOUNDS|Watchdog|watchdog|collision|Collision')
L_DEFAULT = 28.2652
S_WINDOW = (22.0, 26.0)
OBS_S, S_PASS = 20.5, 21.6
D_ABORT = 1.0
STALE_LIMIT = 0.5          # frenet odom age that triggers the safety stop
BLACKOUT = 0.5             # gap that counts as a blackout
T_RECORD_MAX = 60.0
T_WAIT_MAX = 85.0          # every single wait stays under 90 s

SIGNALS = ['/autodrive/roboracer_1/lidar', '/scan', '/odom',
           '/early_fusion/odom', '/car_state/odom',
           '/car_state/frenet/odom', 'tf:map->base_link']


def circdiff(a, b, L):
    x = (a - b) % L
    return min(x, L - x)


class T3(Node):
    def __init__(self):
        super().__init__('t3_recorder2')
        self.t0 = time.time()
        self.L = L_DEFAULT
        self.phase = 'WAIT_SERVICES'
        self.fut = None
        self.probe_ok_t = None

        self.state = None
        self.state_seq = []
        self.car = None
        self.car_log = []
        self.obs_log = []
        self.rosout = []
        self.collisions = []
        self.ot6 = None
        self.sets = {}
        self.t_obs = None
        self.obs_proc = None
        self.armed_wrap = False
        self.t_pass = None
        self.reason = None
        self.t_record_start = None
        self.t_wait_s0 = None

        # ---- health state ----
        self.last_rx = {k: None for k in SIGNALS}
        self.counts = {k: 0 for k in SIGNALS}
        self.blackouts = []            # one entry per signal gap > 0.5 s
        self.open_bo = {}              # signal -> t_start
        self.rate_bins = []            # (t, {sig: msgs in last 1 s})
        self.bin_t0 = None
        self.bin_counts = {k: 0 for k in SIGNALS}
        self.tf_age_log = []
        self.safety_stop_until = None
        self.zero_pub_n = 0
        # hold / release
        self.t_h2h = None          # when head-to-head was launched
        self.hold_active = True    # parking the car with zero /teleop
        self.safety_armed = False  # abort-on-stale only after release
        self.h2h_proc = None
        self.hold_blackouts = []
        self.binf_set = None

        qos_ro = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.VOLATILE)
        qos_sensor = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                               durability=DurabilityPolicy.VOLATILE)

        self.create_subscription(String, '/state', self.cb_state, 10)
        self.create_subscription(Odometry, '/car_state/frenet/odom', self.cb_car, 50)
        self.create_subscription(ObstacleArray, '/perception/obstacles', self.cb_obs, 20)
        self.create_subscription(Log, '/rosout', self.cb_rosout, qos_ro)
        self.create_subscription(Bool, '/opponent_collision', self.cb_coll, 10)
        self.create_subscription(WpntArray, '/global_waypoints', self.cb_gb, 1)
        # health taps
        self.create_subscription(LaserScan, '/autodrive/roboracer_1/lidar',
                                 lambda m: self.tap('/autodrive/roboracer_1/lidar'), qos_sensor)
        self.create_subscription(LaserScan, '/scan',
                                 lambda m: self.tap('/scan'), qos_sensor)
        self.create_subscription(Odometry, '/odom',
                                 lambda m: self.tap('/odom'), 20)
        self.create_subscription(Odometry, '/early_fusion/odom',
                                 lambda m: self.tap('/early_fusion/odom'), 20)
        self.create_subscription(Odometry, '/car_state/odom',
                                 lambda m: self.tap('/car_state/odom'), 20)

        self.tf_buf = tf2_ros.Buffer()
        self.tf_lis = tf2_ros.TransformListener(self.tf_buf, self)

        self.zero_pub = self.create_publisher(AckermannDriveStamped, '/teleop', 10)

        self.cli_sp = self.create_client(SetParameters, '/spline_planner/set_parameters')
        self.cli_ct = self.create_client(SetParameters, '/controller/set_parameters')
        self.cli_sp_get = self.create_client(GetParameters, '/spline_planner/get_parameters')
        self.cli_ct_get = self.create_client(GetParameters, '/controller/get_parameters')
        self.cli_ot = self.create_client(GetParameters, '/ot_interpolator/get_parameters')
        self.cli_dt = self.create_client(SetParameters, '/detect/set_parameters')
        self.cli_dt_get = self.create_client(GetParameters, '/detect/get_parameters')

        self.create_timer(0.02, self.health)    # 50 Hz: safety stop + blackouts
        self.create_timer(0.05, self.tick)
        self.phase = 'LAUNCH_H2H'
        self.log('attempt %d: recorder v3 up; holding car at zero speed' % ATTEMPT)

    def t(self):
        return time.time() - self.t0

    def log(self, m):
        print('[%7.2f] %s' % (self.t(), m), flush=True)

    def dparam(self, name, val):
        return Parameter(name=name, value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(val)))

    def tap(self, sig):
        self.last_rx[sig] = self.t()
        self.counts[sig] += 1
        self.bin_counts[sig] += 1

    # ---------- callbacks ----------
    def cb_gb(self, m):
        if m.wpnts and self.L == L_DEFAULT:
            smax = m.wpnts[-1].s_m
            self.L = smax + smax / max(len(m.wpnts) - 1, 1)

    def cb_state(self, m):
        if m.data != self.state:
            s = self.car[1] if self.car else float('nan')
            self.state_seq.append((round(self.t(), 2), m.data, round(s, 3)))
            self.log('STATE %s (s=%.2f)' % (m.data, s))
            self.state = m.data

    def cb_car(self, m):
        self.tap('/car_state/frenet/odom')
        self.car = (self.t(), m.pose.pose.position.x, m.pose.pose.position.y,
                    m.twist.twist.linear.x, m.twist.twist.linear.y)
        self.car_log.append(tuple(round(v, 4) for v in self.car))

    def cb_obs(self, m):
        if self.t_record_start is None:
            return
        self.obs_log.append((round(self.t(), 3),
                             [(round(o.s_center, 3), round(o.d_center, 3),
                               round(o.d_left, 3), round(o.d_right, 3),
                               round(o.size, 3), round(o.vs, 2),
                               bool(o.is_static), int(o.id)) for o in m.obstacles]))

    def cb_rosout(self, m):
        if RE_INTEREST.search(m.msg):
            self.rosout.append((round(self.t(), 3), m.name, int(m.level), m.msg))

    def cb_coll(self, m):
        if m.data:
            self.collisions.append(round(self.t(), 3))

    # ---------- health / safety ----------
    def health(self):
        now = self.t()
        # tf age
        try:
            tr = self.tf_buf.lookup_transform('map', 'base_link',
                                              rclpy.time.Time(), Duration(seconds=0))
            st = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            age = (self.get_clock().now().nanoseconds * 1e-9) - st
            self.tf_age_log.append((round(now, 2), round(age, 3)))
            if age < BLACKOUT:
                self.tap('tf:map->base_link')
        except Exception:
            pass

        # 1 s rate bins
        if self.bin_t0 is None:
            self.bin_t0 = now
        elif now - self.bin_t0 >= 1.0:
            self.rate_bins.append((round(now, 1), dict(self.bin_counts)))
            self.bin_counts = {k: 0 for k in SIGNALS}
            self.bin_t0 = now

        # blackout bookkeeping for every signal that has ever been seen
        for sig in SIGNALS:
            lr = self.last_rx[sig]
            if lr is None:
                continue
            gap = now - lr
            if gap > BLACKOUT and sig not in self.open_bo:
                self.open_bo[sig] = lr
                ages = {s: (round(now - self.last_rx[s], 3)
                            if self.last_rx[s] is not None else None)
                        for s in SIGNALS}
                seen = {s: v for s, v in ages.items() if v is not None}
                order = sorted(seen.items(), key=lambda kv: -kv[1])
                ev = {'signal': sig, 't_detect': round(now, 3),
                      't_last_msg': round(lr, 3),
                      'ages_at_detect': ages,
                      'stopped_first': order[0][0] if order else None,
                      'stop_order': [s for s, _ in order]}
                ev['while_parked'] = self.hold_active
                ev['t_since_h2h'] = (round(now - self.t_h2h, 2)
                                     if self.t_h2h is not None else None)
                self.blackouts.append(ev)
                if self.hold_active:
                    self.hold_blackouts.append(ev)
                self.log('BLACKOUT on %s (last msg t=%.2f). stopped first: %s | ages %s'
                         % (sig, lr, ev['stopped_first'],
                            {k: v for k, v in order}))
            elif gap <= BLACKOUT and sig in self.open_bo:
                st = self.open_bo.pop(sig)
                for ev in self.blackouts:
                    if ev['signal'] == sig and 'dur_s' not in ev:
                        ev['dur_s'] = round(now - st, 3)
                        ev['t_resume'] = round(now, 3)

        # SAFETY STOP: never let the car drive on stale state.
        # While holding, the car is already commanded to zero, so a freeze is
        # observed rather than aborted; the abort arms at release.
        fr = self.last_rx['/car_state/frenet/odom']
        if (self.safety_armed and fr is not None and now - fr > STALE_LIMIT
                and self.safety_stop_until is None):
            self.safety_stop_until = now + 3.0
            self.log('SAFETY STOP: /car_state/frenet/odom stale by %.2f s -> zero speed'
                     % (now - fr))
        if self.hold_active or self.safety_stop_until is not None:
            m = AckermannDriveStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.drive.speed = 0.0
            m.drive.acceleration = 0.0
            m.drive.steering_angle = 0.0
            self.zero_pub.publish(m)
            self.zero_pub_n += 1
            if (self.safety_stop_until is not None
                    and now > self.safety_stop_until and self.phase != 'DONE'):
                self.finish('SAFETY STOP: frenet odom stale > %.1f s; braked, attempt aborted'
                            % STALE_LIMIT)

    # ---------- phases ----------
    def tick(self):
        p = self.phase
        if p == 'DONE':
            return

        if p == 'LAUNCH_H2H':
            self.h2h_proc = subprocess.Popen(
                ['ros2', 'launch', 'stack_master', 'head_to_head_launch.xml',
                 'ctrl_algo:=MAP'],
                stdout=open('/tmp/h2h_v3_%d.log' % ATTEMPT, 'w'),
                stderr=subprocess.STDOUT, env=dict(os.environ), preexec_fn=os.setsid)
            self.t_h2h = self.t()
            self.log('head-to-head launched (pid %d) at t=%.2f; holding %.0f s'
                     % (self.h2h_proc.pid, self.t_h2h, HOLD_S))
            self.phase = 'HOLD'

        elif p == 'HOLD':
            if self.t() - self.t_h2h >= HOLD_S:
                self.log('hold window over (%.0f s, %d blackouts while parked)'
                         % (HOLD_S, len(self.hold_blackouts)))
                self.phase = 'WAIT_SERVICES'

        elif p == 'WAIT_SERVICES':
            if all(c.service_is_ready() for c in
                   (self.cli_sp, self.cli_ct, self.cli_sp_get, self.cli_ct_get)):
                self.phase = 'PROBE_SP'
            elif self.t() > T_WAIT_MAX:
                self.finish('timeout (%.0f s) waiting for param services' % T_WAIT_MAX)

        elif p == 'PROBE_SP':
            self.fut = self.cli_sp_get.call_async(
                GetParameters.Request(names=['evasion_dist'])); self.phase = 'PROBE_SP_W'
        elif p == 'PROBE_SP_W' and self.fut.done():
            v = self.fut.result().values
            if not v or v[0].type == ParameterType.PARAMETER_NOT_SET:
                self.probe_ok_t = None; self.phase = 'PROBE_SP'
            elif self.probe_ok_t is None:
                self.probe_ok_t = self.t(); self.phase = 'PROBE_SP_W2'
            else:
                self.phase = 'SET_SP'
        elif p == 'PROBE_SP_W2' and self.t() - self.probe_ok_t > 1.5:
            self.phase = 'SET_SP'

        elif p == 'SET_SP':
            self.fut = self.cli_sp.call_async(SetParameters.Request(
                parameters=[self.dparam('evasion_dist', 0.25)])); self.phase = 'SET_SP_W'
        elif p == 'SET_SP_W' and self.fut.done():
            r = self.fut.result().results[0]
            self.sets['spline_planner.evasion_dist=0.25'] = r.successful
            self.log('evasion_dist=0.25 -> %s' % r.successful)
            self.probe_ok_t = None; self.phase = 'PROBE_CT'

        elif p == 'PROBE_CT':
            self.fut = self.cli_ct_get.call_async(
                GetParameters.Request(names=['blind_trailing_speed'])); self.phase = 'PROBE_CT_W'
        elif p == 'PROBE_CT_W' and self.fut.done():
            v = self.fut.result().values
            if not v or v[0].type == ParameterType.PARAMETER_NOT_SET:
                self.probe_ok_t = None; self.phase = 'PROBE_CT'
            elif self.probe_ok_t is None:
                self.probe_ok_t = self.t(); self.phase = 'PROBE_CT_W2'
            else:
                self.phase = 'SET_CT'
        elif p == 'PROBE_CT_W2' and self.t() - self.probe_ok_t > 1.5:
            self.phase = 'SET_CT'

        elif p == 'SET_CT':
            self.fut = self.cli_ct.call_async(SetParameters.Request(
                parameters=[self.dparam('blind_trailing_speed', 0.8)])); self.phase = 'SET_CT_W'
        elif p == 'SET_CT_W' and self.fut.done():
            r = self.fut.result().results[0]
            self.sets['controller.blind_trailing_speed=0.8'] = r.successful
            self.log('blind_trailing_speed=0.8 -> %s' % r.successful)
            self.probe_ok_t = None
            self.phase = 'PROBE_DT'

        elif p == 'PROBE_DT':
            if not (self.cli_dt.service_is_ready() and self.cli_dt_get.service_is_ready()):
                return
            self.fut = self.cli_dt_get.call_async(
                GetParameters.Request(names=['boundaries_inflation']))
            self.phase = 'PROBE_DT_W'
        elif p == 'PROBE_DT_W' and self.fut.done():
            v = self.fut.result().values
            if not v or v[0].type == ParameterType.PARAMETER_NOT_SET:
                self.probe_ok_t = None; self.phase = 'PROBE_DT'
            elif self.probe_ok_t is None:
                self.probe_ok_t = self.t()
                self.log('detect boundaries_inflation currently %.3f'
                         % v[0].double_value)
                self.phase = 'PROBE_DT_W2'
            else:
                self.phase = 'SET_DT'
        elif p == 'PROBE_DT_W2' and self.t() - self.probe_ok_t > 1.5:
            self.phase = 'SET_DT'

        elif p == 'SET_DT':
            self.fut = self.cli_dt.call_async(SetParameters.Request(
                parameters=[self.dparam('boundaries_inflation', BINF)]))
            self.phase = 'SET_DT_W'
        elif p == 'SET_DT_W' and self.fut.done():
            r = self.fut.result().results[0]
            self.sets['detect.boundaries_inflation=%.2f' % BINF] = r.successful
            self.binf_set = r.successful
            self.log('detect boundaries_inflation=%.2f -> %s' % (BINF, r.successful))
            self.phase = 'GET_OT'

        elif p == 'GET_OT':
            if not self.cli_ot.service_is_ready():
                return
            self.fut = self.cli_ot.call_async(GetParameters.Request(
                names=['Overtaking_sector6.ot_flag', 'Overtaking_sector6.start',
                       'Overtaking_sector6.end'])); self.phase = 'GET_OT_W'
        elif p == 'GET_OT_W' and self.fut.done():
            v = self.fut.result().values
            self.ot6 = {'ot_flag': v[0].bool_value, 'start': v[1].integer_value,
                        'end': v[2].integer_value}
            self.log('Overtaking_sector6 = %s' % self.ot6)
            if not self.ot6['ot_flag']:
                self.finish('Overtaking_sector6.ot_flag False'); return
            self.hold_active = False
            self.safety_armed = True
            self.log('RELEASED: zero-speed hold off, safety abort armed')
            self.t_wait_s0 = self.t(); self.phase = 'WAIT_S'

        elif p == 'WAIT_S':
            if self.car and S_WINDOW[0] <= self.car[1] <= S_WINDOW[1]:
                self.log('s=%.2f in window -> spawn obstacle; tracking stopped' % self.car[1])
                self.phase = 'SPAWN'
            elif self.t() - self.t_wait_s0 > T_WAIT_MAX:
                st = 'no car state' if not self.car else 's=%.2f' % self.car[1]
                self.finish('timeout (%.0f s) waiting for s window (%s)' % (T_WAIT_MAX, st))

        elif p == 'SPAWN':
            self.obs_proc = subprocess.Popen(
                ['ros2', 'launch', 'opponent_publisher', 'opponent_publisher_launch.xml',
                 'start_s:=20.5', 'type:=virtual', 'constant_speed:=True',
                 'speed_scaler:=0.0'],
                stdout=open('/tmp/t3_obstacle%d.log' % ATTEMPT, 'w'),
                stderr=subprocess.STDOUT, env=dict(os.environ), preexec_fn=os.setsid)
            self.t_obs = self.t_record_start = self.t()
            self.log('obstacle up (pid %d); recording' % self.obs_proc.pid)
            self.phase = 'RECORD'

        elif p == 'RECORD':
            if self.car:
                _, s, d, _, _ = self.car
                if abs(d) > D_ABORT:
                    self.finish('ABORT: |d|=%.3f m > %.1f at s=%.2f' % (abs(d), D_ABORT, s))
                    return
                if not self.armed_wrap and s < 21.0:
                    self.armed_wrap = True
                    self.log('armed: s=%.2f < 21.0' % s)
                elif self.armed_wrap and s >= S_PASS:
                    self.t_pass = self.t()
                    self.finish('PASS: crossed s=%.1f at t=%.2f' % (S_PASS, self.t_pass))
                    return
            if self.t() - self.t_record_start > T_RECORD_MAX:
                self.finish('60 s record limit reached')

    # ---------- teardown (no spinning: we are inside a callback) ----------
    def finish(self, reason):
        if self.phase == 'DONE':
            return
        self.phase = 'DONE'
        self.reason = reason
        self.log('FINISH: %s' % reason)
        self.analyse()
        self.stop_obstacle()
        raise SystemExit(0)

    def stop_obstacle(self):
        for pr in (self.obs_proc,):
            if pr and pr.poll() is None:
                try:
                    os.killpg(os.getpgid(pr.pid), signal.SIGINT)
                except Exception:
                    pass

    def stop_h2h(self):
        if self.h2h_proc and self.h2h_proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.h2h_proc.pid), signal.SIGINT)
            except Exception:
                pass

    def analyse(self):
        passed = self.t_pass is not None
        rep = {'attempt': ATTEMPT, 'reason': self.reason, 'passed': passed,
               't_h2h': self.t_h2h, 'hold_s': HOLD_S,
               'freeze_while_parked': len(self.hold_blackouts) > 0,
               'hold_blackouts': self.hold_blackouts,
               'boundaries_inflation_set': self.binf_set,
               'rate_bins': self.rate_bins,
               'ot_sector6': self.ot6, 'param_sets': self.sets,
               'lap_length_m': self.L, 't_obstacle': self.t_obs,
               't_pass': self.t_pass, 'state_sequence': self.state_seq,
               'blackouts': self.blackouts, 'safety_stop': self.safety_stop_until is not None,
               'zero_cmds_published': self.zero_pub_n,
               'msg_counts': self.counts}

        rec = [r for r in self.car_log
               if self.t_record_start is not None and r[0] >= self.t_record_start]
        rep['max_abs_d'] = (lambda m: {'d': m[2], 't': m[0], 's': m[1]})(
            max(rec, key=lambda r: abs(r[2]))) if rec else None
        rep['final_d'] = self.car_log[-1][2] if self.car_log else None
        rep['final_s'] = self.car_log[-1][1] if self.car_log else None

        best, n = None, 0
        for t, obs in self.obs_log:
            car = min(rec, key=lambda r: abs(r[0] - t)) if rec else None
            if not car or abs(car[0] - t) > 0.2:
                continue
            for s_o, d_o, dl, dr, size, vs_o, stat, oid in obs:
                if circdiff(car[1], s_o, self.L) < 0.3:
                    n += 1
                    dd = abs(car[2] - d_o)
                    if best is None or dd < best['clearance_m']:
                        best = {'clearance_m': round(dd, 4), 't': t, 's_car': car[1],
                                'd_car': car[2], 's_obs': s_o, 'd_obs': d_o,
                                'obs_size': size, 'obs_id': oid}
        rep['clearance'] = best
        rep['clearance_samples'] = n

        of = [r for r in self.rosout if 'O_FREE False' in r[3]]
        tb = [r for r in self.rosout if 'TRACKBOUNDS' in r[3]]
        wd = [r for r in self.rosout if re.search('[Ww]atchdog', r[3])]
        co = [r for r in self.rosout if re.search('[Cc]ollision', r[3])]
        rep['log_counts'] = {'O_FREE_False': len(of), 'TRACKBOUNDS': len(tb),
                             'watchdog': len(wd), 'rosout_collision': len(co),
                             'opponent_collision_true': len(self.collisions)}
        rep['watchdog_lines'] = wd[:10]

        # phantom / obstacle inventory
        inv = {}
        for t, obs in self.obs_log:
            for s_o, d_o, dl, dr, size, vs_o, stat, oid in obs:
                k = round(s_o, 1)
                e = inv.setdefault(k, {'n': 0, 'd_center': [], 'size': [],
                                       'd_left': dl, 'd_right': dr})
                e['n'] += 1
                e['d_center'].append(d_o)
                e['size'].append(size)
        for k, e in inv.items():
            e['d_center_mean'] = round(sum(e['d_center']) / len(e['d_center']), 3)
            e['d_center_max'] = round(max(e['d_center']), 3)
            e['size_mean'] = round(sum(e['size']) / len(e['size']), 3)
            del e['d_center'], e['size']
        rep['obstacle_inventory_by_s'] = dict(sorted(inv.items(), key=lambda kv: -kv[1]['n'])[:8])

        if self.tf_age_log:
            rep['tf_age_max'] = max(a for _, a in self.tf_age_log)
        rep['n_car_samples'] = len(self.car_log)

        with open(REPORT, 'w') as f:
            json.dump(rep, f, indent=1)
        with open('/tmp/t3_ts%d.json' % ATTEMPT, 'w') as f:
            json.dump({'car': self.car_log, 'obs': self.obs_log, 'rosout': self.rosout,
                       'rates': self.rate_bins, 'tf_age': self.tf_age_log}, f)
        print(json.dumps({k: rep[k] for k in
                          ('attempt', 'reason', 'passed', 'clearance', 'max_abs_d',
                           'log_counts', 'state_sequence')}, indent=1), flush=True)


def main():
    rclpy.init()
    n = T3()
    try:
        rclpy.spin(n)
    except (SystemExit, KeyboardInterrupt):
        pass
    finally:
        try:
            n.stop_obstacle()
        except Exception:
            pass
    rclpy.shutdown()


if __name__ == '__main__':
    main()
