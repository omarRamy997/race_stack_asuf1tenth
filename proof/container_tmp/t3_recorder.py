#!/usr/bin/env python3
"""T3 recorder: one long-running node that logs, sets params, spawns the
virtual obstacle at the right moment, and writes a report. No ros2 CLI."""
import json, math, os, re, signal, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String, Bool, Float32
from nav_msgs.msg import Odometry
from f110_msgs.msg import ObstacleArray, WpntArray
from rcl_interfaces.srv import SetParameters, GetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType, Log

REPORT = '/tmp/t3_report.json'
RE_INTEREST = re.compile(r'O_FREE|TRACKBOUNDS|Watchdog|watchdog|collision|Collision')
L_DEFAULT = 28.2648          # lap length [m], s_max + one wpnt spacing
S_WINDOW = (22.0, 26.0)      # arm window before spawning obstacle
OBS_S = 20.5
S_PASS = 21.6
D_ABORT = 1.0
T_RECORD_MAX = 60.0
T_WAIT_MAX = 120.0           # give up waiting for the s-window


def circdiff(a, b, L):
    x = (a - b) % L
    return min(x, L - x)


class T3(Node):
    def __init__(self):
        super().__init__('t3_recorder')
        self.t0 = time.time()
        self.L = L_DEFAULT
        self.phase = 'WAIT_SERVICES'
        self.fut = None
        self.notes = []

        # ---- data ----
        self.state = None
        self.state_seq = []          # (t, state, s)
        self.car = None              # (t, s, d, vs, vd)
        self.car_log = []
        self.obs_log = []            # (t, [(s_center,d_center,vs,is_static,id)])
        self.rosout = []             # (t, name, level, msg)
        self.collisions = []         # (t, bool) on /opponent_collision
        self.ot_flag6 = None
        self.set_results = {}
        self.t_obs = None            # when obstacle launched
        self.obs_proc = None
        self.armed_wrap = False      # saw s < 21.0 after obstacle
        self.t_pass = None
        self.abort = None
        self.t_record_start = None
        self.t_wait_s0 = None

        qos_ro = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(String, '/state', self.cb_state, 10)
        self.create_subscription(Odometry, '/car_state/frenet/odom', self.cb_car, 50)
        self.create_subscription(ObstacleArray, '/perception/obstacles', self.cb_obs, 20)
        self.create_subscription(Log, '/rosout', self.cb_rosout, qos_ro)
        self.create_subscription(Bool, '/opponent_collision', self.cb_coll, 10)
        self.create_subscription(WpntArray, '/global_waypoints', self.cb_gb, 1)

        self.cli_sp = self.create_client(SetParameters, '/spline_planner/set_parameters')
        self.cli_ct = self.create_client(SetParameters, '/controller/set_parameters')
        self.cli_ot = self.create_client(GetParameters, '/ot_interpolator/get_parameters')
        self.cli_sp_get = self.create_client(GetParameters, '/spline_planner/get_parameters')
        self.cli_ct_get = self.create_client(GetParameters, '/controller/get_parameters')
        self.probe_ok_t = None

        self.create_timer(0.05, self.tick)
        self.log('recorder up, waiting for /spline_planner and /controller')

    # ---------- helpers ----------
    def t(self):
        return time.time() - self.t0

    def log(self, m):
        print('[%7.2f] %s' % (self.t(), m), flush=True)

    def dparam(self, name, val):
        return Parameter(name=name,
                         value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                              double_value=float(val)))

    # ---------- callbacks ----------
    def cb_gb(self, m):
        if m.wpnts and self.L == L_DEFAULT:
            n = len(m.wpnts)
            smax = m.wpnts[-1].s_m
            self.L = smax + smax / max(n - 1, 1)
            self.log('lap length from /global_waypoints: %.4f m (%d wpnts)' % (self.L, n))

    def cb_state(self, m):
        if m.data != self.state:
            s = self.car[1] if self.car else float('nan')
            self.state_seq.append((round(self.t(), 2), m.data, round(s, 3)))
            self.log('STATE %s  (s=%.2f)' % (m.data, s))
            self.state = m.data

    def cb_car(self, m):
        s = m.pose.pose.position.x
        d = m.pose.pose.position.y
        vs = m.twist.twist.linear.x
        vd = m.twist.twist.linear.y
        self.car = (self.t(), s, d, vs, vd)
        if self.t_record_start is not None:
            self.car_log.append((round(self.t(), 3), round(s, 4), round(d, 4),
                                 round(vs, 4), round(vd, 4)))

    def cb_obs(self, m):
        if self.t_record_start is None:
            return
        obs = [(round(o.s_center, 4), round(o.d_center, 4), round(o.vs, 3),
                bool(o.is_static), int(o.id)) for o in m.obstacles]
        self.obs_log.append((round(self.t(), 3), obs))

    def cb_rosout(self, m):
        if RE_INTEREST.search(m.msg):
            self.rosout.append((round(self.t(), 3), m.name, int(m.level), m.msg))

    def cb_coll(self, m):
        if m.data:
            self.collisions.append((round(self.t(), 3), True))

    # ---------- phase machine ----------
    def tick(self):
        p = self.phase
        if p == 'WAIT_SERVICES':
            if (self.cli_sp.service_is_ready() and self.cli_ct.service_is_ready()
                    and self.cli_sp_get.service_is_ready() and self.cli_ct_get.service_is_ready()):
                self.log('param services ready -> probing declarations')
                self.phase = 'PROBE_SP'
            elif self.t() > T_WAIT_MAX:
                self.finish('timeout waiting for /spline_planner + /controller param services')

        elif p == 'PROBE_SP':
            self.fut = self.cli_sp_get.call_async(
                GetParameters.Request(names=['evasion_dist']))
            self.phase = 'PROBE_SP_W'

        elif p == 'PROBE_SP_W' and self.fut.done():
            t = self.fut.result().values[0].type if self.fut.result().values else 0
            if t == ParameterType.PARAMETER_NOT_SET:
                self.probe_ok_t = None
                self.phase = 'PROBE_SP'
            elif self.probe_ok_t is None:
                self.probe_ok_t = self.t()
                self.log('spline_planner has declared evasion_dist (=%.3f); settling'
                         % self.fut.result().values[0].double_value)
                self.phase = 'PROBE_SP_W2'
            else:
                self.phase = 'SET_SP'

        elif p == 'PROBE_SP_W2':
            if self.t() - self.probe_ok_t > 1.5:
                self.phase = 'SET_SP'

        elif p == 'PROBE_CT':
            self.fut = self.cli_ct_get.call_async(
                GetParameters.Request(names=['blind_trailing_speed']))
            self.phase = 'PROBE_CT_W'

        elif p == 'PROBE_CT_W' and self.fut.done():
            t = self.fut.result().values[0].type if self.fut.result().values else 0
            if t == ParameterType.PARAMETER_NOT_SET:
                self.probe_ok_t = None
                self.phase = 'PROBE_CT'
            elif self.probe_ok_t is None:
                self.probe_ok_t = self.t()
                self.log('controller has declared blind_trailing_speed (=%.3f); settling'
                         % self.fut.result().values[0].double_value)
                self.phase = 'PROBE_CT_W2'
            else:
                self.phase = 'SET_CT'

        elif p == 'PROBE_CT_W2':
            if self.t() - self.probe_ok_t > 1.5:
                self.phase = 'SET_CT'

        elif p == 'SET_SP':
            r = SetParameters.Request(parameters=[self.dparam('evasion_dist', 0.25)])
            self.fut = self.cli_sp.call_async(r); self.phase = 'SET_SP_W'

        elif p == 'SET_SP_W' and self.fut.done():
            res = self.fut.result().results[0]
            self.set_results['spline_planner.evasion_dist=0.25'] = (res.successful, res.reason)
            self.log('set evasion_dist=0.25 -> %s %s' % (res.successful, res.reason))
            self.probe_ok_t = None
            self.phase = 'PROBE_CT'

        elif p == 'SET_CT':
            r = SetParameters.Request(parameters=[self.dparam('blind_trailing_speed', 0.8)])
            self.fut = self.cli_ct.call_async(r); self.phase = 'SET_CT_W'

        elif p == 'SET_CT_W' and self.fut.done():
            res = self.fut.result().results[0]
            self.set_results['controller.blind_trailing_speed=0.8'] = (res.successful, res.reason)
            self.log('set blind_trailing_speed=0.8 -> %s %s' % (res.successful, res.reason))
            self.phase = 'GET_OT'

        elif p == 'GET_OT':
            if not self.cli_ot.service_is_ready():
                return
            r = GetParameters.Request(names=['Overtaking_sector6.ot_flag',
                                             'Overtaking_sector6.start',
                                             'Overtaking_sector6.end'])
            self.fut = self.cli_ot.call_async(r); self.phase = 'GET_OT_W'

        elif p == 'GET_OT_W' and self.fut.done():
            v = self.fut.result().values
            self.ot_flag6 = {'ot_flag': v[0].bool_value,
                             'start': v[1].integer_value, 'end': v[2].integer_value}
            self.log('ot_interpolator Overtaking_sector6 = %s' % self.ot_flag6)
            if not self.ot_flag6['ot_flag']:
                self.finish('Overtaking_sector6.ot_flag is False - aborting before obstacle')
                return
            self.log('waiting for car s in [%.1f, %.1f]' % S_WINDOW)
            self.t_wait_s0 = self.t()
            self.phase = 'WAIT_S'

        elif p == 'WAIT_S':
            if self.car and S_WINDOW[0] <= self.car[1] <= S_WINDOW[1]:
                self.log('s=%.2f in window -> launching virtual obstacle at s=%.1f; '
                         'tracking stopped' % (self.car[1], OBS_S))
                self.phase = 'SPAWN'
            elif self.t() - self.t_wait_s0 > T_WAIT_MAX:
                st = 'no /car_state/frenet/odom' if not self.car else 's=%.2f' % self.car[1]
                self.finish('timeout waiting for s window (%s)' % st)

        elif p == 'SPAWN':
            env = dict(os.environ)
            self.obs_proc = subprocess.Popen(
                ['ros2', 'launch', 'opponent_publisher', 'opponent_publisher_launch.xml',
                 'start_s:=20.5', 'type:=virtual', 'constant_speed:=True', 'speed_scaler:=0.0'],
                stdout=open('/tmp/t3_obstacle.log', 'w'), stderr=subprocess.STDOUT,
                env=env, preexec_fn=os.setsid)
            self.t_obs = self.t()
            self.t_record_start = self.t()
            self.log('obstacle launch pid %d at t=%.2f; recording'
                     % (self.obs_proc.pid, self.t_obs))
            self.phase = 'RECORD'

        elif p == 'RECORD':
            if self.car:
                _, s, d, _, _ = self.car
                if abs(d) > D_ABORT:
                    self.finish('ABORT: |d| = %.3f m > %.1f m at s=%.2f' % (abs(d), D_ABORT, s))
                    return
                if not self.armed_wrap and s < 21.0:
                    self.armed_wrap = True
                    self.log('armed: s=%.2f < 21.0 (car behind the obstacle)' % s)
                elif self.armed_wrap and s >= S_PASS:
                    self.t_pass = self.t()
                    self.finish('car passed s=%.1f at t=%.2f (s=%.2f)' % (S_PASS, self.t_pass, s))
                    return
            if self.t() - self.t_record_start > T_RECORD_MAX:
                self.finish('60 s record limit reached')

    # ---------- teardown ----------
    def finish(self, reason):
        if self.phase == 'DONE':
            return
        self.phase = 'DONE'
        self.abort = reason
        self.log('FINISH: %s' % reason)
        self.analyse()
        self.restore()
        self.stop_obstacle()
        self.log('report written to %s' % REPORT)
        raise SystemExit(0)

    def restore(self):
        for cli, name, val in ((self.cli_sp, 'evasion_dist', 0.1),
                               (self.cli_ct, 'blind_trailing_speed', 1.5)):
            if not cli.service_is_ready():
                self.log('RESTORE FAILED (service gone): %s' % name); continue
            f = cli.call_async(SetParameters.Request(parameters=[self.dparam(name, val)]))
            rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)
            ok = f.result().results[0].successful if f.result() else False
            self.set_results['restore %s=%s' % (name, val)] = (ok, '')
            self.log('restored %s=%s -> %s' % (name, val, ok))

    def stop_obstacle(self):
        if self.obs_proc and self.obs_proc.poll() is None:
            os.killpg(os.getpgid(self.obs_proc.pid), signal.SIGINT)
            time.sleep(3)
            if self.obs_proc.poll() is None:
                os.killpg(os.getpgid(self.obs_proc.pid), signal.SIGKILL)
            self.log('obstacle stopped')

    def analyse(self):
        rep = {'reason': self.abort, 'lap_length_m': self.L,
               'ot_sector6': self.ot_flag6, 'param_sets': self.set_results,
               't_obstacle': self.t_obs, 't_pass_21_6': self.t_pass,
               'state_sequence': self.state_seq}

        # max |d| during the recorded pass
        if self.car_log:
            mx = max(self.car_log, key=lambda r: abs(r[2]))
            rep['max_abs_d'] = {'d': mx[2], 't': mx[0], 's': mx[1]}
        else:
            rep['max_abs_d'] = None

        # min |d_car - d_obs| while |s_car - s_obs| < 0.3
        best = None
        samples = 0
        for t, obs in self.obs_log:
            car = min(self.car_log, key=lambda r: abs(r[0] - t)) if self.car_log else None
            if not car or abs(car[0] - t) > 0.2:
                continue
            for s_o, d_o, vs_o, stat, oid in obs:
                ds = circdiff(car[1], s_o, self.L)
                if ds < 0.3:
                    samples += 1
                    dd = abs(car[2] - d_o)
                    if best is None or dd < best['min_abs_dd']:
                        best = {'min_abs_dd': round(dd, 4), 't': t, 's_car': car[1],
                                'd_car': car[2], 's_obs': s_o, 'd_obs': d_o,
                                'ds': round(ds, 4), 'obs_id': oid, 'obs_vs': vs_o}
        rep['close_pass'] = best
        rep['close_pass_samples'] = samples

        # rosout counts
        o_false = [r for r in self.rosout if 'O_FREE False' in r[3]]
        tb = [r for r in self.rosout if 'TRACKBOUNDS' in r[3]]
        wd = [r for r in self.rosout if re.search('[Ww]atchdog', r[3])]
        col = [r for r in self.rosout if re.search('[Cc]ollision', r[3])]
        rep['counts'] = {'O_FREE_False': len(o_false), 'TRACKBOUNDS': len(tb),
                         'watchdog': len(wd), 'rosout_collision': len(col),
                         'opponent_collision_true': len(self.collisions)}
        rep['watchdog_lines'] = wd[:20]
        rep['collision_lines'] = col[:20]
        rep['o_free_first'] = o_false[:3]
        rep['trackbounds_first'] = tb[:3]

        # stalls: |vs| < 0.1 for > 0.5 s, and frenet-odom gaps > 0.5 s
        stalls, gaps = [], []
        run = None
        prev_t = None
        for t, s, d, vs, vd in self.car_log:
            if prev_t is not None and t - prev_t > 0.5:
                gaps.append({'from': prev_t, 'to': t, 'gap_s': round(t - prev_t, 3)})
            prev_t = t
            if abs(vs) < 0.1:
                run = run or t
            else:
                if run is not None and t - run > 0.5:
                    stalls.append({'from': run, 'to': t, 'dur_s': round(t - run, 3)})
                run = None
        if run is not None and self.car_log[-1][0] - run > 0.5:
            stalls.append({'from': run, 'to': self.car_log[-1][0],
                           'dur_s': round(self.car_log[-1][0] - run, 3)})
        rep['stalls_over_0_5s'] = stalls
        rep['odom_gaps_over_0_5s'] = gaps
        rep['n_car_samples'] = len(self.car_log)
        rep['n_obs_samples'] = len(self.obs_log)

        with open(REPORT, 'w') as f:
            json.dump(rep, f, indent=1)
        with open('/tmp/t3_timeseries.json', 'w') as f:
            json.dump({'car': self.car_log, 'obs': self.obs_log,
                       'rosout': self.rosout}, f)
        print(json.dumps(rep, indent=1), flush=True)


def main():
    rclpy.init()
    n = T3()
    try:
        rclpy.spin(n)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        n.finish('interrupted')
    finally:
        try:
            n.stop_obstacle()
        except Exception:
            pass
        rclpy.shutdown()


if __name__ == '__main__':
    main()
