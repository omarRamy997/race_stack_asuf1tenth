#!/usr/bin/env python3
"""Baseline metronome monitor: base system only, no head-to-head, no driving.
Logs absolute epoch times so it can be correlated with a host-side heartbeat."""
import json, time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.duration import Duration
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import tf2_ros

DUR = float(__import__('sys').argv[1]) if len(__import__('sys').argv) > 1 else 120.0
OUT = '/tmp/baseline_metronome.json'
BLACKOUT = 0.5
SIGNALS = ['/autodrive/roboracer_1/lidar', '/scan', '/odom', '/early_fusion/odom',
           '/car_state/odom', '/car_state/frenet/odom', 'tf:map->base_link']


class Mon(Node):
    def __init__(self):
        super().__init__('baseline_monitor')
        self.t0 = time.time()
        self.last = {k: None for k in SIGNALS}
        self.n = {k: 0 for k in SIGNALS}
        self.bo = []
        self.open = {}
        self.bins = []
        self.bin_t = None
        self.bin_n = {k: 0 for k in SIGNALS}
        qs = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(LaserScan, '/autodrive/roboracer_1/lidar',
                                 lambda m: self.tap('/autodrive/roboracer_1/lidar'), qs)
        self.create_subscription(LaserScan, '/scan', lambda m: self.tap('/scan'), qs)
        self.create_subscription(Odometry, '/odom', lambda m: self.tap('/odom'), 20)
        self.create_subscription(Odometry, '/early_fusion/odom',
                                 lambda m: self.tap('/early_fusion/odom'), 20)
        self.create_subscription(Odometry, '/car_state/odom',
                                 lambda m: self.tap('/car_state/odom'), 20)
        self.create_subscription(Odometry, '/car_state/frenet/odom',
                                 lambda m: self.tap('/car_state/frenet/odom'), 50)
        self.buf = tf2_ros.Buffer(); self.lis = tf2_ros.TransformListener(self.buf, self)
        self.create_timer(0.02, self.tick)
        print('baseline monitor up, epoch_t0=%.3f, running %.0f s' % (self.t0, DUR), flush=True)

    def t(self):
        return time.time() - self.t0

    def tap(self, s):
        self.last[s] = self.t(); self.n[s] += 1; self.bin_n[s] += 1

    def tick(self):
        now = self.t()
        try:
            self.buf.lookup_transform('map', 'base_link', rclpy.time.Time(),
                                      Duration(seconds=0))
            self.tap('tf:map->base_link')
        except Exception:
            pass
        if self.bin_t is None:
            self.bin_t = now
        elif now - self.bin_t >= 1.0:
            self.bins.append((round(now, 1), dict(self.bin_n)))
            self.bin_n = {k: 0 for k in SIGNALS}; self.bin_t = now
        for s in SIGNALS:
            lr = self.last[s]
            if lr is None:
                continue
            if now - lr > BLACKOUT and s not in self.open:
                self.open[s] = lr
                ages = {k: (round(now - self.last[k], 3) if self.last[k] else None)
                        for k in SIGNALS}
                ev = {'signal': s, 't_last': round(lr, 3), 't_detect': round(now, 3),
                      'epoch_last': round(self.t0 + lr, 3), 'ages': ages}
                self.bo.append(ev)
                if s == '/autodrive/roboracer_1/lidar':
                    print('[%7.2f] FREEZE: bridge lidar last msg t=%.2f (epoch %.3f)'
                          % (now, lr, self.t0 + lr), flush=True)
            elif now - lr <= BLACKOUT and s in self.open:
                st = self.open.pop(s)
                for e in self.bo:
                    if e['signal'] == s and 'dur' not in e:
                        e['dur'] = round(now - st, 3)
                        e['epoch_resume'] = round(self.t0 + now, 3)
        if now > DUR:
            lid = [e for e in self.bo if e['signal'] == '/autodrive/roboracer_1/lidar']
            starts = [e['t_last'] for e in lid]
            rep = {'epoch_t0': self.t0, 'duration_s': DUR, 'msg_counts': self.n,
                   'n_freezes_bridge_lidar': len(lid),
                   'freeze_starts_t': starts,
                   'freeze_intervals': [round(starts[i+1]-starts[i], 2)
                                        for i in range(len(starts)-1)],
                   'freeze_durations': [e.get('dur') for e in lid],
                   'all_blackouts': self.bo, 'rate_bins': self.bins}
            json.dump(rep, open(OUT, 'w'), indent=1)
            print(json.dumps({k: rep[k] for k in
                              ('n_freezes_bridge_lidar', 'freeze_starts_t',
                               'freeze_intervals', 'freeze_durations', 'msg_counts')},
                             indent=1), flush=True)
            raise SystemExit(0)


def main():
    rclpy.init(); n = Mon()
    try:
        rclpy.spin(n)
    except (SystemExit, KeyboardInterrupt):
        pass
    rclpy.shutdown()


main()
