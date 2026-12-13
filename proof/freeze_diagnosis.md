# AutoDRIVE sim freeze: diagnosis

> **Correction (2026-12-13):** recommendation 2 below is wrong. `carstate_node.get_slam_tf()` (the 6.9 s `lookup_transform`, carstate_node.py:69-70) is never called; the live loop uses a 0.01 s timeout (:112). The cause of the `/car_state/*` gaps during a freeze is open. See SUMMARY.md.

**Date:** 2026-12-09
**Verdict:** periodic **simulator-side time pause**. Not a WSL VM pause, not a bridge
or DDS transport stall.

## Signature

With the base system only (no head-to-head, no controller or perception, car
stationary), the bridge's data stops advancing on a metronome:

| Freeze | t (s) | Interval | Duration |
|---|---|---|---|
| 1 | 21.64 | — | 3.17 s |
| 2 | 56.99 | **35.35 s** | 3.16 s |
| 3 | 92.34 | **35.35 s** | 3.57 s |

Period **35.35 s**, duration **3.2–3.6 s**. With head-to-head running the period was
35.59 / 35.67 s, so it is independent of driving load and of the extra Jazzy
participants. Durations observed across all runs: 3.13, 3.16, 3.17, 3.27, 3.42,
3.44, 3.47, 3.48, 3.57, 3.572 s.

## Decisive evidence: header stamp vs receive time

From `stall_probe.py` (teammate's tool, `RELIABLE depth=50`), logging both the
receive time and `header.stamp` of `/autodrive/roboracer_1/odom`:

```
receive gaps > 0.5 s:        0      (max 0.108 s, median 0.055 s = 18 Hz)
header-stamp gaps > 0.5 s:   2
  epoch 1796849248.527:  stamp gap 3.145 s,  receive gap 0.052 s
  epoch 1796849283.876:  stamp gap 3.572 s,  receive gap 0.052 s
```

Both epochs match the independently-recorded freeze epochs to the millisecond.

**Reading:** the bridge never stops delivering. Frames keep arriving every ~55 ms
right through the event (GT odom 18.3 Hz for 75 s, zero interruptions), but the
timestamps *inside* them jump forward by 3.1–3.6 s. The socket, the transport and
the bridge's publish loop are all healthy. What stops advancing is the simulator's
time and sensor data.

## Ruled out

**WSL VM pause.** A plain host-side heartbeat (no ROS, no DDS) writing
monotonic + wall clock every 20 ms: 6301 samples over 126.7 s, median interval
20.1 ms, p99 20.2 ms, **max 20.8 ms, zero gaps > 0.1 s**. All three freezes fell
inside that window. Independently, `stall_probe.py`'s in-process monotonic
watchdog reported **0 freezes** in 75 s inside the container. Two processes, one
on the host outside ROS entirely — neither paused.

**Bridge / DDS transport stall.** Receive gaps never exceeded 0.108 s on
`/autodrive/roboracer_1/odom`, `/scan` or `/odom` across a window containing two
freezes.

Note: `sequence size exceeds remaining buffer` (Fast DDS CDR deserialization
error, Humble host ↔ Jazzy container) does occur on this setup and was an earlier
suspect, but it is **not** the freeze mechanism — message flow is uninterrupted
through every freeze.

## Measurement caveat

An earlier finding — "all 7 state-pipeline topics stop simultaneously" — was an
**instrument artifact**. `stall_probe.py` received `/scan` (18.1 Hz) and `/odom`
with zero receive gaps over the same window in which a custom monitor node
recorded 3.2 s blackouts on those same topics. Seven independently-produced
topics appearing to stop within 44–109 ms of each other is the signature of a
single-threaded rclpy executor blocking (tf listener + 50 Hz timer), not of an
upstream failure. "Which topic stopped first" therefore has no answer: the
instrument was the thing stalling.

The `/car_state/*` gaps are real, but as a *consequence* —
`carstate_node.get_slam_tf()` calls `lookup_transform` with a **6.9 s** timeout,
so when sim stamps jump, that 80 Hz loop blocks waiting for a transform whose
timestamp has not arrived yet.

## Recommendations

1. **Root cause is simulator-side (Windows).** A ~35.35 s periodic, ~3.2–3.6 s
   pause in AutoDRIVE's time / sensor update. The fixed period and duration point
   at periodic engine work (GC, asset streaming, a physics or recording hitch).
   Nothing in the race stack can prevent it.
2. **Make the stack survive it.** Change `carstate_node`'s blocking
   `lookup_transform(..., Duration(seconds=6.9))` to timeout 0 and skip the cycle.
   That converts a 3.2 s state outage into a 3.2 s coast, and is likely the
   difference between T3 aborting and T3 completing.
3. **Keep the safety stop** (zero speed on `/teleop`, priority 100, when
   `/car_state/frenet/odom` is older than 0.5 s). It held the car at |d| = 0.374 m
   during a freeze versus 1.069 m — through the wall — without it.
4. **Use `stall_probe.py` for this class of bug**: separate process, reliable QoS,
   monotonic watchdog, stamp-vs-receive logging. It answered in 75 s what a
   custom monitor node got wrong three times.

## Data

- `/tmp/baseline_metronome.json`, `/tmp/stall.npz` (in container
  `asuf1tenth_racestack_ros2_jazzy`)
- `~/hb.txt` (host heartbeat)
- Tools: `git show alofty/state-estimation/synpf-autodrive-localization:state_estimation/tools/stalls/stall_probe.py`

`instrument_bridge.py` was **not** used: it patches
`~/ws/src/race_stack/.../autodrive_devkit/.../autodrive_bridge.py`, which does not
exist in this repo, while the running bridge comes from
`~/ros2_ws_2026/src/autodrive_devkit/` — outside the repo. The bridge file is
untouched and needs no restore.
