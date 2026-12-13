# IROS 2026 sim tests: results and evidence (AutoDRIVE, ASUF1tenth race stack, ros2-jazzy)

Tests ran 2026-12-08 to 12-10 in the Jazzy container with the AutoDRIVE bridge on a Humble host (WSL2). Paths below are relative to `proof/`. Home paths and the host name are redacted to `~`, `user` and `HOST`.

## Changes (separate branches)
| Change | Branch / commit | Evidence | Numbers |
|---|---|---|---|
| `detect` startup crash fixed: `glob_wpts_sub` gets its own `MutuallyExclusiveCallbackGroup`, and `detection_boundaries_marker = Marker()` is set in `__init__` | `fix/detect-pathcb-race` `b687a76` | before: `h2h_logs/h2h_launch.log` (`AttributeError ... detection_boundaries_marker`, detect.py:268); after: `h2h_logs/h2h_detectfix.log` | after the fix, detect stayed alive for 120 s with the same PID and no errors; 232 `/perception/detect_bound` and 25 `raw_obstacles` msgs |
| 9 overtaking sectors for iros_2026, `ot_flag` true only on sector 6 (idx 150–217, 6.77 m main straight) | `feat/iros2026-ot-sectors` `1aa387f` | `container_tmp/slicer.log` (raw slicer output, with the bogus `-1` breakpoint) | starts 0, 28, 50, 79, 104, 136, 150, 218, 258; last end 283 |

## Findings
| # | Finding | Evidence | Exact numbers |
|---|---|---|---|
| F1 | With `evasion_dist` 0.1 (default), the obstacle blocks its own overtaking spline | `h2h_logs/t3.log` (PP, `ot_flag` true) vs `h2h_logs/t3b_map.log` (MAP, `evasion_dist` 0.25) | **396 vs 0 `O_FREE False` lines.** All 396 report `obs dist to ot lane` 0.198–0.200 m, under `lateral_width_ot_m` 0.3. With 0.25 the sequence was `GB_TRACK → TRAILING` (gap 6.65 m) `→ OVERTAKE` 20 ms later |
| F2 | The PP controller never trails | `h2h_logs/t2.log`, `t3.log` | the car drove through the obstacle at 0.73–1.13 m/s; minimum gap 0.02 m (T2) and 0.00 m (T3) |
| F3 | MAP trails but stops short | `h2h_logs/t2_map.log` | stood at s = 3.50–3.53 with cmd 0, obstacle centre at s = 5.0: **1.47 m stopping gap** (1.22 m to the leading edge). Target 2.0 ± 0.3 m, so it misses by ~0.5 m |
| F4 | Periodic simulator time pause ("freeze") | `freeze_diagnosis.md`, `container_tmp/baseline.log`, `baseline_metronome.json`, `stall_probe.log`, `stall.npz`, `host/heartbeat_hb.txt` | **period 35.35 s** (base system only, freezes at 21.64 / 56.99 / 92.34 s), duration 3.16–3.57 s; 35.59 / 35.67 s with head-to-head. Header stamps jump 3.145 / 3.572 s while receive gaps stay ≤ 0.108 s. Host heartbeat: 6301 samples, max interval 20.8 ms, so the WSL VM did not pause |
| F5 | The freeze also happens with the car parked | `container_tmp/t3_rec9.log`, `t3_attempt9.json` | freezes at 4.95 s and 40.54 s after launch while held at zero speed |
| F6 | A stale-state safety stop prevents running off track during a freeze | no stop: `t3_recorder.log`, `t3_report.json`; with stop: `t3_rec1.log`, `t3_attempt1.json` | without the stop, a 3.134 s blackout gave \|d\| = 1.069 m (through the wall); with the stop, \|d\| = 0.374 m (152 zero commands on `/teleop`) |
| F7 | `opponent_tracker_params.yaml` is not applied to `detect` | read once during the detect-fix run | `/detect max_obs_size` = 0.5, the code default (the YAML says 1.0) |
| F8 | Humble ↔ Jazzy log spam ("sequence size exceeds remaining buffer") is harmless | — | `rmw_dds_common/Gid` is 24 B in Humble and 16 B in Jazzy; only graph introspection breaks, and data flows |

## Bugs (file:line on `ros2-jazzy`)
1. `perception/perception/detect.py:108,111,234,253,268`: `pathCb` shares a `ReentrantCallbackGroup`; a second call publishes the marker before it exists. **Fixed on `fix/detect-pathcb-race`.**
2. `controller/controller/controller/pp.py:145,228`: compares `self.state == "TRAILING"`, but `/state` carries `"StateType.TRAILING"`, so the trailing PID never runs under PP.
3. `supervisor/state_machine/state_machine/state_machine.py:234-236`: with `evasion_dist` 0.1, `ot_obs_dist` ≈ 0.2 < `lateral_width_ot_m` 0.3, so the obstacle always blocks its own spline (F1).
4. `perception/perception/detect.py:321`: the boundary cutoff is d_left − 0.1 inflation (1.483 m at s ≈ 11.3, where d_left = 1.58 m). The hairpin wall sits 0.10 m beyond it, which causes a phantom obstacle at s ≈ 11.3 (32 samples).
5. `controller/controller/controller/controller_manager.py:152,216` (with `allow_undeclared_parameters` at :71): the node blocks in `wait_for_messages()` before declaring its dynamic params. A `param set` during that window creates the param, and `declare_parameter` then raises `ParameterAlreadyDeclaredException`, which kills the controller.
6. `base_system/utilities/nodes/sector_tuner/sector_tuner/ot_sector_slicer.py:127`: `int(slider.val) - 1` records a `-1` breakpoint when the slider fires at 0, which gives a bogus sector with `start: -1`. The slider is labelled "S [m]" but holds an index.
7. `supervisor/stack_master/config/SIM/` has no `slam/f110_2d_loc.lua`, so `racecar_version:=SIM` makes cartographer FATAL (`container_tmp/cartographer/*FATAL*`).
8. The virtual obstacle is published with `is_visible=false`, so `blind_trailing_speed` (1.5 m/s) applies above `trailing_gap`. That is faster than the 0.2-scaled raceline speed.

**Correction to `freeze_diagnosis.md`:** its recommendation 2 (change the 6.9 s `lookup_transform` in `carstate_node`) is wrong. `get_slam_tf()` (`state_estimation/state_estimation/carstate_node.py:69-70`) is never called. The live loop uses a 0.01 s timeout (:112). Why `/car_state/*` gaps during a freeze is still unexplained.

## NOT achieved
- **No clean overtake in sector 6 was ever recorded,** and passing clearance was **never measured** (0 samples with |s_car − s_obs| < 0.3 m in every attempt). T3b's only pass happened unrecorded, while parameter CLI calls were running.
- The F3 stopping gap misses the 2.0 ± 0.3 m target. The braking-distance cause is unconfirmed.
- The freeze root cause in the simulator (Windows side) was **not found or fixed**. The safety stop lived only in a test recorder and was **not** added to the stack.
- Bugs 2–8 are **not fixed**. Neither the phantom fix (`boundaries_inflation` 0.25) nor the YAML-loading fix (F7) was tested; in attempt 9, `boundaries_inflation_set` = false.
- Invalid runs: `h2h_logs/t3b.log` (d = +10…+18 m, bad localization) and attempt 3 (\|d\| = 26.6 m). Attempt 3 was caused by a duplicate `autodrive_adapter` left over by the test harness's own `pkill` self-match, not by the stack.
- The recorder that produced `h2h_logs/t2*.log` and `t3*.log` was lost with an old scratchpad; only its output remains. The `raw_obstacles` rate (~0.2 Hz) was not investigated.

## Reproduce
Container env: `source /opt/ros/jazzy/setup.bash && source ~/ws/install/setup.bash`, `ROS_DOMAIN_ID=48`, Fast DDS UDP profile, AutoDRIVE bridge (Humble) connected.
1. Base system: `ros2 launch stack_master base_system_launch.xml sim:=True map_name:=iros_2026`. Do not pass `racecar_version:=SIM` (bug 7).
2. Head-to-head: `ros2 launch stack_master head_to_head_launch.xml ctrl_algo:=MAP` (or `PP` for F2), then stop `tracking`.
3. Obstacle: `ros2 launch opponent_publisher opponent_publisher_launch.xml type:=virtual constant_speed:=True speed_scaler:=0.0 start_s:=5.0` (`20.5` for sector 6).
4. F1: set `/state_machine ot_flag` true and count `O_FREE False` in `/rosout` with `/spline_planner evasion_dist` 0.1, then with 0.25. F3: `ot_flag` false, then read the standstill `s` from `/car_state/frenet/odom`.
5. F4/F5: run `container_tmp/monitor_only.py`, the teammate's `stall_probe.py` (`git show alofty/state-estimation/synpf-autodrive-localization:state_estimation/tools/stalls/stall_probe.py`) and a 20 ms host heartbeat for 2 min with the base system only. Look for stamp gaps without receive gaps.
6. F6 / sector-6 T3: `container_tmp/t3_rec3.py` (a single long-running node that sets parameters, holds or releases the car, applies the safety stop and spawns the obstacle). Avoid `ros2` CLI calls while driving.
