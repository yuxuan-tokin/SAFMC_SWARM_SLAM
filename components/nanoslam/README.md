# NanoSLAM component

Onboard graph SLAM for the ESP32-S3: ICP scan matching plus sparse least-squares pose-graph
optimisation. Hardware-independent; `main/slam_bridge.c` drives it from the flight tasks.

## Origin and license

The code is adapted from [ETH-PBL/NanoSLAM](https://github.com/ETH-PBL/NanoSLAM) (gap9-app,
Copyright (C) 2023 ETH Zurich, GPL-3.0; pinned reference in `../../../../references/NanoSLAM`)
via Duncan Lau's ESP32-S3 port (`SLAM-SAFMC`, branch `trying-to-implement-slam-test-1`, folder
`combine_2`, commit `f90097b`). It is distributed under the
[GNU GPL v3](https://www.gnu.org/licenses/gpl-3.0.html). Binaries built from this firmware must
be accompanied by, or offer, the corresponding source.

## Pipeline

| File | Role |
| --- | --- |
| `scan.c` | Project native axial depths with capture-time attitude, select zones within ±10° of world horizontal and reduce agreeing rows to one XY endpoint per column |
| `slam_graph.c` | Up to 64 poses, their raw odometry poses and scans (scans in PSRAM) |
| `icp/icp_line.c` | Point-to-line ICP (default), ported from `laptop/offline_slam.py` |
| `icp/icp.c` | Point-to-point ICP with SVD (ETH/Friess), selectable |
| `slam.c` | ICP constraints between consecutive scans and to the closest earlier pose (loop closure), gated on correction size and match quality, then `ls_slam_odometry` with raw-odometry edges and per-axis weights |
| `ls-slam/` | ETH Gauss-Newton solver: sparse H, reverse Cuthill-McKee ordering, sparse Cholesky, 3 iterations; per-axis edge weights added |

See the [onboard pipeline](../../README.md#slam-pipeline) for preprocessing,
timing, peer exchange and mapping. The [simulation repository](https://github.com/yuxuan-tokin/SAFMC-3D)
contains the replay comparisons.

## Differences from ETH NanoSLAM

Summary of everything that behaves differently from ETH's gap9-app, with the evidence for each.
Details follow in the sections below.

| # | ETH NanoSLAM | This implementation | Why |
| --- | --- | --- | --- |
| 1 | Point-to-point ICP (SVD) | Point-to-line ICP (`CONFIG_NANOSLAM_ICP_POINT_TO_LINE`, default on) | Point-to-point slides scans along walls (2.4 deg / 81 mm on resampled walls); maps 0.3-0.4 cm sharper on real flights |
| 2 | Odometry edges computed from the current pose estimates | Odometry edges from the raw (jump-free) PX4 poses | In flight the graph is solved, committed and solved again every 5 poses; ETH's form re-counts each earlier correction. Replay: halves the map twist on big flights |
| 3 | ICP edges 20x the information of odometry, in every axis (x, y, yaw alike) | Per-axis: odometry 8 cm / 0.125 deg, ICP 3 cm / 2 deg (`CONFIG_NANOSLAM_ETH_WEIGHTS` restores ETH) | PX4's gyro heading (<= 0.03 deg/s drift) is much better than one ICP match (+-1-2 deg, outliers to 8 deg); ETH's weights let ICP noise rotate whole maps 3-7 deg. Heading now follows PX4; ICP corrects position |
| 4 | Loop-closure constraints only; their off-diagonal Hessian entries are inserted (overwrite) | ICP constraints between consecutive scans as well as loop closures; entries accumulated | A consecutive-scan constraint shares its pose pair with an odometry edge; overwriting gave -20 instead of -21 and a wrong step |
| 5 | Sparse capacity 9 x MAX_SIZE; overflow halts the processor | Full lower triangle in PSRAM; overflow detected, solve rejected | A real 34-pose flight needed 1748 > 1728 entries |
| 6 | At most 50 constraints | 128 plus GRAPH_MAX_POSES, uploaded in chunks | A 43-pose flight produced at least 64 constraints; a lower cap drops loop closures |
| 7 | 8x8 only, 4 sensors | 8 sensors, 8x8 or 4x4; headings from the ToF angle table | Sensor ring and 4x4 profile support |
| 8 | Runs on a GAP9 co-processor; the STM32 host requests scan matches and reads poses back over SPI | Runs on the ESP32-S3 flight MCU; grid built onboard, optional graph upload after landing | Project hardware and design |
| 9 | ICP on world-frame points (rotation about the world origin) | ICP in a frame centred on the reference pose | PX4's origin drifts with removed position resets; on 2026-11-13 run 2 every pose sat ~77 m from it and point-to-line rejected all 68 matches as unobservable. Replay of that flight: 0/47 -> 33/47 consecutive, 0/21 -> 12/21 loops. Test: `test_end_to_end_room_loop_at(..., 80.0f)` |
| 10 | Beams with no return are dropped | Clear beams from qualifying rows inform the grid and are excluded from ICP | Prevents clearing through protected walls |

### Edge weighting and odometry (items 2 and 3)

Host replays of four 2026-11-08 8x8 flights with the drone's in-flight schedule (optimise and
commit every 5 poses, final pass after landing). Map rotation = mean wall angle relative to
PX4's frame; PX4's own heading was stable within ~2 deg on every flight. The "old" replay
reproduces what the drone actually produced in flight to 0.1 deg.

| Flight | Raw PX4 rotation | Old (ETH) | Raw odometry, ETH weights | Raw odometry + per-axis | Wall spread old / new |
| --- | --- | --- | --- | --- | --- |
| Small room, run 1 | +0.7 deg | -2.9 deg | -2.9 deg | **-0.7 deg** | 6.6 / 6.6 cm |
| Small room, run 2 | -4.8 deg | -5.7 deg | -6.0 deg | **-5.2 deg** | 6.6 / 6.6 cm |
| 4 x 5.5 m, run 7 (5 ms) | -1.2 deg | -6.2 deg | -3.3 deg | **-1.8 deg** | left wall 5.9 / 6.3 cm |
| 4 x 5.5 m, run 15 (10 ms) | -1.2 deg | -7.0 deg | -4.6 deg | **-4.5 deg** | left wall 5.4 / 5.4 cm |

Run 15 keeps about 3 deg of residual rotation; the remaining ICP heading evidence there is
consistently biased (sparse scans around takeoff).

**2026-11-13: odometry yaw sigma 1 deg -> 0.1 deg.** Run 16 (first flight with the per-axis
weights) still drifted off PX4's heading: PX4 stayed within 0.6 deg over the flight, but the
onboard solve rotated poses by up to 3.8 deg. Three early loop closures (6->1, 7->2, 8->2)
disagreed with PX4 by 3.9, 4.2 and 7.7 deg, and a chain of 1-deg odometry edges let them bend
the heading. 0.1 deg per 2 s edge matches PX4's measured drift (~0.06 deg per edge). Final-graph
replays of all ten 2026-11-08 flights against the onboard results as flown (runs 1-15 with ETH
weights, run 16 with 1 deg): the heading stays within 0.4 deg of PX4 (was 3-9 deg), the map's wall
angle stays within ~1.5 deg of the raw PX4 map (was up to 6.7 deg off), and wall sharpness is
unchanged within +-0.9 cm (all-wall spread, a coarser metric than the table above; run 16
6.5 -> 5.6 cm, run 6 5.3 -> 5.9 cm, the rest within 0.5 cm). The trade-off: SLAM can no longer correct a drifting PX4 heading (as
with IMU1's 0.3-0.5 deg/s drift on 2026-11-07), so check PX4's heading first if a map is curved.
Rotation already present in the raw PX4 map (heading at arm, ToF ring mount) is unaffected.

**2026-12-16 — Yaw weights after local-frame ICP.** The default per-edge yaw
sigmas are now 0.125° for odometry and 2° for ICP. The earlier results above
used the previous weights. In the two-flight replay, this reduced flight 40
collaborative position RMSE under the rear-wall heading assumption from
60.87 to 24.84 cm. Under the dataset fit it increased from 76.08 to 77.22 cm.
These are sensitivity tests on the same recordings. Use a common heading
reference at launch. Peer ICP does not reliably recover a 5° placement error.

Unit tests: `test_weights_reproduce_eth`, `test_per_axis_weights_keep_good_heading` (ETH 4.9 deg
vs per-axis 0.02 deg heading error), `test_repeated_passes_do_not_compound`,
`test_run16_heading_follows_px4` (run 16's real graph: 0.34 deg heading change, ICP still moves
poses by up to 26 cm).

## ICP method

`CONFIG_NANOSLAM_ICP_POINT_TO_LINE` (default on) uses `icp/icp_line.c`, a port of the
point-to-line ICP in `laptop/offline_slam.py`: it fits local wall lines in the reference scan and
minimises each point's distance to those lines, and rejects single-wall, low-overlap or poor-fit
matches. ETH's point-to-point ICP (`icp/icp.c`) pulls points onto individual old points;
because ToF zones hit different spots on a wall from each pose, it slides scans along walls (on
resampled synthetic walls: 2.4 deg / 81 mm error vs 0 for point-to-line). One deliberate
difference from the laptop version: a match whose final update is below 5 mm and 0.3 deg counts
as converged, because on real flights most strict-threshold failures were good matches
alternating at the millimetre level.

Host replay of the two 2026-11-08 rectangle flights (wall spread, lower is sharper):

| Flight | Raw PX4 | Point-to-point | Point-to-line |
| --- | --- | --- | --- |
| 1 | 8.8 cm | 6.8 cm | 6.5 cm |
| 2 | 7.9 cm | 7.0 cm | 6.6 cm |

## Tests

```bash
cmake -S components/nanoslam -B /tmp/nanoslam-build
cmake --build /tmp/nanoslam-build && ctest --test-dir /tmp/nanoslam-build --output-on-failure
```

### Experimental external peer targets (codex/external-peer)

An accepted peer observation sets a fixed shared-frame target for the matching local node during each solve. The optimizer uses the existing ICP standard deviations and wraps yaw residuals. When any such target is active it supplies the reference for the connected odometry chain. Otherwise the original pose-zero anchor applies. Diagnostic uploads still express a peer target relative to node zero for compatibility. Those exported edges cannot reproduce the unary solve.

Host placement sweep, 228 paired runs over three lightweight layouts and one Gazebo replay, no packet loss, 48 poses each. With opposite 2.5 degree yaw offsets on drones 1 and 2, mean trajectory RMSE fell from 68.48 to 26.57 cm. At 5 degrees all 16 exceeded 50 cm. Position-only mean RMSE increased from 30.49 to 30.66 cm. Four of 456 non-reference trajectories newly exceeded or reached 50 cm, including seed 17, drone 2, Y offset -20 cm (20.91 to 65.56 cm). A single inaccurate observation can move the full graph. Keep experimental pending validation. No flight or embedded timing tests.
