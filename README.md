# UREx SAFMC onboard SLAM

The ESP32-S3 builds a 2D occupancy map from eight ToF sensors and PX4 odometry.
The main changes are tilt-aware scan projection and optional peer scan sharing.
The laptop can display the grid computed on the drone.

[SAFMC-3D](https://github.com/yuxuan-tokin/SAFMC-3D) contains both simulators,
the experiment runners, the 3D viewer and the recorded comparisons.
This repository owns the onboard implementation and the supporting hardware tools.

## SLAM pipeline

```text
ToF depth + status ──┐
                     ├─ align capture times → select and project zones → assemble scan
PX4 XY + attitude ───┘                                                    ↓
Peer scans and poses → peer matches → pose graph ← odometry and local scan matches
                                            ↓
                             optimized poses → rebuild occupancy grid
```

The ESP32-S3 computes a horizontal map. Roll and pitch determine which
rays to use. The graph estimates north, east and yaw. Map corrections
do not steer PX4. The default bench configuration disables navigation.

## From a sensor frame to the shared map

1. **Start a run.** Arming resets the graph. Bench mode defaults to on and
   suppresses mission and navigation tasks and flight setpoints. Recording
   while disarmed is off by default. With collaboration configured, the
   first fresh odometry pose anchors the drone to its roster start pose.
2. **Timestamp each sensor.** Estimate mid-exposure from readiness and
   integration timing, then convert ESP time to PX4 boot time. Retain the
   last 32 horizontal position samples and 32 attitude samples separately.
3. **Align motion.** Take a snapshot and wait 60 ms for subsequent PX4
   messages. Interpolate XY and normalize the interpolated quaternion at
   each sensor timestamp. Reject invalid or unsynchronized frames, frames
   older than 100 ms at snapshot time, and unbracketed measurements or gaps
   over 110 ms. A rejected sensor contributes no hits or free-space votes.
4. **Project zones.** Rotate each zone and lens offset using the capture
   attitude. For accepted elevations, convert depth D to ray length
   D / (cos(column angle) × cos(row angle)) using sensor-relative angles.
   Supply native depth directly to scan_project_sensor. Converting it in
   the caller as well would place obstacles too far away.
5. **Reduce each column.** Require at least two status 5 or 9 hits from
   0.30 to 2.50 m with spread at most 0.10 m. Multiply median range by
   the mean horizontal ray components and add the lens and motion offsets.
   With no hits, at least two clear returns and no obstructed readings,
   mark a clear beam. Otherwise leave the column unknown.
6. **Build a node.** Express five snapshots spaced 80 ms apart relative
   to the node's first pose. At 8×8 this yields up to 320 endpoints.
   Store the scan, raw odometry and map pose every 1.5 s. Recording stops
   adding nodes at 64. Even a scan with no hits can consume a node.
7. **Match and optimize.** Every five nodes (nominally 7.5 s), if the
   optimizer is idle, attempt sequential point-to-line ICP, local loop
   closures and eligible peer matches. A pair needs at least 15 points
   per scan. Pose graph optimization combines accepted matches with
   odometry. Reject an in-flight solution moving the newest pose over
   0.50 m. Accepted poses update the map-to-odometry transform.
8. **Update the grid.** Store local and group observations as they arrive.
   Rebuild from corrected poses after optimization. Hit cells receive
   positive votes and traversed cells negative votes. The second pass
   limits clearing through likely walls. The grid is separate from PX4
   navigation. Send revised poses to peers for their grid updates.
9. **Finish.** On disarm wait for background work, then run a final solve
   for graphs with at least two poses without the in-flight shift limit.
   The optional debug upload exports graph data.

See [motion history](main/motion_history.c), [projection](components/nanoslam/scan.c),
[graph processing](components/nanoslam/slam.c) and [onboard scheduling](main/slam_bridge.c).

### Worked example of scan preprocessing

A sensor looking forward measures 1.00 m of axial depth to a flat wall.
For a zone 20° to the right and level, the ray length is 1.00 / cos(20°)
or 1.064 m. Its horizontal endpoint is 1.000 m forward and 0.364 m right
of the lens. For a forward lens 39 mm ahead of the origin, this becomes
(1.039, 0.364) m before motion compensation. This illustrates one ray.
The projector first requires agreeing rows and combines their directions.
A reading angled 12° above world horizontal is excluded even on a level drone.

### How constraints affect the graph

The raw odometry increments link successive nodes. ICP estimates relative
motion from overlapping scans. For local and peer ICP, both clouds use the
reference scan’s origin and axes before 3 cm voxel filtering. Local loop matching considers the nearest
earlier candidate at least five nodes back, under 1.5 m away and within
0.8 radians of heading. Point-to-line ICP rejects corrections over 30 cm
or 15° and applies fit and overlap checks. A failed match adds no ICP
constraint. Odometry still connects the poses.

The [default optimizer weights](components/nanoslam/slam.h) use 8 cm and
0.125° per odometry edge, and 3 cm and 2° per ICP edge. These are assumed
uncertainties, separate from the noise applied by any simulator. The
latest optimized pose composed with the inverse raw pose gives the
map-to-odometry transform for subsequent nodes.

## Shared peer scan storage

One map layer per drone owns up to 64 immutable scans. Only lower-ID peers
can supply ICP references. The local graph retains its own 64-node capacity.
The 64 most recent remote references keep their previous matching priority.
The optimizer then checks older unmatched scans by peer ID and node index.
At most one peer constraint is retained per non-anchor local pose. Revisions
update the target from the original measurement. The ICP thresholds, graph
weights, scan timing, token protocol and wire layout are unchanged.

The grid returns a stable scan address on successful insertion. Callers must
hold the peer mutex during import, optimization and session invalidation.
Invalidate peer references and reset their map layer within one critical
section. PC hosts must pass persistent geometry to slam_peer_scan_ref,
never a temporary receive packet.

The ESP32-S3 compiler reports 57,596 bytes for the optional peer graph,
down from 140,796 bytes at 37cec64. This saves 83,200 bytes (81.25 KiB)
when allocated. It excludes map layers, local graph, communications and
allocator overhead. More old matches can increase CPU time on large teams.

## Onboard group mapping

The ESP builds a 640 × 640 grid at 5 cm per cell, covering north and east
from −16 m inclusive to +16 m exclusive. Place the group origin near the
arena centre. Observations outside this window are clipped. The grid is
independent of navigation. Bench mode and recording triggers are unchanged.

1. Edit the example in [main/cslam_config.h](main/cslam_config.h) and replace
   the sentinel with the actual roster. Give each drone a unique ID (0–30)
   and reserved IPv4 address. Measure the first recorded position in metres
   and clockwise yaw in radians in the group's common frame. Use the same
   roster and firmware protocol on every drone. A single member is valid.
2. Set each build's DRONE_ID and enable NANOSLAM_CSLAM_ENABLED in menuconfig.
   Use a trusted AP with station isolation off. The lowest ID in each group
   recovers the token. The peer port defaults to UDP 5009. Do not mix runs.
3. On the configured host run this command for the lowest ID in the group,
   substituting its actual ID and group number.

   python laptop/grid_viewer.py --drone 0 --group 1

The viewer displays a finished grid on UDP 5010. Black means occupied,
white free, and grey unknown. GRID_VIEWER_MASK overrides preview senders.
The old post-flight graph upload requires NANOSLAM_DEBUG_UPLOAD.

Each group member sends its own scans and revised poses to all other members.
Only lower IDs contribute ICP references. Every ESP reconstructs its own
copy of the group map, using each owner/index once. Revisions replace poses.
The background worker rebuilds after new observations and committed pose
changes. A scan contributes at most one hit (+0.85) or miss (−0.40) per cell.
The [grid code](components/nanoslam/occupancy.c) stores these as +17 and −8.
Scores saturate at ±100. A score ≥13 is occupied, ≤−29 is free, and all others are unknown. Occupied requires probability above 65% and free
below 19.6%. No-target rays stop before protected walls. Grid snapshots
require about 1.52 MB plus 92 KB per group member in PSRAM, excluding the
SLAM graph and transport. A failed allocation logs an error. Groups can
temporarily disagree while updates arrive. A 25-member group requires
600 directional scan deliveries per full round, and token recovery can take
376 seconds. No 25-drone throughput guarantee. The existing 64-pose limit
still applies. Test on the bench before deployment.

## Token handover and recovery

Use wire version 3 on every group member. Older versions are rejected.
Every second each member sends a QUERY to every other member. REPLY
echoes the request ID. Both carry the leader session, generation, last
received and last confirmed forwarded rounds, and holding flag. A peer
remains online for 3.5 s after a matched reply.

1. The lowest ID starts each round. Each holder offers one pending scan
   and one rotating pose per online peer, then passes the token in ID order.
2. Try TOKEN up to three times, waiting 45 ms for each ACK. A duplicate
   gets another ACK without another turn.
3. After three timeouts send a fresh QUERY for that exact round. A matched
   receipt completes the transfer. A higher-ID recipient closes an unreceived
   round before replying negative, so delayed TOKENs cannot undo a skip.
   Continue to the next online member. The leader cannot be bypassed on return.
4. With no answer within 45 ms, stop granting turns. A peer that received
   the token can continue. If circulation stalls, only the lowest ID increments
   the generation after 1000 + 600 times the squared group size in ms since
   its last turn (6.4 s for three). Newer generations clear obsolete ownership
   through status exchanges and tokens. Disconnected peers can temporarily
   disagree. Recovery requires the lowest ID to remain available.

## What changed

- **Tilt compensation.** The old projector selected fixed middle rows. The
  new projector rotates every zone using the drone attitude at capture time.
  It selects zones within ±10° of world horizontal in each column. A tilted
  drone may use different rows across the same sensor. The projector also
  converts native axial depth into distance along each ray.
- **Peer gossip.** A token schedules direct UDP exchanges over a common Wi-Fi
  access point. Group members share their own scans and revised poses.
  All members can contribute to the grid. Only lower-ID peers supply fixed
  references for cross-drone ICP. Each drone optimizes its own trajectory.
  The lowest ID handles token recovery. A group can stall if that drone
  goes offline and the token is lost. See the roster setup below.
- **Matched rates.** The standard 8×8 profile samples ToF at 15 Hz and
  requests PX4 position and attitude at 15 Hz. ToF experiment profiles
  request their selected sensor rate. Equal rates still allow clock drift,
  message delays and different sensor capture times. Flight setpoints run
  separately at 20 Hz.

## UREX ESP32-S3 flight firmware

This repository contains the current ESP-IDF firmware for the UREX/NUS SAFMC drone. The review
snapshot integrates PX4 MAVLink telemetry, an eight-sensor VL53L5CX ToF ring, AprilTag camera
processing, Wi-Fi telemetry, and onboard NanoSLAM (ICP + pose-graph optimisation, ported from
ETH NanoSLAM via Duncan Lau's ESP32-S3 firmware).

> **Safety:** NanoSLAM is not flight-validated. It is read-only (it never sends setpoints and does
> not feed navigation). Keep `CONFIG_BENCH_MODE=y` for props-off work.

## Repository layout

| Path | Purpose |
| --- | --- |
| `main/` | ESP32-S3 application tasks and hardware integration |
| `components/nanoslam/` | NanoSLAM (GPL-3.0): ICP, sparse LS-SLAM solver, scan extraction, pose graph, host tests |
| `components/rjrp44__vl53l5cx/` | VL53L5CX driver with the project's ESP-IDF integration changes |
| `components/espressif__esp32-camera/` | Camera driver used by the AprilTag task |
| `components/esp-apriltag/` | AprilTag detector |
| `components/mavlink/` | MAVLink component and generated C headers |
| `laptop/` | Host-side mission, relay, visualization, and diagnostic tools |
| `UREX_INTEGRATION.md` | Integration status and known limitations |

Generated build output, editor databases, Python caches, and `sdkconfig.old` are intentionally
excluded from version control.

## Rectangle missions and timestamped recording

See [the staged experiment guide](config/experiments/README.md) for manual flight,
autonomous takeoff/landing, a rectangle with three-second corner holds and return
home/landing, and native ToF recording at 8×8 15 Hz and 4×4 30 Hz. The four-run
sequence disables ToF acquisition for the first two flights and enables all eight
sensors for the recording flights; NanoSLAM and camera tasks stay disabled.
The default mission is 1 m × 1 m, 0.5 m above takeoff, 0.3 m/s; dimensions are
command-line options. The 60 Hz eight-sensor profile exceeds the single 400 kHz
mux bus's payload capacity and is provided as a saturation experiment.

The normal firmware remains in bench mode. Isolated profiles distinguish passive
manual recording from explicitly commanded autonomous flight. No profile is
flashed automatically. The experiment firmware runs the full mission onboard;
Wi-Fi does not schedule its corners. Ports remain 5005 (configurable telemetry),
5006 (commands), and 5007 (native ToF plus optional legacy heatmap packets).

Telemetry now preserves the original 55-byte prefix, the 125-byte PX4 extension,
and an additive timing/mission extension (165 bytes total). The decoder still
accepts legacy packets. It reports position/velocity, attitude, original PX4 sample
timestamps, MAVLink TIMESYNC offset/RTT/lock, ESP microsecond uptime/boot ID, and
mission state. Autonomous missions require sync lock. Recorded frame-read timing
is distinguished from optical exposure time; the latter is not available from the
current polling interface. See the guide for accuracy limits and offline alignment.

```bash
# Record only PX4 telemetry; sends no flight commands.
python3 laptop/telemetry_monitor.py --duration 30 --output /tmp/urex-telemetry.csv
# Or collect telemetry plus native ToF in a new run directory.
python3 laptop/run_experiment.py --mode manual --drone-id 0 --record-tof
```

Use one receiver per UDP port. Do not run the standalone telemetry monitor beside
the experiment runner on the same port. Native frames are queued independently of
the telemetry snapshot rate. The legacy 203-byte 8×8 heatmap stream remains
optional; experiment profiles disable it to avoid duplicate traffic.

## Build

For offline ICP/PGO and a Nav2 occupancy grid from recorded experiment CSVs,
see [the two-stage laptop pipeline](laptop/OFFLINE_SLAM.md).

The latest hardware run used ESP-IDF 6.0.2 and a Seeed Studio XIAO ESP32S3 Sense.

```bash
git clone --recurse-submodules <repository-url>
cd nus_flight_app

idf.py set-target esp32s3
idf.py menuconfig
./scripts/idf_logged.sh build
```

Use `scripts/idf_logged.sh` instead of calling `idf.py` directly whenever terminal output must be
kept. Each invocation prints and saves the exact command, timestamp, Git revision,
output, and exit status. A sibling `.evidence` directory preserves the full commit ID, tracked
binary patch, untracked files, `sdkconfig`, defaults, partition/dependency inputs, and hashes of the
resulting ELF and binaries. This makes dirty development images reproducible without silently
committing unrelated work. Routine logs and evidence go into the ignored `run-logs/` directory so
they do not accidentally bloat Git history. Evidence can contain Wi-Fi credentials from
`sdkconfig`; keep it private or scrub secrets before sharing. Keep raw hardware logs local. Publish only reviewed, sanitized results in SAFMC-3D.

For a hardware run (monitor logs are saved under `run-logs/hardware/`):

```bash
./scripts/idf_logged.sh -p /dev/ttyACM0 flash monitor
```

Under **Drone Configuration**, replace `YOUR_WIFI_SSID`, `YOUR_WIFI_PASSWORD`, and the documentation
address `192.0.2.1` with local values if Wi-Fi telemetry is required. Serial-only bench logging does
not require Wi-Fi.

To give the drone a fixed address, enable **Use a static IPv4 address for the drone**
under **Drone Configuration** in `idf.py menuconfig`. For the current `172.20.10.0/28`
hotspot, the local `sdkconfig` uses:

```ini
CONFIG_WIFI_STATIC_IP=y
CONFIG_DRONE_STATIC_IPV4_ADDR="172.20.10.8"
CONFIG_WIFI_STATIC_GATEWAY="172.20.10.1"
CONFIG_WIFI_STATIC_NETMASK="255.255.255.240"
CONFIG_HOST_IPV4_ADDR="172.20.10.3"
```

The first address belongs to the drone; `CONFIG_HOST_IPV4_ADDR` belongs to the laptop
receiving its telemetry. Choose a unique drone address and reserve it or exclude it
from the hotspot's DHCP pool to avoid collisions. Match the gateway and subnet mask
to the actual network when switching hotspots. Disable `CONFIG_WIFI_STATIC_IP` to
restore DHCP. The UDP endpoints use numeric IPv4 addresses, so they do not need DNS.
Rebuild and flash after changing these settings.

Static addressing bypasses DHCP; the SSID, password, and a compatible 2.4 GHz access
point are still required. Wi-Fi disconnect logs include the numeric ESP-IDF reason
and a hint (for example, 201 means the access point was not found, and 202 means
authentication failed). An association message followed by no `Got IP` message
indicates that the link connected but IPv4 is not ready.

The review configuration keeps **Enable AprilTag camera task** disabled. MAVLink, ToF, Wi-Fi, and
NanoSLAM run on Core 0; no project task is started on Core 1 in bench mode. The camera code is
retained and both its detector and driver are assigned to Core 1 when the option is enabled later.

## Optional post-flight debugging

While armed, the drone records a pose and a 400 ms ToF scan every 1.5 s (64 poses = 96 s),
matches scans with ICP (consecutive scans and loop closures) and solves the pose graph with the
ETH sparse least-squares solver every 5 poses. After disarming it runs a final optimisation. With debug upload enabled,
the laptop can reconstruct a separate diagnostic map from the exported graph
(UDP `CONFIG_NANOSLAM_UPLOAD_PORT`, default 5008).

```bash
python3 laptop/nanoslam_receive.py            # leave running, then land and disarm
```

Each run is written to `results/slam/<profile>_run<N>_<date>_<time>/` (e.g.
`8x8_15hz_run3_20261108_154646`), the same name as that flight's `results/experiments/` recording: `overview.png` (raw vs optimised
trajectory, points, ICP constraints), `map/` (Nav2 `map.pgm` + `map.yaml`, optimised poses),
`map-raw/` (same with PX4 odometry, for comparison), `slam_result.npz`, CSVs, and
`packets.bin` (`--replay` rebuilds a run). To fly it, prepare a build with
`scripts/prepare_experiment.py --stage <stage> --profile 8x8_15 --slam`.

Host tests (no hardware):

```bash
cmake -S components/nanoslam -B /tmp/nanoslam-build
cmake --build /tmp/nanoslam-build
ctest --test-dir /tmp/nanoslam-build --output-on-failure
python3 -m pytest -q laptop/tests/test_nanoslam_receive.py
```

## Live ToF sensor heatmaps

The laptop viewer shows **all eight raw 8×8 grids** at once, with a shared distance
scale: **red is near, blue is far**. Every cell shows metres; `*` marks target
status 9 (weak signal). Invalid status/range pixels are grey. Frames are labelled
individually as fresh (up to 250 ms), recent (up to 1500 ms, dimmed), stale, offline,
or waiting. Stale/offline grids are cleared to grey rather than displaying old
obstacles as current measurements.

From the `nus_flight_app` directory:

```bash
python3 -m pip install matplotlib numpy
python3 laptop/tof_heatmap.py
```

The viewer listens on **UDP port 5007**. Set **Drone Configuration → Wifi SSID**,
**Wifi Password**, and **Laptop telemetry destination IPv4 address** (`CONFIG_HOST_IPV4_ADDR`, the laptop's Wi-Fi
IPv4 address), then build and flash the updated firmware using the logged workflow
above. The laptop and ESP32 must be on a network that allows them to reach one
another, and the laptop must accept inbound UDP 5007. USB is used for flashing;
this viewer receives the sensor frames over Wi-Fi. Close `tof_debug.py` before
starting the viewer because both listen on the same port.

The updated firmware sends one packet per sensor per 100 ms (80 packets/s for the
ring). **Reflash to see all eight sensors**: the older firmware sends only the front
sensor, leaving seven panels waiting. Packets preserve the original 199-byte prefix
and append a little-endian uint32 sender uptime, for 203 bytes total. This allows
the viewer to include the frame's age on the ESP32 before receipt. Repeated packets
with the same acquisition timestamp do not refresh the reading's age. The older
199-byte packets are accepted, but their initial age on the ESP32 is unavailable.
Reported ages include source age and host time since receipt; network transit time
cannot be measured from these unsynchronized clocks.

The viewer locks to the first valid sender to avoid combining two drones' sensors.
Specify a sender explicitly, change freshness thresholds, or preview without hardware:

```bash
python3 laptop/tof_heatmap.py --source 192.168.1.42 --fresh-ms 250 --recent-ms 1000
python3 laptop/tof_heatmap.py --demo
python3 laptop/tof_heatmap.py --demo --save /tmp/tof-preview.png
python3 -m unittest discover -s laptop -p test_tof_heatmap.py -v
```

Sensor labels use the mux channel and bearing clockwise from the nose. The front
index defaults to this checkout's `sdkconfig` (or Kconfig's default 0 if absent);
override it with `--front-idx 1` to match another board. Grids preserve raw row/column
order; individual sensor mounting rotation and lens mirroring are not corrected.
Hover over a cell to see its raw millimetres, target status, and frame age in the
Matplotlib status bar. The diagnostic range defaults to 50–4000 mm (`--min-mm` and
`--max-mm`); the flight navigation code separately gates ranges at 3000 mm.
Freshness labels describe sensor data, independently of valid target count.

Implementation evidence: target-status gating follows `main/tof_task.c` (statuses
5 and 9). The project paper-index query also found NanoSLAM's separate pixel
validity and distance matrices in [`papers/2309.12008.pdf`, PDF page 10](../../papers/2309.12008.pdf#page=10).
This is research context, not a competition requirement. The index reported
`missing-or-stale`; it was queried as-is without regenerating artifacts.

## Review focus

The most relevant project changes are the NanoSLAM bridge and upload in `main/slam_bridge.c`, ToF
acquisition and recovery in `main/tof_task.c`, PX4 pose handling (raw XY for SLAM while SLAM_JUMP_CORRECTION_ENABLED is 0)
in `main/mavlink_task.c`, and the SLAM implementation in `components/nanoslam/`. See `UREX_INTEGRATION.md` for the current
status and the paired mapping experiment above for reproduction steps and interpretation guidance.

## Interactive presentation

[Download the standalone HTML deck](https://raw.githubusercontent.com/yuxuan-tokin/SAFMC_SWARM_SLAM/main/docs/slides/index.html) or open docs/slides/index.html locally in Chrome. Choose from 17 saved experiments on slide 25 (lightweight default) or slide 28 (Gazebo default). Press Play to begin. The viewer uses recorded data and runs offline.
