# Recording diagnostics and stable operation

Restart Run Manager to load these changes. For the current camera modes, native-image recording policy and reduced-rate obstacle cloud, see [RGB-D workflow](RGBD_WORKFLOW.md). Start Recording now defaults to **Lightweight recording**; uncheck it before starting a run to include visualization topics. Select the separate RGB-D capture control to retain camera images for mapping. Generated camera clouds and aligned-depth duplicates are omitted in either mode. The exact selected topics and profile are saved in metadata.json. The light profile keeps scans, wheel/filtered odometry, IMU, TF, commands, map, action feedback and logging. It excludes trajectory/particle visualization and bulky costmap grids. Camera images/calibration are retained only when RGB-D capture is selected. It changes recording subscriptions, not sensor enablement or control behavior.

Each new run includes:

- bag/: recorded topics, including /rosout, /diagnostics, /diagnostics_agg and /recording/health when published.
- recording_qos.yaml: best-effort, volatile, deep queues for logging/diagnostic subscriptions to accommodate mixed publisher QoS. This maximizes compatibility; it is not guaranteed delivery and does not retrieve pre-recording history.
- logs/console.jsonl: stdout/stderr chunks from manager-launched processes received while recording, with process name and receipt time. Includes recorder warnings and console-only TF filter messages. Processes started outside the manager are not covered. Chunk boundaries are not necessarily message boundaries.
- logs/rosout.jsonl: every received log severity with original timestamp, node, file, function and line.
- logs/diagnostics.jsonl: received WARN/ERROR/STALE diagnostic statuses and their key/value fields. Full diagnostic arrays remain requested in the bag.
- logs/health.jsonl: one-second counts, range validity, observed scan gaps over 200 ms or backward timestamps, last scan receipt age and latest observed dynamic TF header ages. Also published to /recording/health. TF ages are evidence, not a successful transform-chain lookup. Sensor/header ages assume system-time stamps; simulation clocks need separate interpretation.
- logs/publishers.jsonl: changed publisher identities/QoS every five seconds for /rosout, /scan, /tf and diagnostics. This reveals missing publishers, not their configured log severity.
- logs/resources.jsonl: one-second per-core CPU, process/selected-thread CPU/affinity, memory/pressure, disk-latency and cgroup counters, with independently refreshed GPU and thermal/frequency data. Compact summaries are recorded on /recording/hardware; inventory and shutdown summary files accompany the detail. See [Hardware telemetry](HARDWARE_TELEMETRY.md) for scope, unsupported counters, and overhead.

The observer runs independently of the bag writer and flushes each JSON line. It starts before the recorder and receives SIGINT after the recorder exits. Recorder and observer failures are surfaced in console/metadata. A graceful bag exit does not certify lossless capture. A crash or power failure can leave buffered data missing. Suppressed, throttled, disabled or compiled-out node logs cannot be recovered by recording /rosout. No global DEBUG setting is enabled: it can increase the load under investigation.

## Findings from run 2026-10-27-172731

Recorded serialized payload was 8.164 GB over approximately 199 seconds (~41 MB/s), excluding database overhead. Point clouds accounted for 4.155 GB (50.9%), color images 2.367 GB (29.0%), trajectory markers 0.951 GB (11.6%), depth images 0.452 GB (5.5%). Those four streams were approximately 97% of the payload. Serialization, memory copies and DDS processing add work beyond disk writes. This establishes substantial traffic, but not disk saturation.

There were 585 navigation-controller missed-10-Hz warnings and 11 D455 color low-rate diagnostics. Runtime MPPI settings were batch_size=1000, time_steps=56, model_dt=0.1, iteration_count=1, visualize=true. Visualization is debug work; its source and installed navigation configuration now use visualize=false for future launches. Existing saved run snapshots remain unchanged. No running navigation process was reconfigured.

## Simplify in this order

1. Use lightweight recording; close unnecessary RViz image/point-cloud/trajectory displays or run without RViz. Disabling a recording subscription does not necessarily stop point-cloud generation elsewhere.
2. Keep MPPI trajectory visualization disabled. Use depth-only navigation when camera obstacles are needed; enable native RGB-D capture only for mapping runs. Managed navigation uses the rate-limited XYZ cloud, not the vendor colored cloud. Preserve that depth source while its obstacle layer is enabled.
3. Compare the same route with no recording, lightweight recording, and full recording. Compare controller warnings, scan ages/gaps and resource measurements rather than warning count alone across runs of different duration. This isolates recording load from navigation load.
4. If deadlines persist, profile controller CPU and TF waiting. Consider reducing MPPI batch_size from 1000 to 500 in a controlled validation run while retaining the horizon initially. Verify path tracking and obstacle clearance before adopting it. Do not merely lower controller frequency: model_dt and control timing must remain consistent.
5. If memory pressure, heavy writeback or I/O stalls appear, remove unnecessary streams before changing queue sizes; more queue memory can retain older data and worsen latency. Investigate USB bandwidth/cables only when camera transport evidence supports it. For old-TF warnings, investigate timestamp agreement and TF continuity rather than assuming CPU load.

Occasional RViz-only drops affect display; repeated costmap/AMCL/SLAM drops can delay navigation information. The original 8% scan-registration/ODOM difference remains provisional and is not proven to result from missing frames.
