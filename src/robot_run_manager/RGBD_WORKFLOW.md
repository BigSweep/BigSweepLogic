# D455 use without live 3D mapping overhead

Restart Robot Run Manager and relaunch the robot stack to apply these settings. The desktop launcher uses /home/user/BigSweepLogic. No running robot processes were restarted by this change.

## Choose before starting the stack

The two GUI controls are independent and persist between manager sessions:

| Use D455 depth for navigation | Record RGB-D for offline mapping | Result |
| --- | --- | --- |
| Off | Off | Camera is not launched by the managed physical stack. LiDAR navigation remains available. |
| On | Off | Depth/IMU enabled, RGB disabled. A reduced-rate XYZ cloud feeds the local obstacle layer. Native camera images are not recorded. |
| Off | On | Native RGB, depth, IMU, calibration and camera TF are available for recording; camera obstacle layer and navigation-cloud node are disabled. |
| On | On | Local depth obstacle detection plus native RGB-D capture for offline reconstruction. |

Set these before Start Robot, Start Mapping, Demo Bringup or real Autonomous Exploration. Controls are locked while these stacks, pending startup, or recording are active: they do not hot-switch an obstacle source. To change camera mode, stop the stack, select the options, then relaunch. The navigation checkbox defaults on; RGB-D capture defaults off.

"Lightweight recording" independently excludes expensive debugging/visualization topics. It can stay on while RGB-D capture is selected. Clearing it adds visualization topics, not generated camera clouds or aligned-depth duplicates. Selecting RGB-D capture enables color for the stack even before a recording begins. Start Recording requires discovered publishers for the four native image/calibration topics; it reports missing sources rather than creating an apparently successful RGB-D run.

## Live processing

Native depth and optional color are configured at 640x480, 15 FPS. Vendor point-cloud generation, alignment and global depth decimation are disabled in managed stacks. Depth is recorded without navigation downsampling. Synchronization is requested only when RGB-D capture is enabled. No RGB-D SLAM, image compression or dense map assembly is added to the live robot.

A separate d455_navigation_cloud.py node reads rectified depth and its projection calibration. At most 5 times per second, when a subscriber needs it, it produces XYZ-only points from the nearest valid return in each 2x2 pixel block. The original pixel coordinate is retained for projection. Invalid depths and ranges outside 0.15–4.0 m are excluded. This reduces cloud samples by at least fourfold at normal dimensions, then reduces its rate from the camera's 15 FPS to 5 Hz. A 640x480 cloud is bounded by 76,800 XYZ points (921,600 bytes) before range filtering. No RGB texture matching is performed. Topic: /camera/d455/navigation/points.

The local D455 obstacle layer subscribes to this topic, retaining the prior configured obstacle height/range limits. LiDAR obstacle layers, localization and wheel-odometry fusion are unchanged. The cloud uses optical-frame timestamps and TF for mounting; it rejects inconsistent calibration, unsupported depth encodings, truncated images and stale locally received frames. /diagnostics reports whether cloud output is stale when a subscriber demands it.

Five-Hz forward camera updates are an operating tradeoff, not a proven safety improvement. Validate small/low/thin obstacles, overhangs, clearing behavior and stopping distance at the intended speed before adopting this profile for normal autonomous operation. The camera supplements the LiDAR; do not infer reliable glass, drop-off, or all-direction detection from it. Additional camera processing can be deliberately enabled in the standalone launch, but managed navigation keeps the expensive vendor cloud off.

## What is saved for reconstruction

With RGB-D capture selected, each recording requests:

- /camera/d455/color/image_raw and /camera/d455/color/camera_info
- /camera/d455/depth/image_rect_raw and /camera/d455/depth/camera_info
- /camera/d455/color/metadata and /camera/d455/depth/metadata when offered by the driver
- Existing /tf, /tf_static, /odom, wheel odometry, LiDAR, camera IMU and diagnostic evidence

Both native camera calibrations and the transforms between their optical frames are needed: raw depth is not assumed to be registered to color. The run captures the camera launch file and prioritizes live camera, navigation-cloud and robot-state-publisher parameter snapshots. calibration/runtime/manifest.json reports parameter capture failures; no snapshot is guaranteed to complete when services fail.

Generated clouds, aligned depth copies and RGBD composite messages are omitted from the bag. They can be derived from the images, projection/distortion calibration and transforms offline. Standard 16UC1 ROS depth is metric millimeters; 32FC1 depth is meters. Missing frames or incorrect physical mounting calibration cannot be recovered by reconstruction.

After the bag closes, rgbd_audit.json checks that the native image/calibration topics, static/dynamic TF and odometry actually have messages. An "inputs_present" result is only a presence check: it does not validate timing synchronization, calibration accuracy, map quality or absence of frame loss. Its audit runs outside the GUI event loop.

## Offline mapping

Transfer the complete run directory. Replay the images and transforms with bag timing; perform depth-to-color alignment and image pairing offline, then run a suitable RGB-D SLAM pipeline such as RTAB-Map. Use LiDAR/odometry as motion inputs or constraints where configured, and use loop closures to correct drift. Simply placing every cloud at the wheel-odometry pose can smear walls: odometry is not ground truth. Generate/export the colored cloud, mesh or occupancy representation after optimization. Mapping software is not installed or launched by this change.

RGB-D capture still costs USB, memory and disk bandwidth. Uncompressed 640x480 RGB8 plus 16-bit depth at 15 FPS is about 23 MB/s before message/database overhead; actual formats/rates may differ. It deliberately avoids the additional large colored-cloud stream. When not collecting mapping data, leave RGB-D capture off and retain depth-only navigation if needed. Compress completed runs later if storage matters, rather than adding live compression load without measurement.

## RViz

All shipped project RViz configurations now default to 8 FPS, map/robot/current LiDAR, and at most one path. Camera image/cloud, TF-axis, odometry-history, costmap and debug marker displays start disabled; their configurations remain available to enable briefly when needed. Laser decay is zero. MPPI visualization and debug voxel-map publication are disabled in navigation defaults. Navigation update rates and the underlying costmap calculations are not slowed by lowering RViz rendering.

## Validation boundary

Projection tests cover units, byte order, padded rows, odd image dimensions, nearest-return selection, invalid pixels, calibration mismatch and idle/stale behavior. Launch tests resolve physical, capture-only, camera-off and simulation modes without starting motors. GUI tests exercise selection and missing-source rejection. A synthetic isolated ROS recording validates native inputs, reduced-rate cloud output and exclusion of derived clouds. An offline projection of a real recorded 320x240 depth frame took about 1.8 ms median on this machine; that is not a measurement of full-resolution live robot load. A live supervised obstacle test and matched-route deadline comparison remain necessary.
