# RGB-D implementation validation

- 105 functional tests passed across the run manager, projection, sensor-mode launches and camera launch tests (isolated ROS domain 217).
- Offscreen GUI initialization passed, with separate navigation and RGB-D controls and expected defaults.
- Synthetic recording test (domain 218): 104 native image pairs sent, 31 reduced-rate navigation clouds received; native image/calibration/TF/odometry inputs present in the bag; no derived clouds recorded. Recorder and cloud node exited cleanly.
- Actual recorded D455 320x240 metric-depth frame and calibration projected successfully: 14,384 XYZ points after reduction/range filtering; offline projection median 1.79 ms, 95th percentile 2.38 ms over 25 iterations. This is not a full-resolution live-load benchmark.
- Project source RViz configurations and installed views use 8 FPS and limited default displays. Source configurations in the alternate test_ws workspace were also updated for RViz.
- Packages rebuilt: generic_motor_driver, create2_demo and robot_run_manager in BigSweepLogic, the desktop launcher's workspace.

No hardware motion or live camera launch was performed. Supervised obstacle detection/clearing and stopping-distance validation, plus matched-route deadline/resource comparisons, remain to be performed before normal autonomous operation with the reduced navigation cloud. Offline map accuracy has not been evaluated.
