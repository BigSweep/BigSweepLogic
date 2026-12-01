# A1M8 tower vibration experiment — readiness and execution protocol

Requested experiment: stationary robot; 60-second measurement windows; 90-second pauses between motor-speed states; compare D455 IMU vibration and LiDAR scan health, refine around the best supported speed and repeat finalists.

## Readiness findings (2026-10-29)

- User identified the sensor as RPLIDAR A1M8.
- Slamtec SDK treats A1 as MotorCtrlSupportNone: a nonzero speed calls serial DTR to enable the motor; zero disables it. Its PWM/RPM commands are for other detected capabilities. Distinct nonzero software values do not constitute distinct A1 speed states.
- Slamtec A1 kit documentation describes MOTOCTL as the external motor-control input. A programmable external PWM connection is necessary for variable-speed testing when using the standard A1 USB arrangement.
- The retained ROS driver PID 15811 has /dev/ttyUSB0 open, but that device is deleted. Current /dev/lidar resolves to /dev/ttyUSB2, unclaimed in the inspected fuser output. It must be reconciled before accepting scan feedback. Do not run two drivers against one serial device.
- RealSense device discovery confirms D455 present (firmware 5.17.3.10). No RealSense streaming process or robot motor/navigation process was active in the inspected process list. Discovery alone does not validate live IMU timing or physical sensor mounting.
- No variable-speed hardware tests have been performed. No RPM/PWM commands, wiring modifications, or power-supply changes were made during this readiness check.
- Pending information: whether MOTOCTL is connected to an external programmable PWM controller, and if so its model/interface/pin and existing signal/power arrangement.

## Execution once an actual controllable motor interface is identified

1. Verify motor speed control and its manufacturer-supported electrical and operating limits for the connected hardware. Do not interpret the ROS scan_frequency parameter, a PWM integer, or scan acquisition duration as a verified RPM command/tachometer reading. Do not increase motor supply voltage as part of this experiment.
2. Keep wheel motion disabled and autonomous navigation stopped. Secure the tower/mount normally and avoid touching it while sampling. The D455 must be rigidly attached to the assembly whose vibration is being measured.
3. Start only the required IMU/scan acquisition, avoiding dense clouds, RViz and heavy system profiling during vibration comparisons. Retain raw accel, raw gyro, scans, diagnostic messages, timestamps and an explicit motor-state/event record.
4. Establish an IMU noise floor with LiDAR motor off, then a current-speed baseline. After each supported speed change and stabilization, record 60 seconds. Stop the LiDAR for a 90-second pause before the next state. Treat transition/settling data separately from the measurement window.
5. Compare gravity-removed acceleration RMS by axis and resultant, gyro RMS, power spectral density near the observed rotation frequency/harmonics, and scan timing/validity. Check sample rate, gaps, clipping, timestamps and wheel stationarity before accepting a run. Use the same mounting, filtering, analysis band and windows for every comparison. Reject settings with unstable scan operation even if vibration appears lower.
6. Use coarse-to-fine speed steps within verified limits rather than an unbounded continuous sweep. Repeat the baseline and best candidates to distinguish improvement from unrelated environmental vibration, warm-up or drift. Report the achieved scan rate and actual controller duty separately.
7. With no user-specified absolute vibration threshold, report relative improvement and repeatability; do not declare oscillation eliminated without measurement. If no setting produces a meaningful stable improvement, stop the sweep and investigate mounting stiffness, fasteners and rotor/bearing imbalance.
8. Stop the LiDAR and camera on interruption/fault, and preserve all completed runs and rejected-run reasons. Never leave an unverified speed running autonomously.

## Primary references

- https://github.com/Slamtec/rplidar_sdk/blob/master/sdk/src/sl_lidar_driver.cpp — checkMotorCtrlSupport and setMotorSpeed distinguish A1 DTR on/off from PWM/RPM-capable models.
- https://github.com/Slamtec/rplidar_sdk — SDK motor-control description for A1 versus A2/A3.
- https://wiki.slamtec.com/download/attachments/83066883/LM108_SLAMTEC_rplidarkit_usermaunal_A1M8_v2.2_en.pdf?api=v2&modificationDate=1677787496000&version=1 — A1 motor-control/MOTOCTL documentation.
