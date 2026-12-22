# Onboard operation without internet or Wi-Fi

Mapping, localization, recording, joystick control and stop supervision run on the
robot computer. The desktop manager and camera-level launchers source
`tools/ros-local-env.sh`, which selects CycloneDDS, domain 0 by default, and
`tools/config/cyclonedds-local.xml`. That profile uses only Linux loopback `lo`,
local unicast discovery at 127.0.0.1, and no multicast. No DNS, gateway, Wi-Fi
address or internet service is required for communication among onboard nodes.
Run shell tools in the same environment:

```bash
source /opt/ros/humble/setup.bash
source /path/to/BigSweepLogic/tools/ros-local-env.sh
source /path/to/BigSweepLogic/install/setup.bash
```

On ROS Humble, ROS_LOCALHOST_ONLY=1 plus an explicit CycloneDDS loopback interface
causes duplicate interface selection. The helper uses ROS_LOCALHOST_ONLY=0 and
restricts transport through the explicit loopback-only XML instead. Do not remove
that XML or substitute a Wi-Fi interface. Sourcing the helper overrides inherited
DDS configuration. The desktop installer generates wrappers that use this helper.

Restart the manager and all robot ROS processes together after this update;
already-running nodes retain their original DDS domain/interface configuration.
A new terminal is required for shell-default changes. Do not mix local and old
Wi-Fi-bound sessions. Launching the GUI alone does not start hardware.

Local communication loss, stale sensors/encoders, driver faults, joystick command
expiry and supervisor loss still stop motion where required. They do not depend
on internet availability. A local drive-status warning means an onboard process
or ROS communication issue, not a failed internet check. SLAM Toolbox's word
"online" means processing live data, not using an internet service.

Recordings and maps are saved locally. Code download/upload, remote transfers,
and installing missing dependencies require a connection when explicitly used;
they are not prerequisites for local collection. Install/build dependencies and
prepare map/configuration files before entering the deployment area. Existing
cloud/remote-control sessions may disconnect without terminating locally launched
robot processes; loss of the actual command source must still stop manual motion.
Remote ROS nodes cannot participate through this local-only profile. Supporting
multiple onboard computers would require a separate, explicitly configured local
network profile, still without internet dependence.

Validation: run tools/test_ros_local_env.py after sourcing ROS. Its two-process
DDS exchange uses this exact XML, loopback unicast discovery and a private ROS
domain, without launching hardware. This verifies local transport and environment
overrides; it is not a physical Wi-Fi-disconnection driving test.
