# Hardware telemetry recorded with every new run

Restart Robot Run Manager to load the updated recorder. The desktop launcher uses the BigSweepLogic workspace. Start Recording automatically starts hardware monitoring; no separate service, GPU toolkit, root privileges or new Python dependencies are required. Existing bags cannot acquire historical hardware measurements retrospectively.

## Files and bag topics

- `logs/hardware_inventory.json`: kernel/CPU model, physical-core and logical-CPU topology, graphics PCI devices/drivers, observer CPU affinity, recording-disk major/minor identity, whitelisted observer threading settings and measurement limits.
- `logs/resources.jsonl`: full one-second CPU/process/thread, memory, pressure, disk and cgroup records. Every record carries Unix and monotonic timestamps. GPU measurements are independently sampled every two seconds and include their own timestamp/age. Clock/temperature/power snapshots update every five seconds with their own timestamp.
- `logs/hardware_summary.json`: written at collector shutdown, reporting sample counts, error/truncated samples, maximum sampling gap, collection costs and GPU status counts.
- `/recording/hardware`: compact one-second String/JSON summaries inside the bag, including per-core CPU, pressure/disk/thermal/cgroup measurements, top eight CPU processes, top twelve CPU threads, top five I/O writers, top eight runnable-wait threads when available, and GPU data. Publication adds Unix and ROS timestamps for correlation.
- `/recording/hardware_inventory`: a reliable, transient-local inventory message, requested by the recorder with matching durability. A bag started after the observer's first inventory publication still receives the inventory.
- `metadata.json`: declares the files/topics/schema and captures manager-launched root PIDs plus process birth times. Console records also include the emitting managed process PID. Full task rows include parent PIDs and birth times, allowing launch descendants and GPU clients to be matched without storing command lines or environment dumps.

The ROS callback only publishes completed snapshots. CPU/filesystem collection and GPU probing run in separate background workers. Full sidecar logging can continue if the ROS event loop is delayed; the bag may then contain fewer compact snapshots. The sample age in `/recording/health`, per-record timestamps and shutdown summary help identify such gaps. No affinity, priority, clocks, GPU selection or kernel accounting settings are changed.

## What the measurements mean

CPU usage is derived from interval counter differences. A process/thread's 100% means one logical CPU, so a multithreaded process may exceed 100%. The first observation and counter resets are null baselines, not zeros. Guest CPU time is not counted twice. Per-core busy, I/O-wait and steal percentages are separate. A busy thread can migrate among cores, so inspect thread usage as well as per-core graphs.

Process counters are sampled for up to 512 visible processes. Thread detail targets managed launch descendants, ROS-like process names, the eight busiest CPU processes and the top three writers; the maximum is 4,096 threads. Thread affinity and context-switch snapshots refresh every five seconds and report their age. The task scan has a 350 ms budget, rotates process order after truncation and explicitly reports truncation and permission failures. Process names are kernel `comm` names and can be truncated; managed root/parent PIDs provide additional attribution. New or exited tasks between samples can be missed.

`/proc/PID/task/TID/schedstat` provides runnable scheduler-wait deltas only when kernel scheduler accounting is enabled. On this computer `/proc/sys/kernel/sched_schedstats` was **0** during verification. These thread waits are therefore marked unavailable/disabled, not reported as zero. The collector does not enable the setting. CPU pressure counters still measure system contention where supported, but cannot replace per-thread waiting or callback traces.

CPU/memory/I/O pressure records include kernel PSI averages and interval stall percentages. CPU `full` is not meaningful at system scope on current kernels; use CPU `some`. Paging/swap counters accompany memory availability and dirty/writeback memory. Observer cgroup CPU quota, cpuset and throttling counters are included with ancestor CPU limits where visible; other processes may belong to different cgroups. Permission-restricted fields remain missing/null with failure counts rather than becoming apparent idle capacity.

Disk measurements include throughput, read/write average request latency, I/Os in flight, average queue depth and I/O busy time. These are device interval statistics, not a histogram or per-write trace. All disks/partitions are listed independently: do not add partition totals to their parent disk. Use the inventory's recording-device identity to identify the relevant device. I/O busy percentage alone does not prove NVMe saturation; correlate latency, queues, PSI and recorder write activity.

CPU policy frequency/governor, temperature sensors, thermal throttle counters and available power-profile/supply information are read from sysfs. Unsupported sensors remain absent/null. Throttle counters can be exposed per sibling/core/package; do not add duplicate package counters together. Scaling frequency is an observation, not proof of why a deadline was missed.

## NVIDIA and Intel graphics

NVIDIA uses one `nvidia-smi -q -x` subprocess every two seconds with a 750 ms timeout. It records device utilization, memory-controller utilization, VRAM usage, temperature, SM clock, power when offered, performance state, clock-limit reasons, and compute/graphics process identities and memory. Unsupported driver fields are null, and absent tools, timeouts or driver errors have explicit status/reasons. Graphics processes are included, not only CUDA compute clients.

Integrated graphics use accessible `/proc/PID/fdinfo` DRM engine-time counters, labelled with driver, PCI device and client PIDs. Shared clients are deduplicated by device/driver/client ID. This can show that RViz is rendering through Intel even if NVIDIA is idle. It is **not global Intel GPU utilization** and does not quantify unavailable clients; absent counters mean unknown coverage, not idle hardware. DRM inspection prioritizes RViz and display-server clients and has a 150 ms/2,048-descriptor budget and reports truncation and access failures. Engine totals can be differenced across matching client identities and timestamps; engines can have multiple execution instances, so avoid treating every ratio as a whole-GPU percentage.

An active GPU process does not prove a ROS algorithm uses GPU acceleration. Humble MPPI remains CPU-based. These measurements reveal where work runs; they do not automatically move work to a GPU.

## Cost and validation

Each sample logs collection wall time and worker CPU time. GPU probes also log child-process CPU time. Detailed task lists stay in sidecar files; the bag gets bounded top-task lists. This is interval monitoring, not continuous scheduler tracing. Brief 100 ms deadline misses may still need a short targeted ROS callback/Linux scheduling trace after telemetry identifies a likely cause.

An isolated six-second recording test verified hardware summaries, a late-delivered inventory, detailed sidecar task data, and clean shutdown. The initial test on this machine measured roughly 40–60 ms CPU time per one-second CPU/process sample, plus the separately reported GPU-probe cost. This is not a stressed navigation benchmark; check collector overhead, truncation, sample age and missed deadlines on the next real route. GPU queries and full per-process monitoring are not free.

Compare matched routes with navigation only, lightweight recording, and RGB-D recording. Preserve complete run directories, not only the bag, because full per-thread detail lives beside it.
