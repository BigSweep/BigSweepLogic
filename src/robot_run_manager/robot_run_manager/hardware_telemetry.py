# Copyright 2026 jjhollad
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Bounded Linux hardware telemetry; no affinity, clocks, or kernel settings change."""
import json
import os
from pathlib import Path
import platform
import shutil
import threading
import time

from robot_run_manager.hardware_gpu import gpu_sample


HARDWARE_TOPIC = '/recording/hardware'
INVENTORY_TOPIC = '/recording/hardware_inventory'


def read_text(path, default=None):
    try:
        return path.read_text().strip()
    except OSError:
        return default


def key_values(text):
    return {key.strip(): value.strip() for key, value in (
        line.split(':', 1) for line in (text or '').splitlines() if ':' in line)}


def parse_stat(text):
    """Parse /proc/PID/stat without assuming the command contains no spaces/parentheses."""
    close = text.rfind(')')
    fields = text[close + 2:].split()
    return {'name': text[text.find('(') + 1:close], 'state': fields[0],
            'ppid': int(fields[1]), 'cpu_ticks': int(fields[11]) + int(fields[12]),
            'priority': int(fields[15]), 'nice': int(fields[16]),
            'thread_count': int(fields[17]), 'start_ticks': int(fields[19]),
            'rss_pages': int(fields[21]), 'last_cpu': int(fields[36]),
            'realtime_priority': int(fields[37]), 'scheduling_policy': int(fields[38])}


def pid_identity(pid):
    """Retain process birth time so reused PIDs cannot inherit launch attribution."""
    try:
        return {'pid': int(pid), 'start_ticks': parse_stat((Path('/proc') / str(pid) / 'stat').read_text())['start_ticks']}
    except (OSError, ValueError, IndexError):
        return {'pid': int(pid), 'start_ticks': None}


def counter_delta(current, previous):
    if previous is None or current < previous:
        return None
    return current - previous


class HardwareSampler:
    """Read CPU/process/thread, pressure, disk and thermal evidence from proc/sysfs."""

    def __init__(self, directory, proc=Path('/proc'), sysfs=Path('/sys')):
        self.directory = Path(directory)
        self.proc = Path(proc)
        self.sysfs = Path(sysfs)
        self.hz = os.sysconf('SC_CLK_TCK')
        self.page_size = os.sysconf('SC_PAGE_SIZE')
        self.previous = {}
        self.last_ns = None
        self.slow = {}
        self.slow_time = 0.0
        self.process_scan_offset = 0
        self.thread_settings = {}

    def delta(self, key, value):
        result = counter_delta(value, self.previous.get(key))
        self.previous[key] = value
        return result

    def inventory(self):
        cpuinfo = key_values(read_text(self.proc / 'cpuinfo'))
        topology = {}
        for cpu in (self.sysfs / 'devices/system/cpu').glob('cpu[0-9]*'):
            topology[cpu.name] = {
                'physical_package_id': read_text(cpu / 'topology/physical_package_id'),
                'core_id': read_text(cpu / 'topology/core_id'),
                'thread_siblings_list': read_text(cpu / 'topology/thread_siblings_list')}
        graphics = []
        for card in (self.sysfs / 'class/drm').glob('card[0-9]*'):
            if '-' in card.name:
                continue
            device = card / 'device'
            graphics.append({'card': card.name, 'pci_bus_id': device.resolve().name,
                             'vendor': read_text(device / 'vendor'),
                             'device_id': read_text(device / 'device'),
                             'driver': (device / 'driver').resolve().name})
        device = self.directory.stat().st_dev
        return {
            'schema_version': 2, 'event': 'hardware_inventory',
            'sample_unix_ns': time.time_ns(), 'sample_monotonic_ns': time.monotonic_ns(),
            'kernel': platform.release(), 'machine': platform.machine(),
            'observer_process': {**pid_identity(os.getpid()), 'ppid': os.getppid()},
            'collector_thread_tid': threading.get_native_id(),
            'cpu_model': (cpuinfo.get('model name') or '').strip(),
            'logical_cpus': os.cpu_count(), 'cpu_topology': topology,
            'physical_cores': len({(v['physical_package_id'], v['core_id']) for v in topology.values()}),
            'observer_allowed_cpus': sorted(os.sched_getaffinity(0)),
            'clock_ticks_per_second': self.hz, 'page_size': self.page_size,
            'recording_device_major_minor': f'{os.major(device)}:{os.minor(device)}',
            'recording_block_device': (self.sysfs / f'dev/block/{os.major(device)}:{os.minor(device)}').resolve().name,
            'graphics_devices': graphics,
            'scheduler_wait_accounting_enabled': read_text(self.proc / 'sys/kernel/sched_schedstats'),
            'observer_environment_only': {key: os.environ.get(key) for key in (
                'OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS',
                'NUMEXPR_NUM_THREADS', 'RMW_IMPLEMENTATION')},
            'collection_policy': {'cpu_process_thread_interval_s': 1., 'gpu_interval_s': 2.,
                                  'thermal_frequency_interval_s': 5.,
                                  'max_processes': 512, 'max_threads': 4096,
                                  'process_scan_budget_s': .35,
                                  'thread_scope': 'managed launch descendants, ROS-like processes, top 8 CPU and top 3 I/O writers'},
            'limitations': [
                'CPU percentages are interval averages; short deadline stalls need targeted tracing.',
                'Process CPU percent uses one logical CPU as 100%; it can exceed 100%.',
                'Per-thread runnable wait requires enabled kernel sched_schedstats; not enabled by collector.',
                'DRM engine counters cover accessible clients, not global integrated-GPU utilization.',
                'GPU activity does not prove a particular ROS algorithm uses GPU acceleration.',
                'Only whitelisted observer threading variables are captured, not other process environments.'],
        }

    def cpus(self):
        result = {}
        for line in (read_text(self.proc / 'stat', '')).splitlines():
            fields = line.split()
            if not fields or not fields[0].startswith('cpu'):
                continue
            values = list(map(int, fields[1:9]))  # guest time already included in user/nice
            if len(values) < 5:
                continue
            delta = [self.delta(('cpu', fields[0], i), value) for i, value in enumerate(values)]
            total = sum(delta) if all(d is not None for d in delta) else 0
            result[fields[0]] = {
                'ticks_total': values, 'busy_pct': ((total - delta[3] - delta[4]) * 100 / total
                                                   if total else None),
                'iowait_pct': delta[4] * 100 / total if total else None,
                'steal_pct': delta[7] * 100 / total if total and len(delta) > 7 else None}
        return result

    def pressure(self, elapsed):
        result = {}
        for resource in ('cpu', 'memory', 'io'):
            text = read_text(self.proc / 'pressure' / resource)
            if text is None:
                result[resource] = {'status': 'unavailable'}
                continue
            values = {}
            for line in text.splitlines():
                pieces = line.split()
                fields = {key: float(value) for key, value in (p.split('=') for p in pieces[1:])}
                delta = self.delta(('psi', resource, pieces[0]), fields.get('total', 0))
                fields['interval_stall_pct'] = delta / (elapsed * 1e6) * 100 if delta is not None and elapsed else None
                values[pieces[0]] = fields
            result[resource] = {'status': 'ok', **values}
        return result

    def memory(self):
        result = {}
        keep = ('MemTotal', 'MemAvailable', 'SwapTotal', 'SwapFree', 'Dirty', 'Writeback')
        for key, value in key_values(read_text(self.proc / 'meminfo')).items():
            if key in keep:
                result[key + '_kB'] = int(value.split()[0])
        vm = {}
        for line in read_text(self.proc / 'vmstat', '').splitlines():
            key, value = line.split()
            if key in ('pswpin', 'pswpout', 'pgmajfault', 'pgfault'):
                vm[key] = {'total': int(value), 'delta': self.delta(('vm', key), int(value))}
        result['paging_counters'] = vm
        return result

    def disks(self, elapsed):
        result = {}
        for line in read_text(self.proc / 'diskstats', '').splitlines():
            fields = line.split()
            if len(fields) < 14 or fields[2].startswith(('loop', 'ram')):
                continue
            name = fields[2]
            values = list(map(int, fields[3:]))
            deltas = [self.delta(('disk', name, i), value) for i, value in enumerate(values)]
            valid = elapsed and all(d is not None for i, d in enumerate(deltas[:11]) if i != 8)
            operations = deltas[0] + deltas[4] if valid else 0
            result[name] = {
                'major_minor': ':'.join(fields[:2]), 'counters': values,
                'inflight': values[8], 'baseline': not bool(valid),
                'read_bytes_s': deltas[2] * 512 / elapsed if valid else None,
                'write_bytes_s': deltas[6] * 512 / elapsed if valid else None,
                'read_write_await_ms': (deltas[3] + deltas[7]) / operations if operations else None,
                'io_busy_pct': deltas[9] * 100 / (elapsed * 1000) if valid else None,
                'average_queue_depth': deltas[10] / (elapsed * 1000) if valid else None}
        return result

    def tasks(self, elapsed):
        start = time.monotonic()
        processes, threads = [], []
        denied = 0
        truncated = False
        wait_enabled = read_text(self.proc / 'sys/kernel/sched_schedstats') == '1'
        paths = sorted((p for p in self.proc.iterdir() if p.name.isdigit()), key=lambda p: int(p.name))
        offset = self.process_scan_offset % max(1, len(paths))
        paths = paths[offset:] + paths[:offset]
        seen = set()
        for index, path in enumerate(paths):
            if index >= 512 or time.monotonic() - start > .35:
                truncated = True
                self.process_scan_offset = offset + index
                break
            try:
                stat = parse_stat((path / 'stat').read_text())
                pid = int(path.name)
                identity = (pid, stat['start_ticks'])
                entry = {k: v for k, v in stat.items() if k not in ('rss_pages', 'cpu_ticks')}
                entry.update(pid=pid, rss_bytes=stat['rss_pages'] * self.page_size,
                             cpu_ticks_total=stat['cpu_ticks'])
                delta = self.delta(('process', identity), stat['cpu_ticks'])
                seen.add(('process', identity))
                entry['cpu_pct_one_core'] = delta / self.hz / elapsed * 100 if delta is not None and elapsed else None
                try:
                    entry['allowed_cpus'] = sorted(os.sched_getaffinity(pid))
                except OSError:
                    entry['allowed_cpus'] = None
                try:
                    io = key_values((path / 'io').read_text())
                    for key in ('read_bytes', 'write_bytes'):
                        value = int(io[key])
                        entry[key + '_total'] = value
                        d = self.delta(('io', identity, key), value)
                        seen.add(('io', identity, key))
                        entry[key + '_s'] = d / elapsed if d is not None and elapsed else None
                except PermissionError:
                    denied += 1
                except (OSError, ValueError, KeyError):
                    pass
                processes.append(entry)
            except PermissionError:
                denied += 1
            except (OSError, ValueError, IndexError):
                continue
        else:
            self.process_scan_offset = 0
        metadata = read_text(self.directory.parent / 'metadata.json', '{}')
        try:
            roots = json.loads(metadata).get('logging', {}).get('managed_processes_at_start', {})
            managed = {p['pid'] for p in processes for entry in roots.values()
                       if p['pid'] == entry.get('pid') and p['start_ticks'] == entry.get('start_ticks')}
        except (ValueError, TypeError, AttributeError, KeyError):
            managed = set()
        # Follow manager process roots into launch children, even when CPU-idle.
        for _ in range(16):
            children = {p['pid'] for p in processes if p['ppid'] in managed}
            if children <= managed:
                break
            managed |= children
        selected = managed | {p['pid'] for p in processes if any(
            name in p['name'].lower() for name in (
                'ros', 'rviz', 'camera', 'controller', 'ekf', 'amcl', 'slam',
                'generic_motor', 'd455', 'python'))}
        selected |= {p['pid'] for p in sorted(processes, key=lambda p: (
            p['cpu_pct_one_core'] or 0, p['cpu_ticks_total']), reverse=True)[:8]}
        selected |= {p['pid'] for p in sorted(processes, key=lambda p: p.get('write_bytes_s') or 0, reverse=True)[:3]}
        settings_seen = set()
        for process in processes:
            if process['pid'] not in selected:
                continue
            if time.monotonic() - start > .35:
                truncated = True
                break
            try:
                tasks = list((self.proc / str(process['pid']) / 'task').iterdir())
            except OSError:
                continue
            for task in tasks:
                if len(threads) >= 4096 or time.monotonic() - start > .35:
                    truncated = True
                    break
                try:
                    thread = parse_stat((task / 'stat').read_text())
                    tid = int(task.name)
                    key = ('thread', process['pid'], tid, thread['start_ticks'])
                    d = self.delta(key, thread['cpu_ticks'])
                    seen.add(key)
                    item = {k: thread[k] for k in ('name', 'state', 'priority', 'nice', 'last_cpu', 'scheduling_policy', 'realtime_priority')}
                    item.update(pid=process['pid'], tid=tid, start_ticks=thread['start_ticks'],
                                cpu_pct_one_core=d / self.hz / elapsed * 100 if d is not None and elapsed else None)
                    cached = self.thread_settings.get(key)
                    if cached is None or start - cached['monotonic_s'] >= 5:
                        status = key_values(read_text(task / 'status'))
                        try:
                            affinity = sorted(os.sched_getaffinity(tid))
                        except OSError:
                            affinity = None
                        cached = {'monotonic_s': start, 'allowed_cpus': affinity,
                                  'voluntary_context_switches_total': int(status['voluntary_ctxt_switches']) if 'voluntary_ctxt_switches' in status else None,
                                  'involuntary_context_switches_total': int(status['nonvoluntary_ctxt_switches']) if 'nonvoluntary_ctxt_switches' in status else None}
                        self.thread_settings[key] = cached
                    settings_seen.add(key)
                    item['settings_sample_age_s'] = start - cached['monotonic_s']
                    item.update({k: v for k, v in cached.items() if k != 'monotonic_s'})
                    item['scheduler_wait_status'] = 'unavailable_or_disabled'
                    if wait_enabled:
                        schedstat = read_text(task / 'schedstat')
                        if schedstat:
                            runtime, waiting, slices = map(int, schedstat.split()[:3])
                            item.update(scheduler_wait_status='enabled', scheduler_runtime_ns_total=runtime,
                                        runnable_wait_ns_total=waiting, timeslices_total=slices)
                            for name, value in [('runtime', runtime), ('waiting', waiting)]:
                                counter = key + (name,)
                                item[name + '_ns_delta'] = self.delta(counter, value)
                                seen.add(counter)
                    threads.append(item)
                except PermissionError:
                    denied += 1
                except (OSError, ValueError, IndexError):
                    continue
        for key in list(self.previous):
            if key[0] in ('process', 'thread', 'io') and key not in seen:
                del self.previous[key]
        self.thread_settings = {key: value for key, value in self.thread_settings.items() if key in settings_seen}
        return {'processes': processes, 'threads': threads,
                'processes_seen': len(paths), 'processes_sampled': len(processes),
                'threads_sampled': len(threads), 'permission_denied': denied,
                'thread_process_selection': 'managed launch descendants, ROS-like processes, top 8 CPU processes and top 3 writers',
                'scan_truncated': truncated, 'scheduler_wait_enabled': wait_enabled,
                'scan_ms': (time.monotonic() - start) * 1000}

    def slow_metrics(self):
        now = time.monotonic()
        if now - self.slow_time < 5:
            return self.slow
        frequencies = {}
        for policy in (self.sysfs / 'devices/system/cpu/cpufreq').glob('policy*'):
            frequencies[policy.name] = {key: read_text(policy / key) for key in (
                'affected_cpus', 'scaling_cur_freq', 'scaling_min_freq', 'scaling_max_freq',
                'scaling_governor', 'energy_performance_preference')}
        temperatures = []
        for monitor in (self.sysfs / 'class/hwmon').glob('hwmon*'):
            for sensor in monitor.glob('temp*_input'):
                base = sensor.name.removesuffix('_input')
                value = read_text(sensor)
                if value is not None:
                    try:
                        temperatures.append({'chip': read_text(monitor / 'name'),
                                             'sensor': base, 'label': read_text(monitor / (base + '_label')),
                                             'temperature_c': int(value) / 1000,
                                             'critical_millicelsius': read_text(monitor / (base + '_crit')),
                                             'critical_alarm': read_text(monitor / (base + '_crit_alarm'))})
                    except ValueError:
                        pass
        throttle = {}
        for cpu in (self.sysfs / 'devices/system/cpu').glob('cpu[0-9]*'):
            for name in ('core_throttle_count', 'package_throttle_count'):
                value = read_text(cpu / 'thermal_throttle' / name)
                if value is not None and value.isdigit():
                    throttle[f'{cpu.name}/{name}'] = {'total': int(value), 'delta': self.delta(('thermal', cpu.name, name), int(value))}
        self.slow = {'sample_unix_ns': time.time_ns(), 'cpu_frequency_khz': frequencies,
                     'temperatures': temperatures, 'thermal_throttle_counters': throttle,
                     'platform_power_profile': read_text(self.sysfs / 'firmware/acpi/platform_profile'),
                     'power_supplies': {p.name: {'online': read_text(p / 'online'), 'status': read_text(p / 'status')}
                                        for p in (self.sysfs / 'class/power_supply').glob('*')}}
        self.slow_time = now
        return self.slow

    def cgroup(self):
        raw = read_text(self.proc / 'self/cgroup', '')
        path = next((line.split(':', 2)[2] for line in raw.splitlines() if line.startswith('0::')), None)
        if path is None:
            return {'status': 'unavailable', 'reason': 'unified cgroup v2 path not available'}
        root = self.sysfs / 'fs/cgroup'
        current = root / path.lstrip('/')
        if '..' in Path(path).parts:
            return {'status': 'unavailable', 'reason': 'cgroup namespace outside visible hierarchy'}
        limits = []
        for directory in [current, *current.parents]:
            if directory != root and root not in directory.parents:
                break
            quota = read_text(directory / 'cpu.max')
            if quota is not None:
                limits.append({'path': str(directory.relative_to(root)), 'cpu_max': quota,
                               'cpuset_effective': read_text(directory / 'cpuset.cpus.effective')})
            if directory == root:
                break
        counters = {}
        for line in read_text(current / 'cpu.stat', '').splitlines():
            key, value = line.split()
            counters[key] = {'total': int(value), 'delta': self.delta(('cgroup', path, key), int(value))}
        return {'status': 'ok' if counters or limits else 'unavailable',
                'scope': 'observer cgroup and ancestor CPU limits; other processes may differ',
                'path': path, 'limits': limits, 'cpu_stat': counters}

    def sample(self):
        start = time.monotonic_ns()
        cpu_start = time.thread_time_ns()
        elapsed = (start - self.last_ns) / 1e9 if self.last_ns is not None else None
        self.last_ns = start
        result = {'schema_version': 2, 'event': 'hardware_sample',
                  'sample_unix_ns': time.time_ns(), 'sample_monotonic_ns': start,
                  'elapsed_s': elapsed, 'cpu': self.cpus(), 'memory': self.memory(),
                  'pressure': self.pressure(elapsed), 'disks': self.disks(elapsed),
                  'load_average': list(os.getloadavg()), 'logical_cpus': os.cpu_count(),
                  'run_filesystem_free_bytes': shutil.disk_usage(self.directory).free,
                  'tasks': self.tasks(elapsed), 'slow': self.slow_metrics(), 'cgroup': self.cgroup()}
        result['collection_ms'] = (time.monotonic_ns() - start) / 1e6
        result['collection_cpu_ms'] = (time.thread_time_ns() - cpu_start) / 1e6
        return result


def compact_sample(record):
    """Bound bag size while retaining the full detail in the sidecar."""
    result = {key: value for key, value in record.items() if key != 'tasks'}
    tasks = record.get('tasks', {})
    result['tasks'] = {k: v for k, v in tasks.items() if k not in ('processes', 'threads')}
    result['tasks']['top_cpu_processes'] = sorted(tasks.get('processes', []), key=lambda p: p.get('cpu_pct_one_core') or 0, reverse=True)[:8]
    result['tasks']['top_cpu_threads'] = sorted(tasks.get('threads', []), key=lambda p: p.get('cpu_pct_one_core') or 0, reverse=True)[:12]
    result['tasks']['top_runnable_wait_threads'] = sorted(
        (p for p in tasks.get('threads', []) if p.get('waiting_ns_delta') is not None),
        key=lambda p: p['waiting_ns_delta'], reverse=True)[:8]
    result['tasks']['top_io_writers'] = sorted(tasks.get('processes', []), key=lambda p: p.get('write_bytes_s') or 0, reverse=True)[:5]
    return result


class HardwareCollector:
    """Keep filesystem and GPU probes out of the ROS callback thread."""

    def __init__(self, directory):
        self.directory = Path(directory)
        self.stop = threading.Event()
        self.latest = None
        self.inventory_record = None
        self.gpu = None
        self.threads = []
        self.write_error = None
        self.summary = {
            'samples': 0, 'error_samples': 0, 'truncated_task_scans': 0,
            'max_sample_gap_s': 0., 'max_collection_ms': 0.,
            'collection_cpu_ms_total': 0., 'gpu_status_counts': {},
        }

    def start(self):
        for target, name in ((self._gpu_loop, 'recording-gpu'), (self._loop, 'recording-hardware')):
            thread = threading.Thread(target=target, name=name, daemon=True)
            thread.start()
            self.threads.append(thread)

    def _gpu_loop(self):
        while not self.stop.is_set():
            try:
                self.gpu = gpu_sample()
            except Exception as exc:
                self.gpu = {'sample_unix_ns': time.time_ns(), 'status': 'error', 'reason': str(exc)}
            self.stop.wait(2.)

    def _loop(self):
        sampler = HardwareSampler(self.directory)
        stream = None
        try:
            self.inventory_record = sampler.inventory()
            try:
                (self.directory / 'hardware_inventory.json').write_text(json.dumps(self.inventory_record, indent=2) + '\n', encoding='utf-8')
                stream = (self.directory / 'resources.jsonl').open('a', encoding='utf-8', buffering=1)
            except OSError as exc:
                self.write_error = str(exc)
            while not self.stop.is_set():
                start = time.monotonic()
                try:
                    record = sampler.sample()
                except Exception as exc:
                    record = {'event': 'hardware_error', 'sample_unix_ns': time.time_ns(),
                              'sample_monotonic_ns': time.monotonic_ns(), 'reason': str(exc)}
                record['gpu'] = self.gpu or {'status': 'initializing'}
                record['gpu_age_s'] = ((time.time_ns() - self.gpu['sample_unix_ns']) / 1e9
                                       if self.gpu else None)
                previous_stamp = self.summary.get('last_monotonic_ns')
                current_stamp = record['sample_monotonic_ns']
                self.summary.setdefault('first_sample_unix_ns', record['sample_unix_ns'])
                self.summary['last_sample_unix_ns'] = record['sample_unix_ns']
                self.summary['last_monotonic_ns'] = current_stamp
                if previous_stamp is not None:
                    self.summary['max_sample_gap_s'] = max(
                        self.summary['max_sample_gap_s'], (current_stamp - previous_stamp) / 1e9)
                self.summary['samples'] += 1
                self.summary['error_samples'] += int(record.get('event') == 'hardware_error')
                self.summary['truncated_task_scans'] += int(record.get('tasks', {}).get('scan_truncated', False))
                self.summary['max_collection_ms'] = max(self.summary['max_collection_ms'], record.get('collection_ms', 0))
                self.summary['collection_cpu_ms_total'] += record.get('collection_cpu_ms', 0)
                gpu_status = record['gpu'].get('nvidia', {}).get('status', record['gpu'].get('status', 'unknown'))
                counts = self.summary['gpu_status_counts']
                counts[gpu_status] = counts.get(gpu_status, 0) + 1
                record['sidecar_write_error'] = self.write_error
                if stream is not None:
                    try:
                        stream.write(json.dumps(record, allow_nan=False) + '\n')
                    except (OSError, ValueError) as exc:
                        self.write_error = str(exc)
                        record['sidecar_write_error'] = self.write_error
                        stream.close()
                        stream = None
                self.latest = compact_sample(record)
                self.stop.wait(max(0, 1. - (time.monotonic() - start)))
        except Exception as exc:
            self.latest = {'event': 'hardware_error', 'sample_unix_ns': time.time_ns(), 'reason': str(exc)}
        finally:
            try:
                if stream is not None:
                    stream.close()
                self.summary['sidecar_write_error'] = self.write_error
                self.summary['scheduler_wait_accounting_enabled'] = (
                    self.inventory_record.get('scheduler_wait_accounting_enabled')
                    if self.inventory_record else None)
                (self.directory / 'hardware_summary.json').write_text(
                    json.dumps(self.summary, indent=2) + '\n', encoding='utf-8')
            except OSError as exc:
                self.write_error = str(exc)

    def close(self):
        self.stop.set()
        for thread in self.threads:
            thread.join(timeout=1.0)
