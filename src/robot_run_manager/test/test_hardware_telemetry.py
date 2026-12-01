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

"""Check counter arithmetic, unsupported telemetry, and bounded background collection."""
import json
from pathlib import Path
import subprocess
import time

from robot_run_manager.hardware_gpu import nvidia_sample, parse_nvidia_xml, drm_clients
from robot_run_manager.hardware_telemetry import (
    HardwareSampler, HardwareCollector, compact_sample, counter_delta, parse_stat,
)


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)


def stat_text(pid, name='controller (test)', ticks=10, start=100):
    fields = ['0'] * 42
    for index, value in {0: 'R', 1: 1, 11: ticks, 12: 0, 15: 20, 16: 0,
                         17: 1, 19: start, 21: 10, 36: 2, 37: 0, 38: 0}.items():
        fields[index] = str(value)
    return f'{pid} ({name}) ' + ' '.join(fields)


def test_stat_handles_spaces_and_parentheses_and_counter_reset():
    parsed = parse_stat(stat_text(42))
    assert parsed['name'] == 'controller (test)'
    assert parsed['cpu_ticks'] == 10 and parsed['last_cpu'] == 2
    assert counter_delta(1, None) is None
    assert counter_delta(1, 2) is None
    assert counter_delta(8, 2) == 6


def test_cpu_disk_and_pressure_use_deltas_and_do_not_double_count_guest(tmp_path):
    proc = tmp_path / 'proc'
    write(proc / 'stat', 'cpu 100 0 20 800 10 0 0 0 50 0\ncpu0 100 0 20 800 10 0 0 0 50 0\n')
    write(proc / 'diskstats', '259 0 nvme0n1 10 0 100 20 5 0 200 10 0 20 30\n')
    write(proc / 'pressure/cpu', 'some avg10=1.0 avg60=2.0 avg300=3.0 total=100\n')
    sampler = HardwareSampler(tmp_path, proc=proc, sysfs=tmp_path / 'sys')
    assert sampler.cpus()['cpu']['busy_pct'] is None
    assert sampler.disks(1)['nvme0n1']['baseline']
    assert sampler.pressure(1)['cpu']['some']['interval_stall_pct'] is None
    write(proc / 'stat', 'cpu 120 0 30 860 20 0 0 0 70 0\ncpu0 120 0 30 860 20 0 0 0 70 0\n')
    write(proc / 'diskstats', '259 0 nvme0n1 12 0 104 26 8 0 210 19 1 120 230\n')
    write(proc / 'pressure/cpu', 'some avg10=1.0 avg60=2.0 avg300=3.0 total=100100\n')
    cpu = sampler.cpus()['cpu']
    assert cpu['busy_pct'] == 30 and cpu['iowait_pct'] == 10
    disk = sampler.disks(1)['nvme0n1']
    assert disk['write_bytes_s'] == 5120
    assert disk['read_write_await_ms'] == 3
    assert disk['io_busy_pct'] == 10 and disk['average_queue_depth'] == .2
    assert sampler.pressure(1)['cpu']['some']['interval_stall_pct'] == 10
    assert sampler.pressure(1)['memory']['status'] == 'unavailable'


def test_thread_wait_is_unavailable_when_kernel_accounting_disabled_and_pid_reuse_is_baseline(tmp_path):
    proc = tmp_path / 'proc'
    write(proc / 'sys/kernel/sched_schedstats', '0')
    write(proc / '42/stat', stat_text(42))
    write(proc / '42/task/42/stat', stat_text(42))
    write(proc / '42/task/42/schedstat', '1000000 0 10')
    sampler = HardwareSampler(tmp_path, proc=proc, sysfs=tmp_path / 'sys')
    first = sampler.tasks(1)
    assert first['threads'][0]['scheduler_wait_status'] == 'unavailable_or_disabled'
    assert 'waiting_ns_delta' not in first['threads'][0]
    write(proc / '42/stat', stat_text(42, ticks=30))
    write(proc / '42/task/42/stat', stat_text(42, ticks=30))
    assert sampler.tasks(1)['threads'][0]['cpu_pct_one_core'] == 20 / sampler.hz * 100
    write(proc / '42/stat', stat_text(42, ticks=3, start=200))
    write(proc / '42/task/42/stat', stat_text(42, ticks=3, start=200))
    assert sampler.tasks(1)['processes'][0]['cpu_pct_one_core'] is None
    write(proc / 'sys/kernel/sched_schedstats', '1')
    enabled = sampler.tasks(1)['threads'][0]
    assert enabled['scheduler_wait_status'] == 'enabled'
    assert enabled['runnable_wait_ns_total'] == 0


def test_gpu_parser_keeps_graphics_processes_and_unsupported_fields_null(monkeypatch):
    xml = '''<nvidia_smi_log><driver_version>test</driver_version><gpu>
    <product_name>Test GPU</product_name><utilization><gpu_util>25 %</gpu_util></utilization>
    <fb_memory_usage><used>12 MiB</used><total>4096 MiB</total></fb_memory_usage>
    <temperature><gpu_temp>N/A</gpu_temp></temperature>
    <processes><process_info><pid>42</pid><type>G</type><process_name>/usr/bin/rviz2</process_name>
    <used_memory>10 MiB</used_memory></process_info></processes></gpu></nvidia_smi_log>'''
    gpu = parse_nvidia_xml(xml)['devices'][0]
    assert gpu['gpu_utilization_pct'] == 25
    assert gpu['temperature_c'] is None
    assert gpu['vram_used_bytes'] == 12 * 1024**2
    assert gpu['processes'][0]['type'] == 'G' and gpu['processes'][0]['executable_name'] == 'rviz2'
    def timeout(*args, **kwargs):
        raise subprocess.TimeoutExpired('nvidia-smi', .75)
    monkeypatch.setattr(subprocess, 'run', timeout)
    assert nvidia_sample('/fake/nvidia-smi')['status'] == 'unavailable'


def test_drm_client_deduplication_and_explicit_missing_counter_status(tmp_path):
    proc = tmp_path / 'proc'
    proc.mkdir()
    assert drm_clients(proc)['status'] == 'no_accessible_client_counters'
    for pid in (41, 42):
        (proc / str(pid) / 'fd').mkdir(parents=True)
        (proc / str(pid) / 'fd/5').symlink_to('/dev/dri/renderD128')
        write(proc / str(pid) / 'fdinfo/5',
              'drm-driver: i915\ndrm-pdev: 0000:00:02.0\ndrm-client-id: 8\ndrm-engine-render: 123 ns\n')
    clients = drm_clients(proc)['clients']
    assert len(clients) == 1 and sorted(clients[0]['pids']) == [41, 42]
    assert clients[0]['engine_time_ns_total']['render'] == 123
    write(proc / '42/comm', 'rviz2')
    limited = drm_clients(proc, max_files=1)
    assert limited['scan_truncated']
    assert limited['clients'][0]['pids'] == [42]


def test_compact_summary_bounds_task_lists_without_mutating_full_sample():
    tasks = [{'pid': n, 'cpu_pct_one_core': n, 'write_bytes_s': n} for n in range(30)]
    record = {'tasks': {'processes': tasks, 'threads': tasks, 'scan_truncated': False}}
    result = compact_sample(record)
    assert len(result['tasks']['top_cpu_processes']) == 8
    assert len(result['tasks']['top_cpu_threads']) == 12
    assert len(record['tasks']['processes']) == 30


def test_worker_keeps_sampling_when_gpu_probe_is_slow(tmp_path, monkeypatch):
    import robot_run_manager.hardware_telemetry as module
    def slow_gpu():
        time.sleep(.3)
        return {'sample_unix_ns': time.time_ns(), 'nvidia': {'status': 'unavailable'}}
    monkeypatch.setattr(module, 'gpu_sample', slow_gpu)
    collector = HardwareCollector(tmp_path)
    collector.start()
    try:
        deadline = time.monotonic() + 3
        while collector.latest is None and time.monotonic() < deadline:
            time.sleep(.01)
        assert collector.latest is not None
        assert 'cpu' in collector.latest
        assert 'cpu_model' in json.loads((tmp_path / 'hardware_inventory.json').read_text())
    finally:
        collector.close()
    assert all(not thread.is_alive() for thread in collector.threads)
    assert (tmp_path / 'resources.jsonl').stat().st_size > 0
    summary = json.loads((tmp_path / 'hardware_summary.json').read_text())
    assert summary['samples'] >= 1 and summary['error_samples'] == 0
