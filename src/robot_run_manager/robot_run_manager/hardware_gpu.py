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

"""Read-only GPU monitoring with bounded subprocess and DRM inspection costs."""
import os
from pathlib import Path
import re
import resource
import shutil
import subprocess
import time
import threading
import xml.etree.ElementTree as ET


def numeric(text, multiplier=1):
    """Return null for unsupported driver fields instead of implying zero use."""
    match = re.match(r'^\s*(-?\d+(?:\.\d+)?)', text or '')
    return float(match.group(1)) * multiplier if match else None


def parse_nvidia_xml(text):
    root = ET.fromstring(text)
    devices = []
    for gpu in root.findall('gpu'):
        devices.append({
            'name': gpu.findtext('product_name'), 'pci_bus_id': gpu.findtext('pci/pci_bus_id'),
            'gpu_utilization_pct': numeric(gpu.findtext('utilization/gpu_util')),
            'memory_controller_utilization_pct': numeric(gpu.findtext('utilization/memory_util')),
            'vram_used_bytes': numeric(gpu.findtext('fb_memory_usage/used'), 1024**2),
            'vram_total_bytes': numeric(gpu.findtext('fb_memory_usage/total'), 1024**2),
            'temperature_c': numeric(gpu.findtext('temperature/gpu_temp')),
            'sm_clock_mhz': numeric(gpu.findtext('clocks/sm_clock')),
            'power_w': numeric(gpu.findtext('gpu_power_readings/power_draw')
                               or gpu.findtext('power_readings/power_draw')),
            'performance_state': gpu.findtext('performance_state'),
            'clock_limit_reasons': {
                child.tag: child.text for parent in (
                    gpu.find('clocks_event_reasons'), gpu.find('clocks_throttle_reasons'))
                if parent is not None for child in parent},
            'processes': [
                {'pid': int(p.findtext('pid')), 'type': p.findtext('type'),
                 'executable_name': Path(p.findtext('process_name') or '').name,
                 'vram_used_bytes': numeric(p.findtext('used_memory'), 1024**2)}
                for p in gpu.findall('processes/process_info')
                if (p.findtext('pid') or '').isdigit()],
        })
    return {'status': 'ok' if devices else 'no_devices',
            'driver_version': root.findtext('driver_version'), 'devices': devices}


def nvidia_sample(executable=None, timeout=.75):
    executable = executable or shutil.which('nvidia-smi')
    if not executable:
        return {'status': 'unavailable', 'reason': 'nvidia-smi is not installed'}
    try:
        result = subprocess.run([executable, '-q', '-x'], capture_output=True,
                                text=True, timeout=timeout, check=False)
        if result.returncode:
            return {'status': 'unavailable', 'reason': result.stderr.strip()[:500],
                    'exit_code': result.returncode}
        return parse_nvidia_xml(result.stdout)
    except (OSError, subprocess.TimeoutExpired, ET.ParseError, ValueError) as exc:
        return {'status': 'unavailable', 'reason': str(exc)[:500]}


def drm_clients(proc=Path('/proc'), budget_s=.15, max_files=2048):
    """Capture accessible DRM engine counters, including integrated-GPU rendering.

    This is per-client cumulative accounting, not whole-GPU utilization. Shared
    clients are deduplicated by driver/device/client ID where the kernel supplies it.
    No command lines, process environments, or descriptor payloads are read.
    """
    start = time.monotonic()
    clients = {}
    inspected = 0
    denied = 0
    truncated = False
    def renderer_priority(process):
        try:
            name = (process / 'comm').read_text().lower()
        except OSError:
            name = ''
        return (0 if 'rviz' in name else
                1 if any(value in name for value in ('gnome-shell', 'xorg', 'xwayland', 'camera')) else 2,
                int(process.name))

    processes = sorted((p for p in proc.iterdir() if p.name.isdigit()), key=renderer_priority)
    for process in processes:
        if time.monotonic() - start > budget_s or inspected >= max_files:
            truncated = True
            break
        try:
            descriptors = list((process / 'fd').iterdir())
        except PermissionError:
            denied += 1
            continue
        except OSError:
            continue
        for descriptor in descriptors:
            if time.monotonic() - start > budget_s or inspected >= max_files:
                truncated = True
                break
            inspected += 1
            try:
                target = os.readlink(descriptor)
                if not target.startswith('/dev/dri/'):
                    continue
                content = (process / 'fdinfo' / descriptor.name).read_text()
                fields = dict(line.split(':', 1) for line in content.splitlines() if ':' in line)
                fields = {k: v.strip() for k, v in fields.items() if k.startswith('drm-')}
                if not fields:
                    continue
                key = (fields.get('drm-driver'), fields.get('drm-pdev'),
                       fields.get('drm-client-id') or f'{process.name}:{descriptor.name}')
                if key in clients:
                    if int(process.name) not in clients[key]['pids']:
                        clients[key]['pids'].append(int(process.name))
                    continue
                engines = {k.removeprefix('drm-engine-'): int(v.split()[0])
                           for k, v in fields.items()
                           if k.startswith('drm-engine-') and v.endswith(' ns')}
                clients[key] = {'pids': [int(process.name)], 'driver': fields.get('drm-driver'),
                                'pci_bus_id': fields.get('drm-pdev'),
                                'client_id': fields.get('drm-client-id'), 'device': target,
                                'engine_time_ns_total': engines}
            except PermissionError:
                denied += 1
            except (OSError, ValueError):
                continue
    return {'status': 'ok' if clients else 'no_accessible_client_counters',
            'scope': 'accessible per-client DRM counters; not whole-device utilization',
            'clients': list(clients.values()), 'permission_denied': denied,
            'descriptors_checked': inspected, 'scan_truncated': truncated}


def gpu_sample():
    start = time.monotonic_ns()
    cpu_start = time.thread_time_ns()
    child_start = resource.getrusage(resource.RUSAGE_CHILDREN)
    result = {'sample_unix_ns': time.time_ns(), 'sample_monotonic_ns': start,
              'collector_thread_tid': threading.get_native_id(),
              'nvidia': nvidia_sample(), 'drm': drm_clients()}
    result['collection_ms'] = (time.monotonic_ns() - start) / 1e6
    result['collection_cpu_ms'] = (time.thread_time_ns() - cpu_start) / 1e6
    child_end = resource.getrusage(resource.RUSAGE_CHILDREN)
    result['probe_child_cpu_ms'] = ((child_end.ru_utime + child_end.ru_stime)
                                    - (child_start.ru_utime + child_start.ru_stime)) * 1000
    return result
