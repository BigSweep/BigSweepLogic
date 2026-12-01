#!/usr/bin/env python3
"""Compare matched stationary LiDAR-off/on raw D455 IMU measurements."""
import json
from pathlib import Path
import sqlite3
import sys

import numpy as np
from scipy import signal
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, LaserScan

root = Path(sys.argv[1])
result = {'experiment': str(root), 'analysis_band_hz': [1., 80.],
          'rotor_comparison_band_hz': [5., 15.],
          'edge_trim_s': 2., 'states': {}}
psds = {}
blocks = {}
for label in ('lidar_off', 'lidar_on'):
    window = json.loads((root / label / 'measurement.json').read_text())
    connection = sqlite3.connect(f'file:{root / label / "bag/bag_0.db3"}?mode=ro', uri=True)
    state = {}
    for kind, topic, nominal in [('accel', '/camera/d455/accel/sample', 250.),
                                  ('gyro', '/camera/d455/gyro/sample', 400.)]:
        topic_id = connection.execute('SELECT id FROM topics WHERE name=?', (topic,)).fetchone()[0]
        times, values = [], []
        for received, data in connection.execute(
                'SELECT timestamp,data FROM messages WHERE topic_id=? AND timestamp>=? AND timestamp<=? ORDER BY timestamp',
                (topic_id, window['started_unix_ns'], window['ended_unix_ns'])):
            msg = deserialize_message(data, Imu)
            vec = msg.linear_acceleration if kind == 'accel' else msg.angular_velocity
            times.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            values.append([vec.x, vec.y, vec.z])
        times = np.array(times);values = np.array(values)
        if len(times) < 100:
            raise RuntimeError(f'Insufficient {label} {kind} data')
        original_count = len(times)
        nonincreasing = int(np.sum(np.diff(times) <= 0))
        unique, indices = np.unique(times, return_index=True)
        values = values[indices]; times = unique
        dt = np.diff(times)
        fs = (len(times)-1)/(times[-1]-times[0])
        grid = np.arange(times[0], times[-1], 1/nominal)
        uniform = np.column_stack([np.interp(grid, times, values[:,axis]) for axis in range(3)])
        filtered = signal.sosfiltfilt(signal.butter(4, [1.,80.], btype='bandpass', fs=nominal, output='sos'), uniform, axis=0)
        trim = int(2*nominal);filtered = filtered[trim:-trim]
        rms = np.sqrt(np.mean(filtered**2, axis=0)); total = float(np.sqrt(np.mean(np.sum(filtered**2, axis=1))))
        detrended = signal.detrend(uniform, axis=0, type='constant')[trim:-trim]
        f,power = signal.welch(detrended, fs=nominal, nperseg=int(8*nominal), axis=0)
        total_power = power.sum(axis=1)
        mask = (f>=5)&(f<=15)
        rotor_rms = float(np.sqrt(np.trapz(total_power[mask], f[mask])))
        psds[(label,kind)] = (f,total_power)
        width=int(4*nominal); count=len(filtered)//width
        blocks[(label,kind)] = np.sqrt(np.mean(np.sum(filtered[:count*width].reshape(count,width,3)**2,axis=2),axis=1))
        state[kind] = {'samples': original_count, 'unique_stamps': len(times),
                       'duration_s': float(times[-1]-times[0]), 'actual_rate_hz': float(fs),
                       'header_gap_median_p99_max_s': np.quantile(dt,[.5,.99,1]).tolist(),
                       'nonincreasing_stamps': nonincreasing,
                       'header_gaps_over_20ms': int((dt>.02).sum()),
                       'mean_xyz': values.mean(axis=0).tolist(),
                       'bandpassed_rms_xyz': rms.tolist(), 'bandpassed_rms_resultant': total,
                       'rotor_band_rms_resultant': rotor_rms,
                       'units': 'm/s^2' if kind=='accel' else 'rad/s',
                       'data_quality_ok': bool(fs>.9*nominal and dt.max()<.1 and times[-1]-times[0]>55),
                       'dominant_1_80Hz_peak_hz': float(f[(f>=1)&(f<=80)][np.argmax(total_power[(f>=1)&(f<=80)])])}
    scan_id = connection.execute('SELECT id FROM topics WHERE name="/scan"').fetchone()
    scan_times = []
    if scan_id:
        for data, in connection.execute('SELECT data FROM messages WHERE topic_id=? AND timestamp>=? AND timestamp<=?',
                                       (scan_id[0],window['started_unix_ns'],window['ended_unix_ns'])):
            scan_times.append(deserialize_message(data,LaserScan).scan_time)
    state['scan_count_in_window']=len(scan_times)
    state['median_scan_time_s']=float(np.median(scan_times)) if scan_times else None
    result['states'][label]=state
    connection.close()
result['comparison']={}
rng=np.random.default_rng(0)
for kind in ('accel','gyro'):
    off=result['states']['lidar_off'][kind];on=result['states']['lidar_on'][kind]
    ratio=on['bandpassed_rms_resultant']/off['bandpassed_rms_resultant']
    a,b=blocks[('lidar_off',kind)],blocks[('lidar_on',kind)]
    boot_a=np.sqrt(np.mean(rng.choice(a,(5000,len(a)))**2,axis=1))
    boot_b=np.sqrt(np.mean(rng.choice(b,(5000,len(b)))**2,axis=1))
    result['comparison'][kind]={'on_off_rms_ratio':ratio,'rms_change_percent':(ratio-1)*100,
                               'on_off_rotor_band_ratio':on['rotor_band_rms_resultant']/off['rotor_band_rms_resultant'],
                               'within_run_block_bootstrap_ratio_95pct':np.quantile(boot_b/boot_a,[.025,.975]).tolist(),
                               'estimated_added_rms_uncorrelated_noise_assumption':float(np.sqrt(max(0,on['bandpassed_rms_resultant']**2-off['bandpassed_rms_resultant']**2)))}
result['limitations']=['One off/on pair does not establish repeatability or quantify improvement versus an unrecorded pre-repair stationary condition.',
                       'Motor off/on evidence is service commands and scan absence/presence, not independent tachometer/visual confirmation.',
                       'D455 mounting sensitivity and electronic noise limit detection; results apply at the IMU mounting location.',
                       'Bootstrap intervals describe within-run four-second blocks, not uncertainty across repeated experiments.']
(root/'comparison.json').write_text(json.dumps(result,indent=2)+'\n')
fig,axes=plt.subplots(2,2,figsize=(12,8))
for row,kind in enumerate(('accel','gyro')):
    factor=1000/9.80665 if kind=='accel' else 180/np.pi
    units='mg' if kind=='accel' else 'deg/s'
    for label,color in [('lidar_off','tab:blue'),('lidar_on','tab:orange')]:
        f,power=psds[(label,kind)]
        axes[row,0].semilogy(f,np.maximum(power*factor**2,1e-20),label=label,color=color)
        v=blocks[(label,kind)]*factor
        axes[row,1].plot(np.arange(len(v))*4+2,v,'o-',label=label,color=color)
    axes[row,0].set_xlim(1,80);axes[row,0].set_xlabel('Frequency (Hz)');axes[row,0].set_ylabel(kind+' PSD ('+units+'^2/Hz)')
    axes[row,1].set_xlabel('Seconds after trimmed window start');axes[row,1].set_ylabel('1–80 Hz resultant RMS ('+units+')')
    for axis in axes[row]:axis.legend();axis.grid(alpha=.2)
fig.suptitle('D455 IMU: stationary LiDAR off versus on');fig.tight_layout();fig.savefig(root/'imu_comparison.png',dpi=160)
print(json.dumps(result,indent=2))
