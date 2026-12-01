#!/usr/bin/env python3
"""Read corrected D455 motion streams without ROS or robot motor nodes."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
import pyrealsense2 as rs


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=20)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    ctx = rs.context()
    device = next(d for d in ctx.query_devices() if d.get_info(rs.camera_info.serial_number) == '039222250294')
    sensor = next(s for s in device.sensors if any(p.stream_type() == rs.stream.gyro for p in s.get_stream_profiles()))
    profiles = [next(p for p in sensor.get_stream_profiles() if p.stream_type() == typ and p.fps() == fps)
                for typ, fps in [(rs.stream.gyro, 200), (rs.stream.accel, 63)]]
    if not sensor.supports(rs.option.enable_motion_correction):
        raise RuntimeError('Motion correction option unavailable')
    sensor.set_option(rs.option.enable_motion_correction, 1)
    rows = {'gyro': [], 'accel': []}
    stamps = {'gyro': [], 'accel': []}
    def callback(frame):
        value = frame.as_motion_frame().get_motion_data()
        name = 'gyro' if frame.profile.stream_type() == rs.stream.gyro else 'accel'
        rows[name].append([value.x, value.y, value.z])
        stamps[name].append(frame.get_timestamp())
    sensor.open(profiles)
    try:
        sensor.start(callback)
        time.sleep(args.seconds)
    finally:
        sensor.stop()
        sensor.close()
    report = {'serial': '039222250294', 'seconds': args.seconds, 'motion_correction_enabled': True, 'motor_driver_started': False}
    for name, data in rows.items():
        values = np.asarray(data)
        assert len(values) > 100 and np.isfinite(values).all()
        report[name] = {'count': len(values), 'mean': values.mean(axis=0).tolist(), 'std': values.std(axis=0).tolist(),
                        'mean_norm': float(np.linalg.norm(values, axis=1).mean())}
    report['gyro']['chassis_yaw_equivalent_bias_rad_s'] = -report['gyro']['mean'][1]
    report['gyro']['chassis_yaw_equivalent_drift_deg_min'] = float(np.rad2deg(-report['gyro']['mean'][1]) * 60)
    report['stationary_bias_within_0_002_rad_s_all_axes'] = bool(np.max(np.abs(report['gyro']['mean'])) < .002)
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    np.savez_compressed(args.output.with_suffix('.npz'), **{name:np.column_stack([stamps[name], rows[name]]) for name in rows})
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
