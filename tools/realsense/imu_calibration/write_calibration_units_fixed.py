#!/usr/bin/env python3
"""Write reviewed D455 samples with gyro EEPROM bias in SDK-required deg/s.

The upstream v2.58.4 collector returns gyro rad/s, but ds-calib-parsers.cpp
multiplies stored DM-v2 gyro bias by d2r when loading it. Preserve raw JSON
coefficients in rad/s and explicitly convert only at EEPROM encoding.
"""
import argparse
import importlib.util
import json
from pathlib import Path
import numpy as np
import pyrealsense2 as rs


def encode(calibration, vendor):
    imu = calibration['imus'][0]
    x = np.asarray(imu['accelerometer']['scale_and_alignment'], dtype=float).reshape(3, 3)
    bias = np.asarray(imu['accelerometer']['bias'], dtype=float)
    gyro = np.asarray(imu['gyroscope']['bias'], dtype=float)
    assert np.isfinite(x).all() and np.isfinite(bias).all() and np.isfinite(gyro).all()
    assert np.linalg.det(x) > 0 and np.linalg.cond(x) < 2
    assert np.allclose(imu['gyroscope']['scale_and_alignment'], np.eye(3).flatten())
    data = np.zeros((6, 4))
    data[:3, :3] = x.T
    data[:3, 3] = bias
    data[3:, :3] = np.eye(3)
    data[3:, 3] = np.rad2deg(gyro)
    table = vendor.get_IMU_Calib_Table(data, 'D400')
    eeprom = vendor.get_eeprom(vendor.get_calibration_table(table))
    return data, table, eeprom


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    parser.add_argument('--write', action='store_true')
    args = parser.parse_args()
    directory = args.directory.resolve()
    spec = importlib.util.spec_from_file_location('vendor_imu_calibration', Path(__file__).parent / 'vendor/rs-imu-calibration.py')
    vendor = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vendor)
    calibration = json.loads((directory / 'calibration.json').read_text())
    data, table, eeprom = encode(calibration, vendor)
    record = {'serial': '039222250294', 'source_json_gyro_units': 'rad/s', 'eeprom_gyro_bias_units': 'deg/s',
              'gyro_bias_rad_s': calibration['imus'][0]['gyroscope']['bias'],
              'gyro_bias_encoded_deg_s': data[3:, 3].tolist(), 'written': False,
              'sdk_source': 'librealsense/v2.58.4/src/ds/ds-calib-parsers.cpp (DM-v2 gyro bias *= d2r)'}
    # Offline encoding roundtrip, including vendor float32 layout and gyro units.
    raw = np.frombuffer(table[16:].tobytes(), dtype=np.float32)
    np.testing.assert_allclose(raw[34:37] * np.pi / 180,
                               record['gyro_bias_rad_s'], rtol=2e-6)
    (directory / 'calibration_gyro_units_fixed.bin').write_bytes(table.tobytes())
    (directory / 'eeprom_gyro_units_fixed.bin').write_bytes(eeprom.tobytes())
    if args.write:
        ctx = rs.context()
        device = next(d for d in ctx.query_devices() if d.get_info(rs.camera_info.serial_number) == record['serial'])
        if device.get_info(rs.camera_info.product_id).lower() != '0b5c':
            raise RuntimeError('Expected the D455 used for these samples')
        vendor.write_eeprom_to_camera(eeprom, record['serial'])
        # The vendor helper only prints success/failure, so verify via SDK too.
        check_context = rs.context()
        checked = next(d for d in check_context.query_devices()
                       if d.get_info(rs.camera_info.serial_number) == record['serial'])
        gyro_readbacks = []
        for sensor in checked.sensors:
            for profile in sensor.get_stream_profiles():
                if profile.stream_type() != rs.stream.gyro:
                    continue
                intrinsics = np.asarray(profile.as_motion_stream_profile().get_motion_intrinsics().data)
                np.testing.assert_allclose(intrinsics[:, 3], record['gyro_bias_rad_s'], rtol=2e-6)
                gyro_readbacks.append(intrinsics.tolist())
        if not gyro_readbacks:
            raise RuntimeError('No gyro calibration readback available')
        record['written'] = True
        record['readback_verified'] = True
    (directory / 'gyro_units_correction.json').write_text(json.dumps(record, indent=2) + '\n')
    print(json.dumps(record, indent=2))


if __name__ == '__main__':
    main()
