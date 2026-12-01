#!/usr/bin/env python3
"""Run a bounded camera-only smoke test, cleaning up its launch afterward."""
import argparse
from pathlib import Path
import os
import signal
import subprocess
import sys
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--serial', default='039222250294')
    parser.add_argument('--seconds', type=float, default=15.0)
    parser.add_argument('--pointcloud', action='store_true')
    parser.add_argument('--aligned', action='store_true')
    args = parser.parse_args()
    directory = Path(__file__).resolve().parent
    suffix = '_pointcloud' if args.pointcloud else ''
    camera_arguments = [str(directory / 'start_d455.sh'), 'serial_no:=_' + args.serial]
    check_arguments = []
    if args.pointcloud:
        camera_arguments.append('enable_pointcloud:=true')
        check_arguments.append('--pointcloud')
    if args.aligned:
        camera_arguments.append('align_depth:=true')
        check_arguments.append('--aligned')
    environment = dict(os.environ)
    environment.update(RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', ROS_DOMAIN_ID='0',
                       ROS_LOCALHOST_ONLY='0',
                       CYCLONEDDS_URI=f'file://{Path.home()}/.ros/cyclonedds-localhost.xml')
    with (directory / ('hardware_test' + suffix + '.log')).open('w') as log:
        camera = subprocess.Popen(
            camera_arguments,
            stdout=log, stderr=subprocess.STDOUT, env=environment, start_new_session=True)
        try:
            time.sleep(5)
            if camera.poll() is not None:
                print((directory / ('hardware_test' + suffix + '.log')).read_text())
                return 1
            result = subprocess.run([
                sys.executable, str(directory / 'check_d455_streams.py'), '--seconds', str(args.seconds),
                '--output', str(directory / ('stream_check' + suffix + '.json')),
                *check_arguments], env=environment, timeout=args.seconds + 10)
            return result.returncode
        finally:
            try:
                os.killpg(camera.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                camera.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(camera.pid, signal.SIGKILL)
                camera.wait(timeout=5)


if __name__ == '__main__':
    raise SystemExit(main())
