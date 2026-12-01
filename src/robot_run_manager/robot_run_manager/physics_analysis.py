#!/usr/bin/env python3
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

"""Analyze simulation physics from a Robot Run Manager rosbag."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


CONTACT_TOPICS = (
    '/chassis_contacts',
    '/front_caster_contacts',
    '/left_rear_wheel_contacts',
    '/right_rear_wheel_contacts',
)


@dataclass
class PoseSample:
    stamp_ns: int
    x: float
    y: float
    yaw: float
    linear_x: Optional[float] = None
    linear_y: Optional[float] = None
    angular_z: Optional[float] = None


@dataclass
class TwistSample:
    stamp_ns: int
    linear_x: float
    angular_z: float


@dataclass
class JointSample:
    stamp_ns: int
    velocities: Dict[str, float]


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def unwrap_delta(previous: float, current: float) -> float:
    return math.atan2(
        math.sin(current - previous),
        math.cos(current - previous),
    )


def resolve_bag_path(path: Path) -> Path:
    path = path.expanduser().resolve()
    if (path / 'metadata.yaml').is_file():
        return path
    bag = path / 'bag'
    if (bag / 'metadata.yaml').is_file():
        return bag
    raise FileNotFoundError(
        f'{path} is not a rosbag directory or run directory containing bag/'
    )


def open_reader(bag_path: Path):
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(
        uri=str(bag_path),
        storage_id='sqlite3',
    )
    converter_options = rosbag2_py.ConverterOptions('', '')
    reader.open(storage_options, converter_options)
    return reader


def topic_types(reader) -> Dict[str, str]:
    return {
        item.name: item.type
        for item in reader.get_all_topics_and_types()
    }


def message_time_ns(recorded_ns: int, msg) -> int:
    header = getattr(msg, 'header', None)
    stamp = getattr(header, 'stamp', None)
    if stamp is None:
        return recorded_ns
    ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    return ns if ns > 0 else recorded_ns


def pose_sample(stamp_ns: int, pose, twist=None) -> PoseSample:
    yaw = yaw_from_quaternion(pose.orientation)
    if twist is None:
        return PoseSample(stamp_ns, pose.position.x, pose.position.y, yaw)
    linear_x = (
        math.cos(yaw) * twist.linear.x
        + math.sin(yaw) * twist.linear.y
    )
    linear_y = (
        -math.sin(yaw) * twist.linear.x
        + math.cos(yaw) * twist.linear.y
    )
    return PoseSample(
        stamp_ns,
        pose.position.x,
        pose.position.y,
        yaw,
        linear_x,
        linear_y,
        twist.angular.z,
    )


def choose_model_index(
    names: Sequence[str],
    requested: str,
    fallback_terms: Sequence[str],
) -> Optional[int]:
    if requested:
        for index, name in enumerate(names):
            if name == requested:
                return index
    for index, name in enumerate(names):
        lower = name.lower()
        if any(term in lower for term in fallback_terms):
            return index
    ignored = ('ground_plane', 'sun', 'floor', 'wall')
    for index, name in enumerate(names):
        lower = name.lower()
        if not any(term in lower for term in ignored):
            return index
    return None


def read_bag(
    bag_path: Path,
    model_name: str,
) -> Tuple[
    Dict[str, int],
    List[PoseSample],
    List[PoseSample],
    List[PoseSample],
    List[TwistSample],
    List[TwistSample],
    List[JointSample],
    Dict[str, int],
]:
    reader = open_reader(bag_path)
    types = topic_types(reader)
    message_types = {
        topic: get_message(type_name)
        for topic, type_name in types.items()
    }
    counts: Dict[str, int] = {}
    truth_direct: List[PoseSample] = []
    truth_relay: List[PoseSample] = []
    odom: List[PoseSample] = []
    amcl: List[PoseSample] = []
    cmd: List[TwistSample] = []
    nav_cmd: List[TwistSample] = []
    joints: List[JointSample] = []
    contacts = {topic: 0 for topic in CONTACT_TOPICS}

    while reader.has_next():
        topic, data, recorded_ns = reader.read_next()
        counts[topic] = counts.get(topic, 0) + 1
        msg_type = message_types.get(topic)
        if msg_type is None:
            continue
        msg = deserialize_message(data, msg_type)
        # Use bag receive time for cross-topic windows. Some simulation topics
        # carry ROS/Gazebo time in headers while command messages do not have a
        # header, so mixing timestamp sources makes calibration windows miss
        # odom, AMCL, and joint-state samples from the same bag interval.
        stamp_ns = recorded_ns

        if topic in ('/gazebo/model_states', '/gazebo_truth/model_states'):
            index = choose_model_index(
                msg.name,
                model_name,
                ('rectangular', 'sweeper', 'robot', 'create'),
            )
            if index is not None:
                target = (
                    truth_relay
                    if topic == '/gazebo_truth/model_states'
                    else truth_direct
                )
                target.append(
                    pose_sample(stamp_ns, msg.pose[index], msg.twist[index])
                )
        elif topic == '/odom':
            odom.append(
                pose_sample(stamp_ns, msg.pose.pose, msg.twist.twist)
            )
        elif topic == '/amcl_pose':
            amcl.append(pose_sample(stamp_ns, msg.pose.pose))
        elif topic == '/cmd_vel':
            cmd.append(TwistSample(stamp_ns, msg.linear.x, msg.angular.z))
        elif topic == '/cmd_vel_navigation':
            nav_cmd.append(TwistSample(stamp_ns, msg.linear.x, msg.angular.z))
        elif topic == '/joint_states':
            velocities = {
                name: velocity
                for name, velocity in zip(msg.name, msg.velocity)
            }
            joints.append(JointSample(stamp_ns, velocities))
        elif topic in contacts and getattr(msg, 'states', None):
            active = [
                state for state in msg.states
                if not is_routine_ground_contact(state)
            ]
            contacts[topic] += len(active)

    truth = truth_relay if truth_relay else truth_direct
    return counts, truth, odom, amcl, cmd, nav_cmd, joints, contacts


def is_routine_ground_contact(state) -> bool:
    names = (state.collision1_name.lower(), state.collision2_name.lower())
    return any(
        term in name
        for name in names
        for term in ('floor', 'ground_plane', 'ground::')
    )


def duration_s(samples: Sequence) -> float:
    if len(samples) < 2:
        return 0.0
    return max(0.0, (samples[-1].stamp_ns - samples[0].stamp_ns) / 1e9)


def path_distance(samples: Sequence[PoseSample]) -> float:
    distance = 0.0
    for previous, current in zip(samples, samples[1:]):
        distance += math.hypot(current.x - previous.x, current.y - previous.y)
    return distance


def yaw_change(samples: Sequence[PoseSample]) -> float:
    if len(samples) < 2:
        return 0.0
    total = 0.0
    previous = samples[0].yaw
    for sample in samples[1:]:
        total += unwrap_delta(previous, sample.yaw)
        previous = sample.yaw
    return total


def integrate_twists(samples: Sequence[TwistSample]) -> Tuple[float, float]:
    if len(samples) < 2:
        return (0.0, 0.0)
    distance = 0.0
    yaw = 0.0
    previous = samples[0]
    for current in samples[1:]:
        dt = max(0.0, (current.stamp_ns - previous.stamp_ns) / 1e9)
        distance += previous.linear_x * dt
        yaw += previous.angular_z * dt
        previous = current
    return distance, yaw


def command_window(
    samples: Sequence[TwistSample],
    epsilon: float = 1e-6,
) -> Optional[Tuple[int, int]]:
    first_index = None
    last_nonzero_index = None
    for index, sample in enumerate(samples):
        moving = (
            abs(sample.linear_x) > epsilon
            or abs(sample.angular_z) > epsilon
        )
        if moving and first_index is None:
            first_index = index
        if moving:
            last_nonzero_index = index
    if first_index is None or last_nonzero_index is None:
        return None
    end_index = last_nonzero_index
    for index in range(last_nonzero_index + 1, len(samples)):
        sample = samples[index]
        if (
            abs(sample.linear_x) <= epsilon
            and abs(sample.angular_z) <= epsilon
        ):
            end_index = index
            break
    return samples[first_index].stamp_ns, samples[end_index].stamp_ns


def windowed_samples(samples: Sequence, start_ns: int, end_ns: int) -> List:
    window = []
    previous = None
    added_previous = False
    for sample in samples:
        if sample.stamp_ns < start_ns:
            previous = sample
            continue
        if not added_previous and previous is not None:
            window.append(previous)
            added_previous = True
        if sample.stamp_ns <= end_ns:
            window.append(sample)
            continue
        window.append(sample)
        break
    return window


def calibration_window_summary(
    cmd: Sequence[TwistSample],
    truth: Sequence[PoseSample],
    odom: Sequence[PoseSample],
    amcl: Sequence[PoseSample],
    joints: Sequence[JointSample],
    wheel_radius: float,
    expected_distance: Optional[float],
    expected_yaw: Optional[float],
) -> Optional[Dict[str, object]]:
    window = command_window(cmd)
    if window is None:
        return None
    start_ns, end_ns = window
    cmd_window = [
        sample for sample in cmd
        if start_ns <= sample.stamp_ns <= end_ns
    ]
    truth_window = windowed_samples(truth, start_ns, end_ns)
    odom_window = windowed_samples(odom, start_ns, end_ns)
    amcl_window = windowed_samples(amcl, start_ns, end_ns)
    joint_window = windowed_samples(joints, start_ns, end_ns)
    cmd_distance, cmd_yaw = integrate_twists(cmd_window)
    truth_distance = path_distance(truth_window)
    odom_distance = path_distance(odom_window)
    amcl_distance = path_distance(amcl_window)
    truth_yaw = yaw_change(truth_window)
    odom_yaw = yaw_change(odom_window)
    amcl_yaw = yaw_change(amcl_window)
    return {
        'start_ns': start_ns,
        'end_ns': end_ns,
        'commanded_time_required_s': (end_ns - start_ns) / 1e9,
        'sample_counts': {
            'gazebo_truth': len(truth_window),
            'odom': len(odom_window),
            'amcl_pose': len(amcl_window),
            'cmd_vel': len(cmd_window),
            'joint_states': len(joint_window),
        },
        'distance_m': {
            'cmd_integrated': cmd_distance,
            'gazebo': truth_distance,
            'odom': odom_distance,
            'amcl_map': amcl_distance,
        },
        'yaw_rad': {
            'cmd_integrated': cmd_yaw,
            'gazebo': truth_yaw,
            'odom': odom_yaw,
            'amcl_map': amcl_yaw,
        },
        'expected_errors': {
            'cmd_distance_minus_expected': (
                None if expected_distance is None
                else cmd_distance - expected_distance
            ),
            'odom_distance_minus_expected': (
                None if expected_distance is None
                else odom_distance - expected_distance
            ),
            'gazebo_distance_minus_expected': (
                None if expected_distance is None
                else truth_distance - expected_distance
            ),
            'amcl_distance_minus_expected': (
                None if expected_distance is None
                else amcl_distance - expected_distance
            ),
            'cmd_yaw_minus_expected': (
                None if expected_yaw is None else cmd_yaw - expected_yaw
            ),
            'odom_yaw_minus_expected': (
                None if expected_yaw is None else odom_yaw - expected_yaw
            ),
            'gazebo_yaw_minus_expected': (
                None if expected_yaw is None else truth_yaw - expected_yaw
            ),
            'amcl_yaw_minus_expected': (
                None if expected_yaw is None else amcl_yaw - expected_yaw
            ),
        },
        'wheels': wheel_summary(joint_window, wheel_radius),
    }


def max_lateral_slip(samples: Sequence[PoseSample]) -> float:
    slip = 0.0
    for sample in samples:
        if sample.linear_y is None:
            continue
        slip = max(slip, abs(sample.linear_y))
    return slip


def lateral_slip_ratio(samples: Sequence[PoseSample]) -> float:
    lateral = []
    forward = []
    for sample in samples:
        if sample.linear_y is None or sample.linear_x is None:
            continue
        lateral.append(abs(sample.linear_y))
        forward.append(abs(sample.linear_x))
    if not lateral:
        return 0.0
    return (sum(lateral) / len(lateral)) / max(
        1e-9,
        sum(forward) / max(1, len(forward)),
    )


def wheel_summary(
    samples: Sequence[JointSample],
    wheel_radius: float,
) -> Dict[str, object]:
    names = sorted({
        name
        for sample in samples
        for name in sample.velocities
        if 'wheel' in name.lower()
    })
    totals = {name: 0.0 for name in names}
    max_abs = {name: 0.0 for name in names}
    if len(samples) >= 2:
        previous = samples[0]
        for current in samples[1:]:
            dt = max(0.0, (current.stamp_ns - previous.stamp_ns) / 1e9)
            for name in names:
                velocity = previous.velocities.get(name)
                if velocity is None:
                    continue
                totals[name] += velocity * dt
                max_abs[name] = max(max_abs[name], abs(velocity))
            previous = current
    return {
        'names': names,
        'max_abs_velocity_rad_s': max_abs,
        'integrated_wheel_travel_m': {
            name: turns * wheel_radius for name, turns in totals.items()
        },
    }


def ratio(numerator: float, denominator: float) -> Optional[float]:
    if abs(denominator) < 1e-9:
        return None
    return numerator / denominator


def fmt(value: Optional[float], unit: str = '') -> str:
    if value is None:
        return 'n/a'
    return f'{value:.4f}{unit}'


def build_report(
    bag_path: Path,
    model_name: str,
    wheel_radius: float,
    expected_distance: Optional[float] = None,
    expected_yaw: Optional[float] = None,
) -> Dict[str, object]:
    (
        counts,
        truth,
        odom,
        amcl,
        cmd,
        nav_cmd,
        joints,
        contacts,
    ) = read_bag(bag_path, model_name)

    truth_distance = path_distance(truth)
    odom_distance = path_distance(odom)
    amcl_distance = path_distance(amcl)
    truth_yaw = yaw_change(truth)
    odom_yaw = yaw_change(odom)
    amcl_yaw = yaw_change(amcl)
    cmd_distance, cmd_yaw = integrate_twists(cmd)
    nav_cmd_distance, nav_cmd_yaw = integrate_twists(nav_cmd)

    metrics = {
        'bag': str(bag_path),
        'message_counts': counts,
        'sample_counts': {
            'gazebo_truth': len(truth),
            'odom': len(odom),
            'amcl_pose': len(amcl),
            'cmd_vel': len(cmd),
            'cmd_vel_navigation': len(nav_cmd),
            'joint_states': len(joints),
        },
        'duration_s': {
            'gazebo_truth': duration_s(truth),
            'odom': duration_s(odom),
            'cmd_vel': duration_s(cmd),
        },
        'gazebo_truth_source': (
            '/gazebo_truth/model_states'
            if counts.get('/gazebo_truth/model_states', 0)
            else '/gazebo/model_states'
        ),
        'distance_m': {
            'gazebo': truth_distance,
            'odom': odom_distance,
            'amcl_map': amcl_distance,
            'cmd_integrated': cmd_distance,
            'cmd_navigation_integrated': nav_cmd_distance,
        },
        'yaw_rad': {
            'gazebo': truth_yaw,
            'odom': odom_yaw,
            'amcl_map': amcl_yaw,
            'cmd_integrated': cmd_yaw,
            'cmd_navigation_integrated': nav_cmd_yaw,
        },
        'expected': {
            'distance_m': expected_distance,
            'yaw_rad': expected_yaw,
        },
        'expected_errors': {
            'cmd_distance_minus_expected': (
                None if expected_distance is None
                else cmd_distance - expected_distance
            ),
            'odom_distance_minus_expected': (
                None if expected_distance is None
                else odom_distance - expected_distance
            ),
            'gazebo_distance_minus_expected': (
                None if expected_distance is None
                else truth_distance - expected_distance
            ),
            'cmd_yaw_minus_expected': (
                None if expected_yaw is None else cmd_yaw - expected_yaw
            ),
            'odom_yaw_minus_expected': (
                None if expected_yaw is None else odom_yaw - expected_yaw
            ),
            'gazebo_yaw_minus_expected': (
                None if expected_yaw is None else truth_yaw - expected_yaw
            ),
        },
        'scale_errors': {
            'linear_odom_over_gazebo': ratio(
                odom_distance, truth_distance
            ),
            'angular_odom_over_gazebo': ratio(odom_yaw, truth_yaw),
            'linear_gazebo_over_cmd': ratio(
                truth_distance, cmd_distance
            ),
            'angular_gazebo_over_cmd': ratio(truth_yaw, cmd_yaw),
        },
        'slip': {
            'max_lateral_body_velocity_m_s': max_lateral_slip(truth),
            'mean_lateral_over_forward_ratio': lateral_slip_ratio(truth),
        },
        'contacts': contacts,
        'wheels': wheel_summary(joints, wheel_radius),
        'calibration_window': calibration_window_summary(
            cmd,
            truth,
            odom,
            amcl,
            joints,
            wheel_radius,
            expected_distance,
            expected_yaw,
        ),
    }
    return metrics


def print_report(report: Dict[str, object]) -> None:
    counts = report['sample_counts']
    distance = report['distance_m']
    yaw = report['yaw_rad']
    expected = report['expected']
    expected_errors = report['expected_errors']
    scales = report['scale_errors']
    slip = report['slip']

    print('Physics bag analysis')
    print(f"bag: {report['bag']}")
    print('')
    print('Samples')
    for name, count in counts.items():
        print(f'  {name}: {count}')
    print('')
    if report.get('calibration_window') is not None:
        window = report['calibration_window']
        window_distance = window['distance_m']
        window_yaw = window['yaw_rad']
        window_errors = window['expected_errors']
        print('Calibration Window')
        print(
            '  commanded time required: '
            f"{fmt(window['commanded_time_required_s'], ' s')}"
        )
        print(
            '  distance cmd/odom/gazebo/AMCL: '
            f"{fmt(window_distance['cmd_integrated'], ' m')} / "
            f"{fmt(window_distance['odom'], ' m')} / "
            f"{fmt(window_distance['gazebo'], ' m')} / "
            f"{fmt(window_distance['amcl_map'], ' m')}"
        )
        if expected['distance_m'] is not None:
            print(
                '  distance error cmd/odom/gazebo/AMCL: '
                f"{fmt(window_errors['cmd_distance_minus_expected'], ' m')} / "
                f"{fmt(window_errors['odom_distance_minus_expected'], ' m')} / "
                f"{fmt(window_errors['gazebo_distance_minus_expected'], ' m')} / "
                f"{fmt(window_errors['amcl_distance_minus_expected'], ' m')}"
            )
        print(
            '  yaw cmd/odom/gazebo/AMCL: '
            f"{fmt(window_yaw['cmd_integrated'], ' rad')} / "
            f"{fmt(window_yaw['odom'], ' rad')} / "
            f"{fmt(window_yaw['gazebo'], ' rad')} / "
            f"{fmt(window_yaw['amcl_map'], ' rad')}"
        )
        print('  wheel travel:')
        wheels = window['wheels']
        for name in wheels['names']:
            travel = wheels['integrated_wheel_travel_m'].get(name, 0.0)
            print(f'    {name}: {travel:.4f} m')
        print('')
    print('Distance')
    print(f"  odom: {fmt(distance['odom'], ' m')}")
    print(f"  gazebo: {fmt(distance['gazebo'], ' m')}")
    print(f"  AMCL/map: {fmt(distance['amcl_map'], ' m')}")
    print(f"  cmd integrated: {fmt(distance['cmd_integrated'], ' m')}")
    print(
        '  cmd_vel_navigation integrated: '
        f"{fmt(distance['cmd_navigation_integrated'], ' m')}"
    )
    if expected['distance_m'] is not None:
        print(f"  expected: {fmt(expected['distance_m'], ' m')}")
        print(
            '  error cmd/odom/gazebo: '
            f"{fmt(expected_errors['cmd_distance_minus_expected'], ' m')} / "
            f"{fmt(expected_errors['odom_distance_minus_expected'], ' m')} / "
            f"{fmt(expected_errors['gazebo_distance_minus_expected'], ' m')}"
        )
    print('')
    print('Yaw')
    print(f"  odom: {fmt(yaw['odom'], ' rad')}")
    print(f"  gazebo: {fmt(yaw['gazebo'], ' rad')}")
    print(f"  AMCL/map: {fmt(yaw['amcl_map'], ' rad')}")
    print(f"  cmd integrated: {fmt(yaw['cmd_integrated'], ' rad')}")
    print(
        '  cmd_vel_navigation integrated: '
        f"{fmt(yaw['cmd_navigation_integrated'], ' rad')}"
    )
    if expected['yaw_rad'] is not None:
        print(f"  expected: {fmt(expected['yaw_rad'], ' rad')}")
        print(
            '  error cmd/odom/gazebo: '
            f"{fmt(expected_errors['cmd_yaw_minus_expected'], ' rad')} / "
            f"{fmt(expected_errors['odom_yaw_minus_expected'], ' rad')} / "
            f"{fmt(expected_errors['gazebo_yaw_minus_expected'], ' rad')}"
        )
    print('')
    print('Scale errors')
    print(
        '  linear odom/gazebo: '
        f"{fmt(scales['linear_odom_over_gazebo'])}"
    )
    print(
        '  angular odom/gazebo: '
        f"{fmt(scales['angular_odom_over_gazebo'])}"
    )
    print(
        '  linear gazebo/cmd: '
        f"{fmt(scales['linear_gazebo_over_cmd'])}"
    )
    print(
        '  angular gazebo/cmd: '
        f"{fmt(scales['angular_gazebo_over_cmd'])}"
    )
    print('')
    print('Slip')
    print(
        '  max lateral body velocity: '
        f"{fmt(slip['max_lateral_body_velocity_m_s'], ' m/s')}"
    )
    print(
        '  mean lateral/forward velocity ratio: '
        f"{fmt(slip['mean_lateral_over_forward_ratio'])}"
    )
    print('')
    print('Contact counts')
    for topic, count in report['contacts'].items():
        print(f'  {topic}: {count}')
    print('')
    print('Wheel motion')
    wheels = report['wheels']
    for name in wheels['names']:
        max_velocity = wheels['max_abs_velocity_rad_s'].get(name, 0.0)
        travel = wheels['integrated_wheel_travel_m'].get(name, 0.0)
        print(
            f'  {name}: max={max_velocity:.4f} rad/s '
            f'integrated_travel={travel:.4f} m'
        )


def parse_args(argv: Optional[Iterable[str]] = None):
    parser = argparse.ArgumentParser(
        description='Analyze Gazebo truth, odom, commands, wheels, contacts '
        'from a ROS 2 bag or Robot Run Manager run directory.',
    )
    parser.add_argument(
        'path',
        type=Path,
        help='Path to a rosbag directory or run directory containing bag/.',
    )
    parser.add_argument(
        '--model-name',
        default='rectangular_sweeper',
        help='Gazebo model name in /gazebo/model_states.',
    )
    parser.add_argument(
        '--wheel-radius',
        type=float,
        default=0.112,
        help='Drive wheel radius in metres for joint-state travel estimates.',
    )
    parser.add_argument(
        '--json',
        action='store_true',
        help='Print machine-readable JSON instead of the text report.',
    )
    parser.add_argument(
        '--expected-yaw',
        type=float,
        default=None,
        help='Expected yaw change in radians for a calibration run.',
    )
    parser.add_argument(
        '--expected-distance',
        type=float,
        default=None,
        help='Expected distance in metres for a calibration run.',
    )
    parser.add_argument(
        '--write-summary',
        action='store_true',
        help='Write physics_summary.json next to metadata.json for run paths.',
    )
    return parser.parse_args(argv)


def main(argv: Optional[Iterable[str]] = None) -> int:
    args = parse_args(argv)
    bag_path = resolve_bag_path(args.path)
    report = build_report(
        bag_path,
        args.model_name,
        args.wheel_radius,
        expected_distance=args.expected_distance,
        expected_yaw=args.expected_yaw,
    )
    if args.json:
        print(json.dumps(report, indent=2, sort_keys=True))
    else:
        print_report(report)

    if args.write_summary:
        output_dir = args.path if (args.path / 'bag').is_dir() else bag_path
        output = output_dir / 'physics_summary.json'
        output.write_text(
            json.dumps(report, indent=2, sort_keys=True) + '\n',
            encoding='utf-8',
        )
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
