#!/usr/bin/env python3
"""Record a real stationary motor-controller startup with no motion inputs.

Only the driver and wheel-only EKF run on private ROS domain 94. The driver's
cmd_vel subscription is remapped to an unused private topic. No autonomous or
teleop nodes are started. Serial motor-speed commands must all remain zero.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time
os.environ.update(ROS_DOMAIN_ID='94',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
os.environ.pop('CYCLONEDDS_URI',None)
import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import String,Int32MultiArray
from rclpy.qos import qos_profile_sensor_data
import yaml

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds',type=float,default=60)
    parser.add_argument('--dynamic-process-noise',choices=['false','true'],default='false')
    args=parser.parse_args()
    # Refuse to contend with another physical driver, regardless of ROS domain.
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():continue
        try:cmd=(entry/'cmdline').read_bytes().split(b'\0')
        except OSError:continue
        if cmd and cmd[0].endswith(b'/generic_motor_driver'):
            raise RuntimeError('A motor driver is already active: '+entry.name)
    port=Path('/dev/motor_controller')
    if not port.exists():raise RuntimeError('Motor controller unavailable')
    run_id='stationary-startup_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    out=Path.home()/'test_ws/runs'/run_id;out.mkdir(parents=True)
    calibration=out/'calibration';calibration.mkdir()
    for source in ['src/create_robot/create_driver/config/ekf_wheel_only.yaml',
                   'src/create_robot/create_driver/src/generic_motor_driver.cpp',
                   'src/create_robot/create_driver/include/create_driver/generic_motor_driver.h']:
        shutil.copy2(ROOT/source,calibration/Path(source).name)
    ekf_file=calibration/'ekf_wheel_only.yaml'
    ekf_config=yaml.safe_load(ekf_file.read_text())
    ekf_config['ekf_filter_node']['ros__parameters']['dynamic_process_noise_covariance']=(args.dynamic_process_noise=='true')
    ekf_file.write_text(yaml.safe_dump(ekf_config,sort_keys=False))
    topics=['/serial_rx','/serial_tx','/wheel/odometry','/odom','/diagnostics','/rosout',
            '/tf','/tf_static','/motor_speeds','/parameter_events','/stationary_validation/no_motion_cmd']
    metadata={'schema_version':1,'run_id':run_id,'status':'recording',
              'started_utc':datetime.now(timezone.utc).isoformat(),'scenario':'stationary hardware startup regression',
              'machine_role':'Real Robot','ros_domain_id':94,'device':str(port.resolve()),
              'bag_directory':'bag','topics_requested':topics,'motion_input_isolated':True,'commands':[],
              'dynamic_process_noise_covariance':args.dynamic_process_noise=='true',
              'duration_requested_s':args.seconds}
    processes=[];logs=[];node=None
    def start(label,command):
        log=open(out/(label+'.log'),'w');logs.append(log)
        p=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append((label,p));metadata['commands'].append(command)
        return p
    report={'run_directory':str(out),'motion_input_isolated':True,'passed':False,
            'dynamic_process_noise_covariance':args.dynamic_process_noise=='true'}
    samples={'/wheel/odometry':[],'/odom':[]};rx=[];tx=[];speeds=[]
    try:
        rclpy.init();node=rclpy.create_node('real_stationary_startup_observer')
        def odom(topic,msg):
            samples[topic].append({'t':msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                                  'x':msg.pose.pose.position.x,'y':msg.pose.pose.position.y,
                                  'vx':msg.twist.twist.linear.x,'wz':msg.twist.twist.angular.z,
                                  'cov_x':msg.pose.covariance[0],'cov_y':msg.pose.covariance[7],
                                  'cov_yaw':msg.pose.covariance[35]})
        subs=[node.create_subscription(Odometry,t,lambda msg,t=t:odom(t,msg),qos_profile_sensor_data) for t in samples]
        subs.extend([node.create_subscription(String,'/serial_rx',lambda msg:rx.append(msg.data),10),
                     node.create_subscription(String,'/serial_tx',lambda msg:tx.append(msg.data),10),
                     node.create_subscription(Int32MultiArray,'/motor_speeds',lambda msg:speeds.append(list(msg.data)),10)])
        recorder=start('recorder',['ros2','bag','record','-o',str(out/'bag'),'--polling-interval','50',*topics])
        deadline=time.monotonic()+10
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if 'Listening for topics' in (out/'recorder.log').read_text(errors='replace'):break
            if recorder.poll() is not None:raise RuntimeError('Rosbag recorder exited before startup')
        else:raise RuntimeError('Rosbag recorder did not become ready')
        start('ekf',['ros2','run','robot_localization','ekf_node','--ros-args','-r','__node:=ekf_filter_node',
                     '--params-file',str(calibration/'ekf_wheel_only.yaml'),'-r','odometry/filtered:=/odom'])
        start('driver',['ros2','run','generic_motor_driver','generic_motor_driver','--ros-args',
                        '-p','dev:=/dev/motor_controller','-p','publish_tf:=false',
                        '-p','base_frame:=base_footprint','-p','odom_frame:=odom',
                        '-r','odom:=/wheel/odometry','-r','cmd_vel:=/stationary_validation/no_motion_cmd'])
        (out/'metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
        print('Recording stationary startup for',args.seconds,'seconds:',out,flush=True)
        deadline=time.monotonic()+args.seconds
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if any(any(v!=0 for v in values) for values in speeds[-5:]):
                raise RuntimeError('Unexpected nonzero motor speed command')
        report['topics']={}
        failures=[]
        for topic,values in samples.items():
            if not values:
                failures.append('No messages: '+topic);continue
            start_value,end_value=values[0],values[-1]
            report['topics'][topic]={'count':len(values),'first':start_value,'last':end_value,
                                    'max_abs_linear_speed_m_s':max(abs(v['vx']) for v in values),
                                    'max_abs_yaw_rate_rad_s':max(abs(v['wz']) for v in values),
                                    'max_distance_from_start_m':max(math.hypot(v['x']-start_value['x'],v['y']-start_value['y']) for v in values)}
            if any(not math.isfinite(v[k]) for v in values for k in ['x','y','vx','wz','cov_x','cov_y']):
                failures.append('Nonfinite odometry: '+topic)
            if max(abs(v['vx']) for v in values)>.01 or max(abs(v['wz']) for v in values)>.02:
                failures.append('Stationary velocity exceeded tolerance: '+topic)
            if max(math.hypot(v['x'],v['y']) for v in values)>.01:
                failures.append('Startup position jumped beyond 1 cm: '+topic)
        counts=[]
        for message in rx:
            match=re.search(r'\$MAll:([^#]+)#',message)
            if match:
                try:counts.append([float(v) for v in match.group(1).split(',')[:2]])
                except ValueError:pass
        report['serial_rx_messages']=len(rx)
        report['first_absolute_encoder_counts']=counts[0] if counts else None
        report['last_absolute_encoder_counts']=counts[-1] if counts else None
        report['absolute_encoder_samples']=len(counts)
        report['motor_speed_messages']=len(speeds)
        report['all_motor_speed_commands_zero']=bool(speeds) and all(all(v==0 for v in row) for row in speeds)
        commands=[m.group(1) for row in tx for m in re.finditer(r'\$spd:([^#]+)#',row)]
        report['serial_speed_commands']=len(commands)
        report['all_serial_speed_commands_zero']=bool(commands) and all(all(float(v)==0 for v in row.split(',')) for row in commands)
        if not report['all_motor_speed_commands_zero'] or not report['all_serial_speed_commands_zero']:
            failures.append('Missing or nonzero motor command evidence')
        if not counts:failures.append('No absolute encoder samples captured')
        report['failures']=failures;report['passed']=not failures
        report['samples']=samples
    except BaseException as exc:
        report['error']=repr(exc)
        raise
    finally:
        # Stop hardware driver first, after a test in which only zero speed is possible.
        for label,p in reversed(processes):
            try:os.killpg(p.pid,signal.SIGINT)
            except ProcessLookupError:pass
            try:p.wait(timeout=10)
            except subprocess.TimeoutExpired:pass
            if label=='recorder':
                end=time.monotonic()+5
                while not (out/'bag/metadata.yaml').exists() and time.monotonic()<end:time.sleep(.05)
            try:os.killpg(p.pid,signal.SIGKILL)
            except ProcessLookupError:pass
        if node is not None:node.destroy_node();rclpy.shutdown()
        for f in logs:f.close()
        metadata.update(status='complete' if report['passed'] else 'failed',ended_utc=datetime.now(timezone.utc).isoformat())
        (out/'metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
        (out/'startup_report.json').write_text(json.dumps(report,indent=2)+'\n')
        summary={k:v for k,v in report.items() if k!='samples'}
        print(json.dumps(summary,indent=2),flush=True)
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
