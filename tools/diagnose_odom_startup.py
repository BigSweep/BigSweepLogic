#!/usr/bin/env python3
"""Reproduce encoder startup on PTY only, private domain 93; no real hardware."""
import argparse
import math
import json
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import tempfile
import time
import uuid
os.environ.update(ROS_DOMAIN_ID='93', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
os.environ.pop('CYCLONEDDS_URI',None)
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

ROOT=Path(__file__).resolve().parents[1]

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--scenario',choices=['stationary','invalid','step','fragmented'],default='stationary')
    parser.add_argument('--output',type=Path,default=ROOT/'tools/odom_startup_diagnosis.json')
    parser.add_argument('--assert-fixed',action='store_true')
    args=parser.parse_args()
    master, slave=pty.openpty()
    port=os.ttyname(slave)
    assert port.startswith('/dev/pts/'), 'Only pseudo-terminal devices allowed'
    # Isolate observations even when another developer uses domain 93.
    namespace='/encoder_probe_'+uuid.uuid4().hex
    wheel_topic=namespace+'/wheel/odometry'
    fused_topic=namespace+'/odometry/filtered'
    args.output.parent.mkdir(parents=True,exist_ok=True)
    processes=[]
    samples={'/wheel/odometry':[],'/odometry/filtered':[]}
    with tempfile.TemporaryDirectory(prefix='odom_startup_') as temp:
        logs=[]
        def start(label,command):
            f=open(Path(temp)/(label+'.log'),'w+');logs.append((label,f))
            p=subprocess.Popen(command,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
            processes.append(p)
        start('driver',['ros2','run','generic_motor_driver','generic_motor_driver','--ros-args',
                        '-p','dev:='+port,'-p','publish_tf:=false','-p','swap_motors:=true',
                        '-p','linear_odom_sign:=-1.0','-r','odom:='+wheel_topic,
                        '-r','cmd_vel:='+namespace+'/cmd_vel'])
        start('ekf',['ros2','run','robot_localization','ekf_node','--ros-args',
                     '-r','__node:=ekf_filter_node','--params-file',
                     str(ROOT/'src/create_robot/create_driver/config/ekf_wheel_only.yaml'),'-p','publish_tf:=false',
                     '-r','/wheel/odometry:='+wheel_topic,
                     '-r','odometry/filtered:='+fused_topic])
        rclpy.init();node=rclpy.create_node('mock_encoder_startup_probe')
        def callback(topic,msg):
            samples[topic].append({'t':msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                                   'x':msg.pose.pose.position.x,'y':msg.pose.pose.position.y,
                                   'vx':msg.twist.twist.linear.x,'wz':msg.twist.twist.angular.z,
                                   'cov_x':msg.pose.covariance[0]})
        subscriptions=[node.create_subscription(Odometry,wheel_topic if t=='/wheel/odometry' else fused_topic,lambda m,t=t:callback(t,m),qos_profile_sensor_data) for t in samples]
        start_time=time.monotonic();sending=False;first_count_time=None;pre_encoder_samples=None;cycle=0;fragment_half=False;last_fragment=0.
        try:
            while time.monotonic()-start_time<8:
                elapsed=time.monotonic()-start_time
                # Exercise pre-encoder loop ticks even when the fixed driver
                # correctly suppresses early odometry publication.
                if not sending and elapsed>=2.0:
                    pre_encoder_samples=len(samples['/wheel/odometry'])
                    sending=True;first_count_time=elapsed
                if sending:
                    # Same initial counts as the physical startup log.
                    # The step scenario adds 1,000 real counts to each wheel.
                    step=1000 if args.scenario=='step' and elapsed>=5.0 else 0
                    packet=f'$MAll:{16658548+step},{-16547363-step},0,0#\r\n'.encode()
                    if args.scenario=='fragmented':
                        if elapsed-last_fragment>=.08:
                            cut=len(packet)//2
                            os.write(master,packet[cut:] if fragment_half else b'noise$broken'+packet[:cut])
                            fragment_half=not fragment_half;last_fragment=elapsed
                    else:
                        os.write(master,packet)
                elif args.scenario=='invalid':
                    invalid=[b'$MTEP:0,0,0,0#',b'$MAll:16658548,,0,0#',
                             b'$MAll:nan,-16547363,0,0#',b'$MAll:inf,-16547363,0,0#',
                             b'$MAll:16658548oops,-16547363,0,0#',b'$MAll:16658548#']
                    os.write(master,invalid[cycle%len(invalid)]+b'\r\n');cycle+=1
                while select.select([master],[],[],0)[0]:
                    os.read(master,4096)  # Discard commands sent solely to this fake controller.
                rclpy.spin_once(node,timeout_sec=.01)
        finally:
            node.destroy_node();rclpy.shutdown()
            for p in processes:
                try:os.killpg(p.pid,signal.SIGINT)
                except ProcessLookupError:pass
            for p in processes:
                try:p.wait(timeout=5)
                except subprocess.TimeoutExpired:pass
                try:os.killpg(p.pid,signal.SIGKILL)
                except ProcessLookupError:pass
            os.close(master);os.close(slave)
            for name,f in logs:
                f.seek(0);(args.output.parent/(args.output.stem+'_'+name+'.log')).write_text(f.read());f.close()
        report={'simulated_serial_only':True,'serial_port':port,'ros_domain':93,
                'scenario':args.scenario,'namespace':namespace,'first_encoder_delivery_after_s':first_count_time,
                'pre_encoder_odom_samples':pre_encoder_samples,'samples':samples}
        summary={}
        for topic,values in samples.items():
            summary[topic]={'count':len(values),'max_abs_vx':max((abs(v['vx']) for v in values),default=0),
                            'max_abs_wz':max((abs(v['wz']) for v in values),default=0),
                            'last':values[-1] if values else None}
        report['summary']=summary
        args.output.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(summary,indent=2))
        if args.assert_fixed:
            assert pre_encoder_samples==0, 'Odometry published before valid encoder baseline'
            wheel=samples['/wheel/odometry'];fused=samples['/odometry/filtered']
            assert len(wheel)>10 and len(fused)>10, 'Missing driver/EKF data'
            assert all(math.isfinite(v[k]) for values in samples.values() for v in values for k in ('x','y','vx','wz','cov_x'))
            assert abs(wheel[0]['vx'])<1e-9 and abs(wheel[0]['wz'])<1e-9
            if args.scenario=='step':
                expected=1000*2*math.pi*.112/(64*576)
                assert abs(wheel[-1]['x']-expected)<1e-9, 'First real movement lost or misintegrated'
                assert summary['/wheel/odometry']['max_abs_vx']>0.01
                assert max(abs(v['vx']) for v in wheel if v['x']==0)<1e-9
                assert abs(wheel[-1]['vx'])<1e-9
                assert max(math.hypot(v['x'],v['y']) for v in fused)<1.0
            else:
                assert all(abs(v[k])<1e-9 for values in samples.values() for v in values for k in ('x','y','vx','wz'))
            assert summary['/wheel/odometry']['max_abs_vx']<10, 'False encoder velocity spike'
            print('Startup regression checks passed: '+args.scenario)

if __name__=='__main__':main()
