#!/usr/bin/env python3
"""One authorized, bounded real-robot drive with wheel-distance balancing.

No autonomous/teleop nodes. Private ROS domain 95, exclusive command topic,
20 Hz controller, fresh encoder/odom/lidar requirements, repeated zero stop.
Lidar is explicitly stopped and its serial-owning node retained at completion,
matching this robot's requirement to retain the handle to keep its motor stopped.
"""
import json,math,os,re,signal,subprocess,time
from datetime import datetime,timezone
from pathlib import Path
os.environ.update(ROS_DOMAIN_ID='95',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
os.environ.pop('CYCLONEDDS_URI',None)
import numpy as np
import rclpy
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer,TransformListener
import yaml
from balanced_drive_control import adaptive_command,wheel_travel

ROOT=Path(__file__).resolve().parents[1]
CMD='/distance_validation/cmd_vel'


def main():
    existing_lidar=[]
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():continue
        try:a=(entry/'cmdline').read_bytes().split(b'\0');env=(entry/'environ').read_bytes().split(b'\0')
        except OSError:continue
        if a and a[0].endswith(b'/generic_motor_driver'):raise RuntimeError('Another motor driver is active: '+entry.name)
        if a and a[0].endswith(b'/rplidar_node'):
            if b'ROS_DOMAIN_ID=95' not in env:raise RuntimeError('Another lidar session is active: '+entry.name)
            existing_lidar.append(int(entry.name))
    run_id='balanced-1m_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    out=Path.home()/'test_ws/runs'/run_id;out.mkdir(parents=True)
    report={'run_directory':str(out),'target_encoder_distance_m':1.,'target_measured_speed_m_s':.08,'max_native_motor_command':1000,
            'dynamic_process_noise_covariance':True,'gyro_fusion_enabled':False,'passed':False,'motion_started':False}
    logs=[];children=[];node=None;pub=None;lidar_process=None
    last={};rows=[];odomrows=[];baseline=None;commands=[]
    def start(label,argv,retain=False):
        f=open(out/(label+'.log'),'w');logs.append(f)
        p=subprocess.Popen(argv,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        children.append((label,p,retain));return p
    try:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=rclpy.create_node('balanced_one_meter_controller');pub=node.create_publisher(Twist,CMD,10)
        buffer=Buffer();listener=TransformListener(buffer,node)
        def receive_odom(topic,msg):
            last[topic]=(time.monotonic(),msg)
            odomrows.append({'topic':topic,'t':msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                             'x':msg.pose.pose.position.x,'y':msg.pose.pose.position.y,
                             'pose_covariance':list(msg.pose.covariance),'twist_covariance':list(msg.twist.covariance),
                             'vx':msg.twist.twist.linear.x,'wz':msg.twist.twist.angular.z})
        def receive_serial(msg):
            m=re.search(r'\$MAll:([^#]+)#',msg.data)
            if m:
                try:
                    values=[float(v) for v in m.group(1).split(',')[:2]]
                    if len(values)==2 and all(math.isfinite(v) for v in values):last['counts']=(time.monotonic(),values)
                except ValueError:pass
        subscriptions=[node.create_subscription(Odometry,t,lambda m,t=t:receive_odom(t,m),qos_profile_sensor_data) for t in ['/wheel/odometry','/odom']]
        subscriptions.extend([node.create_subscription(String,'/serial_rx',receive_serial,10),
                              node.create_subscription(LaserScan,'/scan',lambda m:last.update(scan=(time.monotonic(),m)),qos_profile_sensor_data)])
        topics=['/serial_rx','/serial_tx','/wheel/odometry','/odom','/diagnostics','/rosout','/tf','/tf_static',
                '/motor_speeds','/parameter_events','/scan','/joint_states',CMD]
        recorder=start('recorder',['ros2','bag','record','-o',str(out/'bag'),'--polling-interval','50',*topics])
        deadline=time.monotonic()+10
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if 'Listening for topics' in (out/'recorder.log').read_text(errors='replace'):break
        else:raise RuntimeError('Rosbag not ready')
        urdf=subprocess.check_output(['xacro',str(ROOT/'src/create_robot/create_description/urdf/rectangular_robot.urdf.xacro')],text=True)
        rsp=out/'robot_state_publisher.yaml';rsp.write_text(yaml.safe_dump({'robot_state_publisher':{'ros__parameters':{'robot_description':urdf}}}))
        start('robot_state_publisher',['ros2','run','robot_state_publisher','robot_state_publisher','--ros-args','--params-file',str(rsp)])
        ekf=yaml.safe_load((ROOT/'src/create_robot/create_driver/config/ekf_wheel_only.yaml').read_text())
        ekf['ekf_filter_node']['ros__parameters']['dynamic_process_noise_covariance']=True
        path=out/'ekf_wheel_only.yaml';path.write_text(yaml.safe_dump(ekf))
        start('ekf',['ros2','run','robot_localization','ekf_node','--ros-args','-r','__node:=ekf_filter_node','--params-file',str(path),'-r','odometry/filtered:=/odom'])
        start('driver',['ros2','run','generic_motor_driver','generic_motor_driver','--ros-args','-p','dev:=/dev/motor_controller',
                        '-p','publish_tf:=false','-p','max_motor_speed:=1000.0','-r','odom:=/wheel/odometry','-r','cmd_vel:='+CMD])
        if not existing_lidar:
            lidar_process=start('lidar',['ros2','run','rplidar_ros','rplidar_node','--ros-args','-p','serial_port:=/dev/lidar',
                                         '-p','serial_baudrate:=115200','-p','frame_id:=laser_frame','-p','angle_compensate:=true',
                                         '-p','auto_standby:=false'],retain=True)
        else:
            client=node.create_client(Empty,'/start_motor')
            if not client.wait_for_service(timeout_sec=3):raise RuntimeError('Retained lidar service missing')
            future=client.call_async(Empty.Request());deadline=time.monotonic()+3
            while not future.done() and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
        def zero():pub.publish(Twist())
        def ready():
            now=time.monotonic()
            return all(k in last and now-last[k][0]<age for k,age in [('counts',.8),('/wheel/odometry',.3),('/odom',.3),('scan',.5)])
        def front_distance():
            scan=last['scan'][1]
            tf=buffer.lookup_transform('base_footprint',scan.header.frame_id,Time())
            q=tf.transform.rotation;translation=tf.transform.translation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            points=[];valid=0
            for i,d in enumerate(scan.ranges):
                if not math.isfinite(d) or not scan.range_min<d<scan.range_max:continue
                valid+=1;angle=scan.angle_min+i*scan.angle_increment+yaw
                x=translation.x+d*math.cos(angle);y=translation.y+d*math.sin(angle)
                if x>0 and -.50<=y<=.40:points.append(x)
            if valid<100:raise RuntimeError('Insufficient valid lidar returns')
            return min(points,default=float('inf'))
        deadline=time.monotonic()+20
        while time.monotonic()<deadline:
            zero();rclpy.spin_once(node,timeout_sec=.05)
            if ready() and buffer.can_transform('base_footprint','laser_frame',Time()) and pub.get_subscription_count()>=1:break
        else:raise RuntimeError('Required fresh feedback/command subscriber unavailable')
        distance=front_distance();report['initial_front_obstacle_x_m']=distance
        if distance<2.30:raise RuntimeError(f'1 m path not clear: forward obstacle x={distance:.3f} m; require >=2.30 m from rear axle')
        print('Feedback ready; forward corridor clear. Holding zero 3 seconds before 1 m drive.',flush=True)
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:zero();rclpy.spin_once(node,timeout_sec=.05)
        if not ready():raise RuntimeError('Feedback became stale before motion')
        baseline=last['counts'][1][:];report['baseline_raw_counts']=baseline
        start_time=last_tick=time.monotonic();last_progress=start_time;progress_distance=0.;speed=0.;raw_base=0.;previous_left=previous_right=vl=vr=0.;report['motion_started']=True
        print('START 1 m forward; regulate measured speed to <=0.08 m/s, native command capped at 1000.',flush=True)
        while True:
            rclpy.spin_once(node,timeout_sec=.01);now=time.monotonic()
            if now-last_tick<.05:continue
            dt=now-last_tick;last_tick=now
            if not ready():raise RuntimeError('Stale feedback: '+str({k:round(now-last[k][0],3) if k in last else None for k in ['counts','/wheel/odometry','/odom','scan']}))
            left,right=wheel_travel(last['counts'][1],baseline);average=(left+right)/2
            if average-progress_distance>=.002:
                progress_distance=average;last_progress=now
            if (average<.01 and now-start_time>7.) or (average>=.01 and now-last_progress>3.):
                raise RuntimeError('No forward encoder progress within bounded native-command ramp')
            vl=.4*((left-previous_left)/dt)+.6*vl
            vr=.4*((right-previous_right)/dt)+.6*vr
            previous_left,previous_right=left,right
            if max(vl,vr)>.20:
                raise RuntimeError('Measured wheel speed exceeded 0.20 m/s guard')
            minimum=front_distance()
            raw=last['/wheel/odometry'][1];fused=last['/odom'][1]
            cov=list(fused.pose.covariance)
            if not all(math.isfinite(v) for v in cov) or any(cov[i]<-1e-8 for i in [0,7,35]):raise RuntimeError('Invalid EKF covariance')
            if cov[0]>1 or cov[7]>1 or cov[35]>.5:raise RuntimeError('EKF uncertainty exceeded bounded-test limits')
            if minimum<1.30:raise RuntimeError('Obstacle within 0.25 m of front footprint')
            if abs(left-right)>.02:raise RuntimeError('Wheel distance mismatch exceeded 2 cm')
            if min(left,right)<-.005:raise RuntimeError('Encoder travel indicates reverse motion')
            if max(left,right)>1.04:raise RuntimeError('Wheel distance exceeded target bound')
            if now-start_time>45:raise RuntimeError('Drive timeout')
            row={'elapsed_s':now-start_time,'left_m':left,'right_m':right,'difference_m':left-right,'average_m':average,
                 'ekf_x':fused.pose.pose.position.x,'ekf_y':fused.pose.pose.position.y,
                 'cov_x':cov[0],'cov_y':cov[7],'cov_yaw':cov[35],'front_obstacle_x_m':minimum}
            rows.append(row)
            if average>=1.:
                zero();report['stop_reason']='target reached';break
            speed,w,raw_base,desired=adaptive_command(left,right,vl,vr,raw_base,dt);msg=Twist();msg.linear.x=speed;msg.angular.z=w
            pub.publish(msg);commands.append({'elapsed_s':now-start_time,'v':speed,'w':w,'native_base_command':raw_base,'measured_left_v':vl,'measured_right_v':vr,'target_measured_v':desired})
            if len(rows)%20==0:print(f"d={average:.3f} m L-R={left-right:+.4f} m covXY=({cov[0]:.5f},{cov[7]:.5f})",flush=True)
        # Observe stopping/coast, without more motion commands.
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:zero();rclpy.spin_once(node,timeout_sec=.05)
        left,right=wheel_travel(last['counts'][1],baseline)
        report.update(final_left_m=left,final_right_m=right,final_average_m=(left+right)/2,
                      final_wheel_difference_m=left-right,max_wheel_difference_m=max(abs(r['difference_m']) for r in rows),
                      passed=abs((left+right)/2-1.)<.03 and abs(left-right)<.02)
    except BaseException as exc:
        report['error']=repr(exc);report['stop_reason']=str(exc)
        print('STOP:',exc,flush=True)
    finally:
        if node is not None and pub is not None:
            deadline=time.monotonic()+1
            while time.monotonic()<deadline:
                pub.publish(Twist());rclpy.spin_once(node,timeout_sec=.02)
            try:
                client=node.create_client(Empty,'/stop_motor')
                if client.wait_for_service(timeout_sec=2):
                    future=client.call_async(Empty.Request());deadline=time.monotonic()+3
                    while not future.done() and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
                    report['lidar_stop_service_completed']=future.done() and future.exception() is None
            except Exception as exc:report['lidar_stop_error']=str(exc)
        for label,p,retain in reversed(children):
            if retain:
                report['retained_stopped_lidar_wrapper_pid']=p.pid;continue
            try:os.killpg(p.pid,signal.SIGINT)
            except ProcessLookupError:pass
            try:p.wait(timeout=8)
            except subprocess.TimeoutExpired:pass
            if label=='recorder':
                deadline=time.monotonic()+3
                while not (out/'bag/metadata.yaml').exists() and time.monotonic()<deadline:time.sleep(.05)
            try:os.killpg(p.pid,signal.SIGKILL)
            except ProcessLookupError:pass
        if existing_lidar:report['retained_stopped_lidar_pid']=existing_lidar
        if node is not None:node.destroy_node();rclpy.shutdown()
        for f in logs:f.close()
        report['controller_samples']=rows;report['commands']=commands;report['odom_samples']=odomrows
        (out/'drive_report.json').write_text(json.dumps(report,indent=2)+'\n')
        metadata={'schema_version':1,'run_id':run_id,'status':'complete' if report['passed'] else 'stopped',
                  'scenario':'1 m encoder-balanced forward drive with covariance logging','machine_role':'Real Robot',
                  'bag_directory':'bag','ros_domain_id':95,'report':'drive_report.json'}
        (out/'metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k not in ['controller_samples','commands','odom_samples']},indent=2),flush=True)
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
