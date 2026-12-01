#!/usr/bin/env python3
"""Compare recorded stationary EKF covariance with fixed/dynamic process noise."""
import argparse
import json
import math
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import yaml


def read_bag(directory):
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory/'bag'),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
    rows=[];nonzero=[];encoder=[];counts={}
    while reader.has_next():
        topic,raw,stamp=reader.read_next();counts[topic]=counts.get(topic,0)+1
        if topic=='/odom':
            m=deserialize_message(raw,Odometry)
            rows.append([m.header.stamp.sec+m.header.stamp.nanosec/1e9,m.pose.pose.position.x,m.pose.pose.position.y,
                         m.twist.twist.linear.x,m.twist.twist.angular.z,m.pose.covariance[0],m.pose.covariance[7],m.pose.covariance[35]])
        elif topic=='/serial_tx':
            message=deserialize_message(raw,String).data
            if message.startswith('$spd:'):
                values=message.split(':',1)[1].split('#',1)[0].split(',')
                if any(float(v)!=0 for v in values):nonzero.append(message)
        elif topic=='/serial_rx':
            message=deserialize_message(raw,String).data
            if message.startswith('$MAll:'):
                encoder.append([float(v) for v in message.split(':',1)[1].split('#',1)[0].split(',')[:2]])
    data=np.array(rows)
    assert len(rows)>1000 and np.isfinite(data).all()
    times=data[:,0]-data[0,0];late=times>=5
    metrics={'duration_s':float(times[-1]),'odom_messages':len(rows),'topic_counts':counts,
             'max_position_distance_from_origin_m':float(np.max(np.linalg.norm(data[:,1:3],axis=1))),
             'max_abs_linear_speed_m_s':float(np.max(np.abs(data[:,3]))),
             'max_abs_yaw_rate_rad_s':float(np.max(np.abs(data[:,4]))),
             'nonzero_serial_motor_commands':nonzero,'encoder_samples':len(encoder),
             'first_encoder_counts':encoder[0] if encoder else None,
             'last_encoder_counts':encoder[-1] if encoder else None,
             'all_encoder_counts_unchanged':bool(encoder) and bool(np.all(np.array(encoder)==encoder[0]))}
    for index,name in [(5,'x'),(6,'y'),(7,'yaw')]:
        metrics['variance_'+name]={'start':float(data[0,index]),'end':float(data[-1,index]),
                                   'slope_per_second_after_5s':float(np.polyfit(times[late],data[late,index],1)[0]),
                                   'final_standard_uncertainty':float(np.sqrt(data[-1,index]))}
    metrics['stationary_and_zero_command_checks_passed']=(metrics['max_position_distance_from_origin_m']<.01
                                                          and metrics['max_abs_linear_speed_m_s']<.01
                                                          and metrics['max_abs_yaw_rate_rad_s']<.02
                                                          and not nonzero and metrics['all_encoder_counts_unchanged'])
    return times,data,metrics


def main():
    parser=argparse.ArgumentParser();parser.add_argument('directory',type=Path);args=parser.parse_args()
    manifest=json.loads((args.directory/'manifest.json').read_text())
    assert len(manifest['runs'])==2 and all(r['passed'] for r in manifest['runs'])
    configs=[];measurements=[]
    for entry in manifest['runs']:
        run=Path(entry['directory'])
        config=yaml.safe_load((run/'calibration/ekf_wheel_only.yaml').read_text())
        mode=config['ekf_filter_node']['ros__parameters'].pop('dynamic_process_noise_covariance')
        assert mode==entry['dynamic_process_noise_covariance']
        configs.append(config)
        times,data,metrics=read_bag(run)
        measurements.append((mode,times,data,metrics))
    assert configs[0]==configs[1], 'A/B configurations differ beyond the tested option'
    a,b=measurements[0][3],measurements[1][3]
    result={'recordings':[dict(dynamic_process_noise_covariance=m[0],directory=entry['directory'],**m[3])
                          for m,entry in zip(measurements,manifest['runs'])],
            'only_ekf_parameter_changed':'dynamic_process_noise_covariance',
            'gyro_fusion_enabled':False,'production_config_changed':False,
            'both_stationary_checks_passed':all(m[3]['stationary_and_zero_command_checks_passed'] for m in measurements),
            'position_variance_reduction_percent':100*(1-b['variance_x']['end']/a['variance_x']['end']),
            'yaw_variance_reduction_percent':100*(1-b['variance_yaw']['end']/a['variance_yaw']['end']),
            'limitation':'Stationary uncertainty-growth assessment only; not a motion-accuracy or slip validation.'}
    (args.directory/'comparison.json').write_text(json.dumps(result,indent=2)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,2,figsize=(11,4.5))
    for mode,t,data,metrics in measurements:
        label='Dynamic process noise' if mode else 'Fixed process noise'
        for ax,column in zip(axes,[5,7]):ax.plot(t,data[:,column],label=label,linewidth=2)
    for ax,title,ylabel in zip(axes,['X position variance (Y is equal)','Yaw variance'],['Variance (m²)','Variance (rad²)']):
        ax.set(title=title,xlabel='Seconds since first odometry message',ylabel=ylabel)
        ax.set_yscale('log');ax.grid(True,alpha=.3);ax.legend()
    fig.suptitle('Real stationary robot: two-minute EKF A/B test',fontsize=14)
    fig.tight_layout();fig.savefig(args.directory/'covariance_comparison.png',dpi=180);plt.close(fig)
    print(json.dumps(result,indent=2))
    assert result['both_stationary_checks_passed']


if __name__=='__main__':main()
