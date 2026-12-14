#!/usr/bin/env python3
"""Offline rosbag analysis for brics mapping diagnosis (Before baseline).

Reads the mapping rosbag and quantifies:
  1. IMU static zero-bias (problem A2)
  2. Rotation-direction consistency: imu z vs odom_raw yaw-rate vs
     odometry/filtered yaw-rate (problem A4 / direction)
  3. EKF follow: during rotation, does /odometry/filtered yaw-rate track the
     IMU (correct) or the wheel odom (wrong for mecanum)?

Usage:
  python3 analyze_bag.py <bag_dir>
"""
import sys
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py


def iter_messages(bag_dir, topics):
    storage = rosbag2_py.StorageOptions(uri=bag_dir, storage_id='sqlite3')
    converter = rosbag2_py.ConverterOptions('', '')
    reader = rosbag2_py.SequentialReader()
    reader.open(storage, converter)
    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while reader.has_next():
        topic, data, t = reader.read_next()
        msg_type = get_message(type_map[topic])
        yield topic, deserialize_message(data, msg_type), t


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    bag = sys.argv[1]

    imu_raw_t, imu_t, odom_t, filt_t = [], [], [], []
    t_imu_raw = t_imu = t_odom = t_filt = []

    for topic, msg, _ in iter_messages(bag, ['/car1_base_driver/imu_raw',
                                             '/imu', '/odom_raw',
                                             '/odometry/filtered']):
        if topic == '/car1_base_driver/imu_raw':
            imu_raw_t.append((msg.angular_velocity.z, msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9))
        elif topic == '/imu':
            imu_t.append((msg.angular_velocity.z, msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9))
        elif topic == '/odom_raw':
            odom_t.append((msg.twist.twist.angular.z, msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9))
        elif topic == '/odometry/filtered':
            filt_t.append((msg.twist.twist.angular.z, msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9))

    imu_z = np.array([x[0] for x in imu_raw_t])
    filt_z = np.array([x[0] for x in filt_t])
    odom_z = np.array([x[0] for x in odom_t])

    print(f'=== Bag: {bag} ===')
    print(f'imu_raw samples: {len(imu_z)}, odom_raw: {len(odom_z)}, filtered: {len(filt_z)}')

    # ---- 1. IMU static zero-bias: use periods where odom_raw twist ~ 0 ----
    n = min(len(imu_z), len(odom_z))
    imu_z, odom_z, filt_z = imu_z[:n], odom_z[:n], filt_z[:n]
    moving = np.abs(odom_z) > 0.02
    static = ~moving
    if static.sum() > 30:
        bias = imu_z[static].mean()
        print(f'\n[IMU static zero-bias] ({static.sum()} static samples)')
        print(f'  mean gyro_z while static: {bias:+.4f} rad/s')
        print('  JUDGE: |bias| < 0.01 rad/s -> OK')
        print('         |bias| >= 0.01 rad/s -> zero-bias residual (problem A2)')
    else:
        print('\n[IMU static zero-bias] not enough static samples')

    # ---- 2+3. Time-align by filtered stamps, then check rotation segments ----
    t_filt = np.array([x[1] for x in filt_t]) if filt_t else None
    if t_filt is not None and len(t_filt) > 30:
        # Build (time, value) for imu and odom, interpolate onto filtered times
        t_imu = np.array([x[1] for x in imu_raw_t]); v_imu = np.array([x[0] for x in imu_raw_t])
        t_odom = np.array([x[1] for x in odom_t]); v_odom = np.array([x[0] for x in odom_t])
        lo, hi = max(t_imu.min(), t_odom.min()), min(t_imu.max(), t_odom.max())
        mask = (t_filt >= lo) & (t_filt <= hi)
        if mask.sum() > 30:
            tf = t_filt[mask]
            imu_i = np.interp(tf, t_imu, v_imu)
            odom_i = np.interp(tf, t_odom, v_odom)
            filt_i = filt_z[mask]

            # Strong rotation segments only: |filtered yaw-rate| > 0.1 rad/s
            strong = np.abs(filt_i) > 0.1
            if strong.sum() > 30:
                imu_s = np.sign(imu_i[strong]); odom_s = np.sign(odom_i[strong]); filt_s = np.sign(filt_i[strong])
                agree_imu_odom = (imu_s == odom_s).mean() * 100
                agree_imu_filt = (imu_s == filt_s).mean() * 100
                agree_odom_filt = (odom_s == filt_s).mean() * 100
                print(f'\n[Rotation-direction consistency] ({strong.sum()} strong-rotation samples, |yaw|>0.1)')
                print(f'  imu vs odom_raw agree: {agree_imu_odom:.0f}%')
                print(f'  imu vs filtered agree: {agree_imu_filt:.0f}%')
                print(f'  odom_raw vs filtered agree: {agree_odom_filt:.0f}%')
                print('  JUDGE: all >=95% -> direction consistent (A4 OK)')
                print('         <95% -> direction mismatch (problem A4 / installation)')
            else:
                print('\n[Rotation-direction] not enough strong rotation in bag (<30 samples)')
                print('  -> do live closed-loop check (task 3) with cmd_vel rotation')

            # EKF follow during strong rotation
            print(f'\n[EKF rotation follow] (mean |yaw-rate| during strong rotation)')
            print(f'  imu_raw:  {np.abs(imu_i[strong]).mean():.3f} rad/s')
            print(f'  filtered: {np.abs(filt_i[strong]).mean():.3f} rad/s')
            print(f'  odom_raw: {np.abs(odom_i[strong]).mean():.3f} rad/s')
            print('  JUDGE: filtered close to imu_raw -> EKF uses IMU yaw (correct for mecanum)')
            print('         filtered close to odom_raw -> EKF trusts wheel yaw (problem A3)')
        else:
            print('\n[Rotation-direction] filtered samples outside imu/odom time range')
    else:
        print('\n[Rotation-direction] no filtered data')


if __name__ == '__main__':
    main()
