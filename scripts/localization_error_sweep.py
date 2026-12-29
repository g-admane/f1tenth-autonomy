#!/usr/bin/env python3
"""Offline pose-error sweep of the map-prior LiDAR safety filter."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
import rosbag2_py
from f110_gym.envs.laser_models import ScanSimulator2D
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import LaserScan

from my_racing_controller.safety_logic import residual_clearance, speed_limit


def stamp_ns(stamp):
    return int(stamp.sec) * 1000000000 + int(stamp.nanosec)


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', required=True)
    parser.add_argument('--map', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--stride', type=int, default=25)
    args = parser.parse_args()

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=args.bag, storage_id='mcap'),
        rosbag2_py.ConverterOptions('cdr', 'cdr'),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    scan_cls = get_message(types['/scan'])
    odom_cls = get_message(types['/ego_racecar/odom'])
    scans = {}
    odoms = {}
    scan_count = 0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/scan':
            scan_count += 1
            if scan_count % args.stride != 0:
                continue
            msg = deserialize_message(data, scan_cls)
            scans[stamp_ns(msg.header.stamp)] = (
                np.asarray(msg.ranges, dtype=float),
                float(msg.angle_min),
                float(msg.angle_increment),
            )
        elif topic == '/ego_racecar/odom':
            msg = deserialize_message(data, odom_cls)
            odoms[stamp_ns(msg.header.stamp)] = msg

    pairs = sorted(set(scans) & set(odoms))
    print(f'paired {len(pairs)} sampled scans')
    simulator = ScanSimulator2D(1080, 4.7)
    simulator.set_map(args.map, '.png')
    results = []
    for lateral in [-0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3]:
        for yaw_error in [-0.1, -0.05, 0.0, 0.05, 0.1]:
            interventions = 0
            stops = 0
            min_unknown = float('inf')
            min_ttc = float('inf')
            min_limit = float('inf')
            for stamp in pairs:
                ranges, angle_min, angle_increment = scans[stamp]
                odom = odoms[stamp]
                pose = odom.pose.pose
                true_yaw = yaw_from_quaternion(pose.orientation)
                error_yaw = true_yaw + yaw_error
                error_x = pose.position.x - math.sin(true_yaw) * lateral
                error_y = pose.position.y + math.cos(true_yaw) * lateral
                scan_pose = np.array([
                    error_x + 0.275 * math.cos(error_yaw),
                    error_y + 0.275 * math.sin(error_yaw),
                    error_yaw,
                ])
                expected = simulator.scan(scan_pose, None, std_dev=0.0)
                unknown = residual_clearance(
                    ranges, expected, angle_min, angle_increment,
                    math.radians(12.0), 0.20, 3,
                )
                speed = float(odom.twist.twist.linear.x)
                limit, _, ttc = speed_limit(
                    unknown, speed, 9.51, 0.05, 0.0, 0.6, 0.6, 0.15, 0.4,
                    0.4, 4.0,
                )
                if np.isfinite(unknown):
                    min_unknown = min(min_unknown, unknown)
                if np.isfinite(ttc):
                    min_ttc = min(min_ttc, ttc)
                min_limit = min(min_limit, limit)
                if limit < 4.0 - 1e-3:
                    interventions += 1
                if limit <= 1e-6:
                    stops += 1
            results.append({
                'lateral_error_m': lateral,
                'yaw_error_rad': yaw_error,
                'frames': len(pairs),
                'intervention_frames': interventions,
                'stop_frames': stops,
                'min_unknown_clearance_m': (
                    float(min_unknown) if np.isfinite(min_unknown) else None
                ),
                'min_ttc_s': float(min_ttc) if np.isfinite(min_ttc) else None,
                'min_speed_limit_mps': float(min_limit),
            })
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with open(output, 'w') as handle:
        json.dump(results, handle, indent=2)
    for row in results:
        print(
            f"lat={row['lateral_error_m']:+.2f} yaw={row['yaw_error_rad']:+.2f} "
            f"interventions={row['intervention_frames']}/{row['frames']} "
            f"stops={row['stop_frames']} min_unknown={row['min_unknown_clearance_m']}"
        )


if __name__ == '__main__':
    main()
