#!/usr/bin/env python3
"""Analyze a baseline ROS 2 bag and write CSV plus summary metrics.

Usage:
    source env.sh
    python3 scripts/analyze_bag.py \
        --bag results/baseline_bag \
        --raceline sim_ws/src/my_racing_controller/config/nuerburgring_raceline.csv \
        --output-dir results/baseline_analysis
"""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Bool, Float32


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def detect_storage_id(bag_dir):
    bag_path = Path(bag_dir)
    if any(bag_path.glob('*.mcap')):
        return 'mcap'
    if any(bag_path.glob('*.db3')):
        return 'sqlite3'
    raise ValueError(f'could not detect bag storage format in {bag_dir}')


def read_bag(bag_dir, odom_topic, collision_topic, speed_limit_topic, clearance_topic,
             unknown_clearance_topic, stop_distance_topic, ttc_topic,
             opponent_odom_topic):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=detect_storage_id(bag_dir)),
        rosbag2_py.ConverterOptions(
            input_serialization_format='cdr',
            output_serialization_format='cdr',
        ),
    )
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}

    odom_topic_type = types.get(odom_topic)
    opponent_odom_type = types.get(opponent_odom_topic)
    collision_topic_type = types.get(collision_topic)
    speed_limit_topic_type = types.get(speed_limit_topic)
    clearance_topic_type = types.get(clearance_topic)
    unknown_clearance_topic_type = types.get(unknown_clearance_topic)
    stop_distance_topic_type = types.get(stop_distance_topic)
    ttc_topic_type = types.get(ttc_topic)
    odom_cls = get_message(odom_topic_type) if odom_topic_type else Odometry
    opponent_odom_cls = (
        get_message(opponent_odom_type) if opponent_odom_type else Odometry
    )
    collision_cls = get_message(collision_topic_type) if collision_topic_type else Bool
    speed_limit_cls = get_message(speed_limit_topic_type) if speed_limit_topic_type else Float32
    clearance_cls = get_message(clearance_topic_type) if clearance_topic_type else Float32
    unknown_clearance_cls = (
        get_message(unknown_clearance_topic_type) if unknown_clearance_topic_type else Float32
    )
    stop_distance_cls = (
        get_message(stop_distance_topic_type) if stop_distance_topic_type else Float32
    )
    ttc_cls = get_message(ttc_topic_type) if ttc_topic_type else Float32

    odom_rows = []
    opponent_rows = []
    collisions = []
    safety_limits = []
    clearances = []
    unknown_clearances = []
    stop_distances = []
    ttcs = []

    while reader.has_next():
        topic, data, timestamp_ns = reader.read_next()
        t = timestamp_ns / 1e9
        if topic == odom_topic:
            msg = deserialize_message(data, odom_cls)
            pose = msg.pose.pose
            odom_rows.append(
                (
                    t,
                    pose.position.x,
                    pose.position.y,
                    yaw_from_quaternion(pose.orientation),
                    msg.twist.twist.linear.x,
                )
            )
        elif topic == opponent_odom_topic:
            msg = deserialize_message(data, opponent_odom_cls)
            pose = msg.pose.pose
            opponent_rows.append(
                (
                    t,
                    pose.position.x,
                    pose.position.y,
                    yaw_from_quaternion(pose.orientation),
                    msg.twist.twist.linear.x,
                )
            )
        elif topic == collision_topic:
            msg = deserialize_message(data, collision_cls)
            collisions.append((t, bool(msg.data)))
        elif topic == speed_limit_topic:
            msg = deserialize_message(data, speed_limit_cls)
            safety_limits.append((t, float(msg.data)))
        elif topic == clearance_topic:
            msg = deserialize_message(data, clearance_cls)
            clearances.append((t, float(msg.data)))
        elif topic == unknown_clearance_topic:
            msg = deserialize_message(data, unknown_clearance_cls)
            unknown_clearances.append((t, float(msg.data)))
        elif topic == stop_distance_topic:
            msg = deserialize_message(data, stop_distance_cls)
            stop_distances.append((t, float(msg.data)))
        elif topic == ttc_topic:
            msg = deserialize_message(data, ttc_cls)
            ttcs.append((t, float(msg.data)))

    return (
        odom_rows, opponent_rows, collisions, safety_limits, clearances,
        unknown_clearances, stop_distances, ttcs,
    )


def analyze(odom_rows, opponent_rows, collisions, safety_limits, clearances,
            unknown_clearances, stop_distances, ttcs, raceline_path, output_dir,
            safety_max_speed=4.0):
    if len(odom_rows) < 2:
        raise ValueError('bag does not contain enough odometry samples')

    odom = np.asarray(odom_rows, dtype=float)
    times = odom[:, 0]
    pos = odom[:, 1:3]
    speed = odom[:, 3 + 1]

    raceline = np.loadtxt(raceline_path, delimiter=',', skiprows=1)
    path_xy = raceline[:, :2]
    path_speed = raceline[:, 4]
    diffs = np.diff(path_xy, axis=0)
    seg = np.hypot(diffs[:, 0], diffs[:, 1])
    path_length = float(seg.sum() + np.hypot(*(path_xy[0] - path_xy[-1])))

    tree = cKDTree(path_xy)
    cross_track, nearest_idx = tree.query(pos)
    distance = float(np.sum(np.hypot(np.diff(pos[:, 0]), np.diff(pos[:, 1]))))
    cumulative = np.concatenate(
        ([0.0], np.cumsum(np.hypot(np.diff(pos[:, 0]), np.diff(pos[:, 1]))))
    )

    start = pos[0]
    start_distance = np.hypot(pos[:, 0] - start[0], pos[:, 1] - start[1])
    moving_candidates = np.where(speed > 0.2)[0]
    move_idx = int(moving_candidates[0]) if len(moving_candidates) else 0

    # A lap is detected after the car has clearly travelled around the track
    # and has returned to the start region. This mirrors the controller's
    # own lap gate and is reported as the first returned crossing.
    progress_gate = 0.8 * path_length
    lap_candidates = np.where(
        (cumulative > progress_gate) & (start_distance < 0.5) & (np.arange(len(pos)) > move_idx)
    )[0]
    lap_idx = int(lap_candidates[0]) if len(lap_candidates) else None
    lap_time = float(times[lap_idx] - times[move_idx]) if lap_idx is not None else None
    lap_time_from_bag_start = float(times[lap_idx] - times[0]) if lap_idx is not None else None

    collision_times = [t for t, flag in collisions if flag]
    first_collision = min(collision_times) if collision_times else None

    # The collision channel is sampled by the bridge at the publish rate,
    # so this counts collision samples rather than unique physical events.
    collision_samples = len(collision_times)

    # Ignore the safety node's startup STOP while it waits for the first scan.
    # Only interventions after the car is actually moving are reported.
    move_time = float(times[move_idx])
    limits_after_motion = [(t, v) for t, v in safety_limits if t >= move_time]
    clearances_after_motion = [(t, v) for t, v in clearances if t >= move_time]
    unknown_clearances_after_motion = [
        (t, v) for t, v in unknown_clearances if t >= move_time
    ]
    stop_distances_after_motion = [(t, v) for t, v in stop_distances if t >= move_time]
    ttcs_after_motion = [(t, v) for t, v in ttcs if t >= move_time]

    stop_limits = [(t, v) for t, v in limits_after_motion if v <= 1e-6]
    intervention_limits = [
        (t, v) for t, v in limits_after_motion if v < safety_max_speed - 1e-3
    ]
    safety_limit_sample_count = len(limits_after_motion)
    safety_startup_limit_samples = len(safety_limits) - safety_limit_sample_count
    first_stop_time = min((t for t, _ in stop_limits), default=None)
    last_stop_time = max((t for t, _ in stop_limits), default=None)
    first_intervention_time = min((t for t, _ in intervention_limits), default=None)
    min_clearance = min((v for _, v in clearances_after_motion), default=None)
    min_clearance_time = (
        min(clearances_after_motion, key=lambda item: item[1])[0]
        if clearances_after_motion else None
    )
    finite_ttcs = [(t, v) for t, v in ttcs_after_motion if np.isfinite(v)]
    min_ttc = min((v for _, v in finite_ttcs), default=None)
    min_ttc_time = (
        min(finite_ttcs, key=lambda item: item[1])[0]
        if finite_ttcs else None
    )
    finite_unknown = [
        (t, v) for t, v in unknown_clearances_after_motion if np.isfinite(v)
    ]
    opponent_min_distance = None
    opponent_min_distance_time = None
    opponent_mean_distance = None
    if len(opponent_rows) > 1:
        opponent = np.asarray(opponent_rows, dtype=float)
        opponent_x = np.interp(times, opponent[:, 0], opponent[:, 1])
        opponent_y = np.interp(times, opponent[:, 0], opponent[:, 2])
        distances = np.hypot(pos[:, 0] - opponent_x, pos[:, 1] - opponent_y)
        moving = np.arange(len(times)) >= move_idx
        if np.any(moving):
            moving_distances = distances[moving]
            moving_times = times[moving]
            min_pos = int(np.argmin(moving_distances))
            opponent_min_distance = float(moving_distances[min_pos])
            opponent_min_distance_time = float(moving_times[min_pos] - move_time)
            opponent_mean_distance = float(moving_distances.mean())

    metrics = {
        'odom_samples': int(len(odom)),
        'duration_s': float(times[-1] - times[0]),
        'odom_rate_hz': float((len(odom) - 1) / max(1e-9, times[-1] - times[0])),
        'distance_m': distance,
        'path_length_m': path_length,
        'max_speed_mps': float(speed.max()),
        'mean_speed_mps': float(speed.mean()),
        'final_speed_mps': float(speed[-1]),
        'max_cross_track_m': float(cross_track.max()),
        'mean_cross_track_m': float(cross_track.mean()),
        'p95_cross_track_m': float(np.percentile(cross_track, 95)),
        'max_progress_fraction': float(nearest_idx.max() / (len(path_xy) - 1)),
        'lap_detected': lap_idx is not None,
        'lap_time_wall_s': lap_time,
        'lap_time_from_bag_start_wall_s': lap_time_from_bag_start,
        'collision_samples': collision_samples,
        'collision_seen': collision_samples > 0,
        'first_collision_wall_time': first_collision,
        'raceline_start_speed_mps': float(path_speed[0]),
        'odom_speed_start_mps': float(speed[0]),
        'start_xy': [float(start[0]), float(start[1])],
        'safety_limit_samples': safety_limit_sample_count,
        'safety_startup_limit_samples': safety_startup_limit_samples,
        'safety_stop_samples': len(stop_limits),
        'safety_intervention_samples': len(intervention_limits),
        'safety_intervention_fraction': (
            len(intervention_limits) / safety_limit_sample_count
            if safety_limit_sample_count else None
        ),
        'safety_min_limit_mps': (
            float(min(v for _, v in limits_after_motion))
            if limits_after_motion else None
        ),
        'safety_final_limit_mps': (
            float(limits_after_motion[-1][1]) if limits_after_motion else None
        ),
        'safety_first_stop_time_s': (
            float(first_stop_time - move_time) if first_stop_time is not None else None
        ),
        'safety_last_stop_time_s': (
            float(last_stop_time - move_time) if last_stop_time is not None else None
        ),
        'safety_first_intervention_time_s': (
            float(first_intervention_time - move_time)
            if first_intervention_time is not None else None
        ),
        'safety_min_front_clearance_m': min_clearance,
        'safety_min_front_clearance_time_s': (
            float(min_clearance_time - move_time) if min_clearance_time is not None else None
        ),
        'safety_min_unknown_clearance_m': (
            float(min(v for _, v in finite_unknown)) if finite_unknown else None
        ),
        'opponent_min_distance_m': opponent_min_distance,
        'opponent_min_distance_time_s': opponent_min_distance_time,
        'opponent_mean_distance_m': opponent_mean_distance,
        'safety_min_time_to_collision_s': min_ttc,
        'safety_min_time_to_collision_time_s': (
            float(min_ttc_time - move_time) if min_ttc_time is not None else None
        ),
        'safety_min_stop_distance_m': (
            float(min(v for _, v in stop_distances_after_motion))
            if stop_distances_after_motion else None
        ),
        'safety_max_stop_distance_m': (
            float(max(v for _, v in stop_distances_after_motion))
            if stop_distances_after_motion else None
        ),
    }

    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    with open(output_dir / 'odom.csv', 'w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['time_s', 'x', 'y', 'yaw_rad', 'speed_mps'])
        writer.writerows(odom_rows)

    if opponent_rows:
        with open(output_dir / 'opponent_odom.csv', 'w', newline='') as handle:
            writer = csv.writer(handle)
            writer.writerow(['time_s', 'x', 'y', 'yaw_rad', 'speed_mps'])
            writer.writerows(opponent_rows)

    with open(output_dir / 'metrics.json', 'w') as handle:
        json.dump(metrics, handle, indent=2, sort_keys=True)

    return metrics


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', required=True)
    parser.add_argument('--raceline', required=True)
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--odom-topic', default='/ego_racecar/odom')
    parser.add_argument('--collision-topic', default='/ego_racecar/collision')
    parser.add_argument('--speed-limit-topic', default='/safety/speed_limit')
    parser.add_argument('--clearance-topic', default='/safety/front_clearance')
    parser.add_argument('--unknown-clearance-topic', default='/safety/unknown_clearance')
    parser.add_argument('--stop-distance-topic', default='/safety/stop_distance')
    parser.add_argument('--ttc-topic', default='/safety/time_to_collision')
    parser.add_argument('--opponent-odom-topic', default='/opp_racecar/odom')
    parser.add_argument('--safety-max-speed', type=float, default=4.0)
    args = parser.parse_args()

    (odom_rows, opponent_rows, collisions, safety_limits, clearances,
     unknown_clearances, stop_distances, ttcs) = read_bag(
        args.bag, args.odom_topic, args.collision_topic,
        args.speed_limit_topic, args.clearance_topic,
        args.unknown_clearance_topic, args.stop_distance_topic, args.ttc_topic,
        args.opponent_odom_topic,
    )
    metrics = analyze(
        odom_rows, opponent_rows, collisions, safety_limits, clearances,
        unknown_clearances, stop_distances, ttcs,
        args.raceline, args.output_dir, args.safety_max_speed,
    )
    print(json.dumps(metrics, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
