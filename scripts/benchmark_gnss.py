#!/usr/bin/env python3
"""Measure a bounded GNSS window on a sourced Jazzy/DockLink installation."""

import argparse
import json
import math
import os
from pathlib import Path
from statistics import median
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from docklink_interfaces.msg import LinkGps
from rclpy.serialization import serialize_message


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def distribution(values):
    if not values:
        return None
    ordered = sorted(values)

    def percentile(p):
        return round(ordered[math.ceil(len(ordered) * p) - 1], 3)

    return {'n': len(ordered), 'p50': percentile(0.5), 'p95': percentile(0.95),
            'p99': percentile(0.99), 'max': percentile(1)}


def process_counters(pid):
    proc = Path('/proc') / str(pid)
    stat = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
    rss = next(line.split()[1] for line in (proc / 'status').read_text().splitlines()
               if line.startswith('VmRSS:'))
    return int(stat[11]) + int(stat[12]), int(rss)


def bytes_for_iface(interface):
    if not interface:
        return None
    base = Path('/sys/class/net') / interface / 'statistics'
    return tuple(int((base / field).read_text()) for field in ('rx_bytes', 'tx_bytes'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/target/gnss')
    parser.add_argument('--seconds', type=float, default=60.0)
    parser.add_argument('--warmup', type=float, default=5.0)
    parser.add_argument('--expected-hz', type=float, default=10.0)
    parser.add_argument('--pid', type=int, action='append', default=[])
    parser.add_argument('--interface')
    args = parser.parse_args()
    if not (0 < args.seconds <= 3600 and 0 <= args.warmup <= 120 and args.expected_hz > 0):
        parser.error('invalid duration, warmup or expected rate')

    samples = []
    source = set()
    rclpy.init()
    node = rclpy.create_node('docklink_gnss_benchmark')

    def receive(msg):
        elapsed_times = (seconds(msg.stamp), seconds(msg.receive_stamp),
                         seconds(msg.dock_publish_stamp), seconds(msg.uav_receive_stamp))
        samples.append((time.monotonic(), elapsed_times, msg.timestamp_valid,
                        msg.measurement_age_valid, msg.measurement_fresh,
                        (msg.source, msg.stamp.sec, msg.stamp.nanosec),
                        len(serialize_message(msg))))
        source.add(msg.source)

    sub = node.create_subscription(LinkGps, args.topic, receive, qos_profile_sensor_data)
    try:
        start = time.monotonic() + args.warmup
        while time.monotonic() < start:
            rclpy.spin_once(node, timeout_sec=min(0.05, max(0.0, start - time.monotonic())))
        samples.clear()
        source.clear()
        cpu_start = {pid: process_counters(pid) for pid in args.pid}
        rss_max = {pid: cpu_start[pid][1] for pid in args.pid}
        link_start = bytes_for_iface(args.interface)
        start = time.monotonic()
        end = start + args.seconds
        next_process_sample = start + 1.0
        while time.monotonic() < end:
            remaining = end - time.monotonic()
            rclpy.spin_once(node, timeout_sec=min(0.05, max(0.0, remaining)))
            if time.monotonic() >= next_process_sample:
                for pid in args.pid:
                    rss_max[pid] = max(rss_max[pid], process_counters(pid)[1])
                next_process_sample += 1.0
        link_end = bytes_for_iface(args.interface)
        elapsed = time.monotonic() - start
        processes = {}
        for pid in args.pid:
            ticks, rss = process_counters(pid)
            processes[pid] = {'cpu_percent_of_one_core': round(
                100 * (ticks - cpu_start[pid][0]) / os.sysconf('SC_CLK_TCK') / elapsed, 2),
                'max_sampled_rss_kib': max(rss, rss_max[pid])}
    finally:
        node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.try_shutdown()

    arrivals = [row[0] for row in samples]
    gaps = [(new - old) * 1000 for old, new in zip(arrivals, arrivals[1:])]
    distinct_stamps = [row[5] for row in samples if row[2]]
    duplicates = len(distinct_stamps) - len(set(distinct_stamps))
    timestamps_measured = [t for _, t, _, valid, _, _, _ in samples if valid]

    def times_ms(rows, start_index, end_index):
        return distribution([(t[end_index] - t[start_index]) * 1000 for t in rows
                             if t[start_index] > 0 and t[end_index] > 0])

    stage_times = [row[1] for row in samples]
    expected = round(args.expected_hz * elapsed)
    median_gap = median(gaps) if gaps else 0.0
    report = {
        'sources': sorted(source), 'measurement_s': round(elapsed, 3),
        'packets': len(samples), 'observed_hz': round(len(samples) / elapsed, 3),
        'expected_packets': expected, 'duplicate_valid_epochs': duplicates,
        'estimated_missing_vs_target': max(0, expected - len(samples) + duplicates),
        'serialized_payload_bytes_per_s': round(sum(row[6] for row in samples) / elapsed, 2),
        'inter_arrival_ms': distribution(gaps),
        'inter_arrival_abs_jitter_ms': distribution([abs(gap - median_gap) for gap in gaps])
        if gaps else None,
        'measurement_to_adapter_ingress_ms': times_ms(timestamps_measured, 0, 1),
        'adapter_ingress_to_dock_publish_ms': times_ms(stage_times, 1, 2),
        'dock_publish_to_uav_receive_ms': times_ms(timestamps_measured, 2, 3),
        'measurement_to_uav_receive_ms': times_ms(timestamps_measured, 0, 3),
        'fresh_packets': sum(row[4] for row in samples),
        'processes': processes,
        'interface_rx_tx_bytes_per_s': [round((new - old) / elapsed, 2)
                                        for old, new in zip(link_start, link_end)]
        if link_start is not None else None,
    }
    print(json.dumps(report, indent=2))
    return 0 if samples else 1


if __name__ == '__main__':
    raise SystemExit(main())
