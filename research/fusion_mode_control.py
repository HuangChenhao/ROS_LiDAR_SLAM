#!/usr/bin/env python3
"""Start or stop a SLAM session without issuing any vehicle motion command."""

import argparse
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=('start', 'stop'))
    args = parser.parse_args()

    rclpy.init()
    node = Node('fusion_mode_control')
    service = ('/slam_supervisor/start_rgbd_fusion'
               if args.action == 'start'
               else '/slam_supervisor/stop_mapping')
    client = node.create_client(Trigger, service)
    if not client.wait_for_service(timeout_sec=8.0):
        raise RuntimeError('{} is unavailable'.format(service))
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    if not future.done():
        raise RuntimeError('{} timed out'.format(service))
    result = future.result()
    print('{}: {}'.format('ok' if result.success else 'failed', result.message))
    if not result.success:
        raise SystemExit(1)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
