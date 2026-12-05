#!/usr/bin/env python3
"""Minimal ROS service probe, no vehicle topics. Diagnostic only."""
import os
import subprocess
import sys
import rclpy
from rclpy.executors import ExternalShutdownException
from std_srvs.srv import SetBool

rclpy.init()
node=rclpy.create_node('probe_server' if '--server' in sys.argv else 'probe_client')
if '--server' in sys.argv:
    def callback(req,res):
        print('REQUEST_RECEIVED',flush=True)
        res.success=True
        return res
    service=node.create_service(SetBool,'/velocity_dds_probe',callback)
    try: rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException): pass
else:
    process=subprocess.Popen([sys.executable,__file__,'--server'])
    try:
        client=node.create_client(SetBool,'/velocity_dds_probe')
        print('DISCOVERY',client.wait_for_service(timeout_sec=5),flush=True)
        future=client.call_async(SetBool.Request())
        rclpy.spin_until_future_complete(node,future,timeout_sec=5)
        print('RESPONSE',future.result(),flush=True)
        assert future.done()
    finally:
        process.terminate(); process.wait(timeout=5)
node.destroy_node()
if rclpy.ok(): rclpy.shutdown()
