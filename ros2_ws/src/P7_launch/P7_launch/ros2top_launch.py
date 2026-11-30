"""Registers prebuilt nodes (octomap_server, rviz2, ...) with ros2top from the launch file.

The stack's own nodes register themselves in code. Binaries from /opt/ros cannot, and on
rmw_zenoh ros2top cannot discover them from the ROS graph (Zenoh ids carry no PID). This writes
the same registry entry ros2top.register_node() would, for the PID the launch system started,
and removes it when the process exits. There is no heartbeat: ros2top keeps the entry while
the PID is alive; additional_info['registered_by'] = 'launch' marks it for the GUI.
"""

import time

from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnProcessStart

try:  # optional: ros2top node monitor (pip package)
    import psutil
    from ros2top import node_registry
except ImportError:
    node_registry = None


def register_process(node_action, node_name, description=''):
    """Event handlers that register node_action's process as node_name ([] without ros2top)."""
    if node_registry is None:
        return []
    if not node_name.startswith('/'):
        node_name = '/' + node_name

    def on_start(event, _context):
        try:
            process = psutil.Process(event.pid)
            now = time.time()
            node_registry._write_node_registration({
                'node_name': node_name,
                'pid': event.pid,
                'ppid': process.ppid(),
                'process_name': process.name(),
                'cmdline': process.cmdline(),
                'registration_time': now,
                'last_seen': now,
                'additional_info': {'registered_by': 'launch', 'description': description},
            })
        except psutil.Error:
            pass  # exited already

    def on_exit(event, _context):
        node_registry._remove_node_registration_by_pid(event.pid)

    return [
        RegisterEventHandler(OnProcessStart(target_action=node_action, on_start=on_start)),
        RegisterEventHandler(OnProcessExit(target_action=node_action, on_exit=on_exit)),
    ]
