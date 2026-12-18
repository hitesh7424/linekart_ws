#!/usr/bin/env python3
"""Periodically persist SLAM Toolbox pose-graph and occupancy grid maps to disk."""

from __future__ import annotations

import os
import signal
from pathlib import Path

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from slam_toolbox.srv import SaveMap, SerializePoseGraph
from std_msgs.msg import String


class SlamMapSync(Node):
    """Watches `/map` updates and saves `.posegraph/.data/.yaml/.pgm` to `save_map_base`."""

    def __init__(self) -> None:
        super().__init__('slam_map_sync')
        self.declare_parameter('save_map_base', '')
        self.declare_parameter('share_maps_dir', '')
        self.declare_parameter('save_interval_sec', 10.0)

        save_base = self.get_parameter('save_map_base').get_parameter_value().string_value.strip()
        if not save_base:
            raise ValueError('Parameter "save_map_base" must be a non-empty path without extension')

        self._save_base = Path(save_base)
        self._save_base.parent.mkdir(parents=True, exist_ok=True)
        share_dir = self.get_parameter('share_maps_dir').get_parameter_value().string_value.strip()
        self._share_maps_dir = Path(share_dir) if share_dir else None
        interval = max(2.0, self.get_parameter('save_interval_sec').get_parameter_value().double_value)

        self._dirty = False
        self._saving = False
        self._last_stamp = None

        self._serialize_cli = self.create_client(SerializePoseGraph, 'slam_toolbox/serialize_map')
        self._save_map_cli = self.create_client(SaveMap, 'slam_toolbox/save_map')
        self.create_subscription(OccupancyGrid, 'map', self._on_map, 1)
        self.create_timer(interval, self._on_timer)

        self.get_logger().info(f'SlamMapSync active; saving updated maps to "{self._save_base}".')

    def _on_map(self, msg: OccupancyGrid) -> None:
        stamp = (msg.info.map_load_time.sec, msg.info.map_load_time.nanosec, msg.info.width, msg.info.height)
        if stamp != self._last_stamp:
            self._last_stamp = stamp
            self._dirty = True

    def _on_timer(self) -> None:
        if not self._dirty or self._saving:
            return
        if not self._serialize_cli.service_is_ready() or not self._save_map_cli.service_is_ready():
            return
        self._start_save()

    def _start_save(self) -> None:
        self._saving = True
        self._dirty = False

        ser_req = SerializePoseGraph.Request()
        ser_req.filename = str(self._save_base)
        ser_fut = self._serialize_cli.call_async(ser_req)
        ser_fut.add_done_callback(self._on_serialize_done)

    def _on_serialize_done(self, future) -> None:
        try:
            res = future.result()
            if res.result != 0:
                self.get_logger().warning(f'serialize_map returned code {res.result}')
        except Exception as exc:
            self.get_logger().warning(f'serialize_map failed: {exc}')
            self._saving = False
            return

        save_req = SaveMap.Request()
        save_req.name = String(data=str(self._save_base))
        save_fut = self._save_map_cli.call_async(save_req)
        save_fut.add_done_callback(self._on_save_map_done)

    def _on_save_map_done(self, future) -> None:
        try:
            res = future.result()
            if res.result != 0:
                self.get_logger().warning(f'save_map returned code {res.result}')
            else:
                self._sync_share_symlinks()
                self.get_logger().info(f'Updated saved map at "{self._save_base}".')
        except Exception as exc:
            self.get_logger().warning(f'save_map failed: {exc}')
        finally:
            self._saving = False

    def _sync_share_symlinks(self) -> None:
        if not self._share_maps_dir or self._share_maps_dir.resolve() == self._save_base.parent.resolve():
            return
        self._share_maps_dir.mkdir(parents=True, exist_ok=True)
        for ext in ('.posegraph', '.data', '.yaml', '.pgm'):
            src = Path(f'{self._save_base}{ext}')
            dst = self._share_maps_dir / src.name
            if src.exists() and not dst.exists():
                try:
                    os.symlink(src, dst)
                except OSError:
                    pass


def main() -> None:
    rclpy.init()
    node = SlamMapSync()
    stop_requested = False

    def _handle_signal(_signum, _frame) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.25)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
