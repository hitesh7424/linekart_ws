#!/usr/bin/env python3
"""Periodically persist SLAM Toolbox pose-graph and occupancy grid maps atomically."""

from __future__ import annotations

import os
import signal
import zlib
from pathlib import Path

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from slam_toolbox.srv import SaveMap, SerializePoseGraph
from std_msgs.msg import String
import yaml


class SlamMapSync(Node):
    """Watches `/map` updates and atomically saves `.posegraph/.data/.yaml/.pgm`."""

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
        self._tmp_base = self._save_base.parent / f'.tmp_{self._save_base.name}'
        share_dir = self.get_parameter('share_maps_dir').get_parameter_value().string_value.strip()
        self._share_maps_dir = Path(share_dir) if share_dir else None
        interval = max(2.0, self.get_parameter('save_interval_sec').get_parameter_value().double_value)

        self._dirty = False
        self._saving = False
        self._last_stamp = None
        self._control_mode = 'UNKNOWN'

        self._serialize_cli = self.create_client(SerializePoseGraph, 'slam_toolbox/serialize_map')
        self._save_map_cli = self.create_client(SaveMap, 'slam_toolbox/save_map')
        self.create_subscription(OccupancyGrid, 'map', self._on_map, 1)
        self.create_subscription(String, 'control/mode', self._on_mode, 10)

        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(interval, self._on_timer, clock=self._steady_clock)

        self.get_logger().info(f'SlamMapSync active; saving updated maps to "{self._save_base}".')

    def _on_map(self, msg: OccupancyGrid) -> None:
        sig = (
            msg.info.width,
            msg.info.height,
            round(msg.info.origin.position.x, 4),
            round(msg.info.origin.position.y, 4),
            zlib.crc32(bytes(x & 0xFF for x in msg.data)),
        )
        if sig != self._last_stamp:
            self._last_stamp = sig
            self._dirty = True

    def _on_mode(self, msg: String) -> None:
        self._control_mode = msg.data

    def _on_timer(self) -> None:
        if not self._dirty or self._saving or self._control_mode == 'AUTONOMOUS':
            return
        if not self._serialize_cli.service_is_ready() or not self._save_map_cli.service_is_ready():
            return
        self._start_save()

    def _cleanup_tmp(self) -> None:
        for ext in ('.posegraph', '.data', '.yaml', '.pgm'):
            p = Path(f'{self._tmp_base}{ext}')
            if p.exists():
                try:
                    p.unlink()
                except OSError:
                    pass

    def _start_save(self) -> None:
        self._saving = True
        self._dirty = False
        self._cleanup_tmp()

        ser_req = SerializePoseGraph.Request()
        ser_req.filename = str(self._tmp_base)
        ser_fut = self._serialize_cli.call_async(ser_req)
        ser_fut.add_done_callback(self._on_serialize_done)

    def _on_serialize_done(self, future) -> None:
        try:
            res = future.result()
            if res.result != 0:
                self.get_logger().warning(f'serialize_map returned code {res.result}; aborting save')
                self._cleanup_tmp()
                self._saving = False
                return
        except Exception as exc:
            self.get_logger().warning(f'serialize_map failed: {exc}')
            self._cleanup_tmp()
            self._saving = False
            return

        save_req = SaveMap.Request()
        save_req.name = String(data=str(self._tmp_base))
        save_fut = self._save_map_cli.call_async(save_req)
        save_fut.add_done_callback(self._on_save_map_done)

    def _validate_and_commit(self) -> bool:
        exts = ('.posegraph', '.data', '.yaml', '.pgm')
        for ext in exts:
            p = Path(f'{self._tmp_base}{ext}')
            if not p.is_file() or p.stat().st_size == 0:
                self.get_logger().warning(f'Validation failed: missing or empty staged file {p}')
                return False

        tmp_yaml = Path(f'{self._tmp_base}.yaml')
        try:
            meta = yaml.safe_load(tmp_yaml.read_text(encoding='utf-8'))
            if not isinstance(meta, dict) or 'resolution' not in meta or 'origin' not in meta:
                self.get_logger().warning('Validation failed: invalid YAML map metadata')
                return False
            meta['image'] = f'{self._save_base.name}.pgm'
            tmp_yaml.write_text(yaml.safe_dump(meta, sort_keys=False), encoding='utf-8')
        except Exception as exc:
            self.get_logger().warning(f'Validation failed for map YAML: {exc}')
            return False

        tmp_pgm = Path(f'{self._tmp_base}.pgm')
        with tmp_pgm.open('rb') as fh:
            if fh.read(2) not in (b'P5', b'P2'):
                self.get_logger().warning('Validation failed: invalid PGM header')
                return False

        for ext in exts:
            os.replace(f'{self._tmp_base}{ext}', f'{self._save_base}{ext}')
        return True

    def _on_save_map_done(self, future) -> None:
        try:
            res = future.result()
            if res.result != 0:
                self.get_logger().warning(f'save_map returned code {res.result}; keeping previous map')
                self._cleanup_tmp()
                return
            if self._validate_and_commit():
                self._sync_share_symlinks()
                self.get_logger().info(f'Atomically updated saved map at "{self._save_base}".')
            else:
                self._cleanup_tmp()
        except Exception as exc:
            self.get_logger().warning(f'save_map failed: {exc}')
            self._cleanup_tmp()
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
        node._cleanup_tmp()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
