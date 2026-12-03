"""Own a ROS context only when the ROS backend is explicitly selected."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import rclpy
from rclpy.context import Context
from rclpy.utilities import remove_ros_args

from .ros_bridge import RosRuntime


class OwnedRosRuntime:
    def __init__(self, store, args=None):
        self.context = Context()
        self.runtime = None
        self._closed = False
        rclpy.init(args=[] if args is None else args, context=self.context)
        try:
            self.runtime = RosRuntime(store, self.context)
        except BaseException:
            self.context.try_shutdown()
            raise

    def start(self):
        self.runtime.start()

    def close(self):
        if self._closed:
            return
        # Keep the context alive until executor and node are actually released.
        self.runtime.close()
        self.context.try_shutdown()
        self._closed = True


def main(argv=None):
    from aiohttp import web

    from linkerbot_hand_gui.assets import package_share
    from linkerbot_hand_gui.server import create_app
    from linkerbot_hand_gui.store import StateStore

    raw = sys.argv if argv is None else ["hand_web", *argv]
    options = argparse.ArgumentParser(description="ROS 2 hand Web console")
    options.add_argument("--host", default="127.0.0.1")
    options.add_argument("--port", type=int, default=7091)
    options.add_argument("--model-dir", type=Path)
    args = options.parse_args(remove_ros_args(raw)[1:])
    if not 1 <= args.port <= 65535:
        options.error("port must be between 1 and 65535")
    store = StateStore()
    runtime = OwnedRosRuntime(store, raw)
    try:
        web.run_app(
            create_app(store, package_share(), runtime, model_dir=args.model_dir),
            host=args.host,
            port=args.port,
        )
    finally:
        runtime.close()


if __name__ == "__main__":
    main()
