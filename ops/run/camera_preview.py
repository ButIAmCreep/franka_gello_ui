#!/usr/bin/env python3
"""Show the three deployed Orbbec color streams in one OpenCV window."""

from __future__ import annotations

import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


CAMERAS = (
    ("Head", "/cam0/color/image_raw"),
    ("Left wrist", "/cam1/color/image_raw"),
    ("Right wrist", "/cam2/color/image_raw"),
)
TILE_WIDTH = 640
TILE_HEIGHT = 480


class CameraPreview(Node):
    def __init__(self) -> None:
        super().__init__("three_camera_preview")
        self.frames: dict[str, tuple[np.ndarray, float]] = {}
        self.warned: set[str] = set()
        self._subscriptions = [
            self.create_subscription(Image, topic, self._callback(title), 1)
            for title, topic in CAMERAS
        ]

    def _callback(self, title: str):
        def receive(msg: Image) -> None:
            try:
                enc = msg.encoding.lower()
                if enc in ("mjpeg", "jpeg", "jpg"):
                    raw = np.frombuffer(msg.data, dtype=np.uint8)
                    frame = cv2.imdecode(raw, cv2.IMREAD_COLOR)
                    if frame is None:
                        raise ValueError("JPEG frame could not be decoded")
                else:
                    channels_by_encoding = {
                        "bgr8": 3,
                        "rgb8": 3,
                        "bgra8": 4,
                        "rgba8": 4,
                        "mono8": 1,
                        "8uc1": 1,
                    }
                    channels = channels_by_encoding.get(enc)
                    if channels is None:
                        raise ValueError(f"unsupported image encoding {msg.encoding!r}")
                    row = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
                    pixels = row[:, : msg.width * channels]
                    frame = pixels.reshape(msg.height, msg.width, channels)
                    if enc == "rgb8":
                        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                    elif enc == "rgba8":
                        frame = cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR)
                    elif enc == "bgra8":
                        frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
                    elif channels == 1:
                        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
                    else:
                        frame = frame.copy()
                self.frames[title] = (frame, time.monotonic())
            except (ValueError, cv2.error) as exc:
                if title not in self.warned:
                    self.get_logger().warning(f"{title}: {exc}")
                    self.warned.add(title)

        return receive


def tile(title: str, current: tuple[np.ndarray, float] | None) -> np.ndarray:
    canvas = np.zeros((TILE_HEIGHT, TILE_WIDTH, 3), dtype=np.uint8)
    cv2.putText(canvas, title, (18, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.85,
                (255, 255, 255), 2, cv2.LINE_AA)
    if current is None or time.monotonic() - current[1] > 2.0:
        cv2.putText(canvas, "Waiting for camera...", (18, TILE_HEIGHT // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 190, 255), 2, cv2.LINE_AA)
        return canvas
    frame = current[0]
    scale = min(TILE_WIDTH / frame.shape[1], (TILE_HEIGHT - 48) / frame.shape[0])
    width, height = int(frame.shape[1] * scale), int(frame.shape[0] * scale)
    resized = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
    x = (TILE_WIDTH - width) // 2
    y = 44 + (TILE_HEIGHT - 44 - height) // 2
    canvas[y : y + height, x : x + width] = resized
    return canvas


def main() -> int:
    rclpy.init()
    node = CameraPreview()
    cv2.namedWindow("Three camera preview (press q or Esc to quit)", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Three camera preview (press q or Esc to quit)", TILE_WIDTH * 3, TILE_HEIGHT)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            panes = [tile(title, node.frames.get(title)) for title, _ in CAMERAS]
            cv2.imshow("Three camera preview (press q or Esc to quit)", np.hstack(panes))
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
