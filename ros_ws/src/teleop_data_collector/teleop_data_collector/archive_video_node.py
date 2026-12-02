"""Per-recording ROS camera encoder for Foxglove CompressedVideo.

The node starts idle. A caller must first start the MCAP subscriptions, call
``~/start`` to reset encoders at an IDR, and call ``~/stop`` to flush delayed
packets before closing the bag. Camera colour metadata must be configured.
"""
from __future__ import annotations

import argparse
from array import array
import json
from pathlib import Path
from threading import Lock

import av
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from foxglove_msgs.msg import CompressedVideo
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from .archive_h264 import ArchiveH264Encoder


def rgb_to_yuv420p(rgb, *, matrix: str, color_range: str):
    """Convert full-range RGB8 to declared YCbCr matrix and 8-bit range."""
    coefficients = {'bt709': (0.2126, 0.0722),
                    'smpte240m': (0.2122, 0.0865),
                    'smpte170m': (0.299, 0.114),
                    'bt470bg': (0.299, 0.114),
                    'bt2020nc': (0.2627, 0.0593)}
    if matrix not in coefficients or color_range not in ('full', 'limited'):
        raise ValueError('RGB conversion requires an explicit supported matrix and range')
    if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
        raise ValueError('expected RGB8 image')
    height, width, _ = rgb.shape
    if height % 2 or width % 2:
        raise ValueError('YUV420P requires even width and height')
    kr, kb = coefficients[matrix]
    rgb_float = rgb.astype(np.float32) / 255.0
    red, green, blue = (rgb_float[:, :, i] for i in range(3))
    luminance = kr * red + (1.0 - kr - kb) * green + kb * blue
    cb = (blue - luminance) / (2.0 * (1.0 - kb))
    cr = (red - luminance) / (2.0 * (1.0 - kr))
    # Average the full-resolution chroma within each 2x2 output sample.
    cb = cb.reshape(height // 2, 2, width // 2, 2).mean(axis=(1, 3))
    cr = cr.reshape(height // 2, 2, width // 2, 2).mean(axis=(1, 3))
    if color_range == 'limited':
        channels = (np.rint(16 + 219 * luminance), np.rint(128 + 224 * cb),
                    np.rint(128 + 224 * cr))
    else:
        channels = (np.rint(255 * luminance), np.rint(128 + 255 * cb),
                    np.rint(128 + 255 * cr))
    frame = av.VideoFrame(width, height, 'yuv420p')
    for plane, values in zip(frame.planes, channels):
        image = np.clip(values, 0, 255).astype(np.uint8)
        padded = np.zeros((plane.height, plane.line_size), dtype=np.uint8)
        padded[:, :image.shape[1]] = image
        plane.update(padded.tobytes())
    return frame


def validate_camera_profiles(camera_profiles):
    """Validate profiles and open each encoder without subscribing to hardware."""
    if not isinstance(camera_profiles, dict) or set(camera_profiles) != {'head', 'wrist_left', 'wrist_right'}:
        raise ValueError('camera profile must define head, wrist_left and wrist_right')
    source_topics, output_topics = set(), set()
    for role, profile in camera_profiles.items():
        if not isinstance(profile, dict):
            raise ValueError(f'{role}: profile must be a mapping')
        for field in ('source_topic', 'output_topic', 'width', 'height', 'fps',
                      'color_range', 'matrix', 'primaries', 'transfer', 'color_source'):
            if field not in profile or profile[field] in ('', None):
                raise ValueError(f'{role}: missing {field}')
        source, output = profile['source_topic'], profile['output_topic']
        if not isinstance(source, str) or not source.startswith('/'):
            raise ValueError(f'{role}: invalid input topic')
        if not isinstance(output, str) or not output.startswith('/devices/') or not output.endswith('/color/image_h264'):
            raise ValueError(f'{role}: invalid archive output topic')
        if source in source_topics or output in output_topics:
            raise ValueError(f'{role}: source and output topics must be unique')
        source_topics.add(source)
        output_topics.add(output)
        if profile['matrix'] not in ('bt709', 'smpte170m', 'bt470bg'):
            raise ValueError(f'{role}: unsupported RGB conversion matrix')
        encoder = ArchiveH264Encoder(
            width=profile['width'], height=profile['height'], fps=profile['fps'], role=role,
            color_range=profile['color_range'], matrix=profile['matrix'],
            primaries=profile['primaries'], transfer=profile['transfer'],
            color_source=profile['color_source'])
        encoder.finish()


def validate_camera_deployment(profiles, deployment, config_dir: Path):
    """Ensure archive profiles match the camera bringup configuration."""
    cameras = deployment.get('camera_bringup', {})
    roles = {'head': 'head', 'left_wrist': 'wrist_left', 'right_wrist': 'wrist_right'}
    seen = set()
    for camera in ('cam0', 'cam1', 'cam2'):
        entry = cameras.get(camera, {})
        role = roles.get(entry.get('semantic'))
        if role is None or role in seen:
            raise ValueError(f'{camera}: unknown or duplicated camera semantic')
        seen.add(role)
        config_file = entry.get('config_file')
        if not isinstance(config_file, str) or Path(config_file).name != config_file:
            raise ValueError(f'{camera}: invalid camera config filename')
        params = yaml.safe_load((config_dir / config_file).read_text(encoding='utf-8'))
        if not isinstance(params, dict) or params.get('enable_color') is not True:
            raise ValueError(f'{camera}: colour stream is not enabled')
        profile = profiles[role]
        if profile['source_topic'] != f'/{camera}/color/image_raw':
            raise ValueError(f'{camera}: archive source topic does not match camera')
        for profile_key, param_key in (('width', 'color_width'), ('height', 'color_height'), ('fps', 'color_fps')):
            if profile[profile_key] != params.get(param_key):
                raise ValueError(f'{camera}: {profile_key} does not match camera configuration')
    if seen != set(profiles):
        raise ValueError('camera deployment does not cover all archive roles')


class ArchiveVideoNode(Node):
    def __init__(self, camera_profiles):
        super().__init__('local_dual_archive_video')
        if set(camera_profiles) != {'head', 'wrist_left', 'wrist_right'}:
            raise ValueError('camera profile must define head, wrist_left and wrist_right')
        self.profiles = camera_profiles
        self.bridge = CvBridge()
        self.encoders = {}
        self.failure = None
        self.publishers_by_role = {}
        self.source_metadata = {}
        self._archive_subscriptions = []
        # Keep each camera's encoder ordered while allowing the three costly
        # conversion/encoding callbacks to run in parallel.
        self._callback_groups = {
            role: MutuallyExclusiveCallbackGroup() for role in camera_profiles
        }
        self._encoder_locks = {role: Lock() for role in camera_profiles}
        for role, profile in camera_profiles.items():
            for field in ('source_topic', 'output_topic', 'width', 'height', 'fps',
                          'color_range', 'matrix', 'primaries', 'transfer', 'color_source'):
                if field not in profile or profile[field] in ('', None):
                    raise ValueError(f'{role}: missing {field}')
            output = str(profile['output_topic'])
            if not output.startswith('/devices/') or not output.endswith('/color/image_h264'):
                raise ValueError(f'{role}: invalid archive output topic')
            publisher = self.create_publisher(CompressedVideo, output, 10)
            self.publishers_by_role[role] = publisher
            self._archive_subscriptions.append(self.create_subscription(
                Image, str(profile['source_topic']),
                lambda message, name=role: self._on_image(name, message), qos_profile_sensor_data,
                callback_group=self._callback_groups[role]))
        self.start_service = self.create_service(Trigger, '~/start', self._start)
        self.stop_service = self.create_service(Trigger, '~/stop', self._stop)

    def _start(self, request, response):
        if self.encoders:
            response.success, response.message = False, 'video encoders already active'
            return response
        if any(publisher.get_subscription_count() == 0 for publisher in self.publishers_by_role.values()):
            response.success, response.message = False, 'MCAP video subscriptions not connected'
            return response
        try:
            encoders = {}
            for role, profile in self.profiles.items():
                encoders[role] = ArchiveH264Encoder(
                    width=profile['width'], height=profile['height'], fps=profile['fps'], role=role,
                    color_range=profile['color_range'], matrix=profile['matrix'],
                    primaries=profile['primaries'], transfer=profile['transfer'],
                    color_source=profile['color_source'])
            self.encoders, self.failure = encoders, None
            self.source_metadata = {}
            response.success, response.message = True, 'video encoders started at new GOP'
        except Exception as exc:
            self.encoders = {}
            response.success, response.message = False, str(exc)
        return response

    def _publish(self, role, frames):
        for frame in frames:
            message = CompressedVideo()
            message.timestamp.sec = frame.capture_timestamp_ns // 1_000_000_000
            message.timestamp.nanosec = frame.capture_timestamp_ns % 1_000_000_000
            message.frame_id = frame.frame_id
            message.format = 'h264'
            message.data = array('B', frame.data)
            self.publishers_by_role[role].publish(message)

    def _on_image(self, role, message):
        # _stop acquires every lock before flushing encoders, so no frame can
        # race with encoder.finish() or be published after the bag is closed.
        with self._encoder_locks[role]:
            self._process_image(role, message)

    def _process_image(self, role, message):
        encoder = self.encoders.get(role)
        if encoder is None or self.failure:
            return
        try:
            profile = self.profiles[role]
            descriptor = {
                'width': int(message.width), 'height': int(message.height),
                'encoding': str(message.encoding), 'step': int(message.step),
                'is_bigendian': int(message.is_bigendian),
                'frame_id': str(message.header.frame_id),
            }
            if not descriptor['frame_id']:
                raise ValueError('source image frame_id is empty')
            previous = self.source_metadata.get(role)
            if previous is None:
                self.source_metadata[role] = descriptor
            elif descriptor != previous:
                raise ValueError('source image dimensions, encoding or frame_id changed')
            if (descriptor['width'], descriptor['height']) != (profile['width'], profile['height']):
                raise ValueError('source image dimensions differ from the validated archive profile')
            rgb = self.bridge.imgmsg_to_cv2(message, desired_encoding='rgb8')
            frame = rgb_to_yuv420p(rgb, matrix=profile['matrix'], color_range=profile['color_range'])
            stamp = int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)
            self._publish(role, encoder.push(frame, capture_timestamp_ns=stamp,
                                             frame_id=message.header.frame_id))
        except Exception as exc:
            self.failure = f'{role}: {exc}'
            self.get_logger().error('Archive video stopped: ' + self.failure)
            # Exit the node so the collection supervisor interrupts the episode
            # immediately; silently ignoring later frames would corrupt it.
            raise RuntimeError('archive video encoding failed: ' + self.failure) from exc

    def _stop(self, request, response):
        locks = [self._encoder_locks[role] for role in self.profiles]
        for lock in locks:
            lock.acquire()
        try:
            if not self.encoders:
                response.success, response.message = False, 'video encoders not active'
                return response
            for role, encoder in self.encoders.items():
                if encoder._next_index == 0:
                    raise RuntimeError(f'{role}: no camera frames encoded')
                self._publish(role, encoder.finish())
            for role, publisher in self.publishers_by_role.items():
                if not publisher.wait_for_all_acked(Duration(seconds=3.0)):
                    raise RuntimeError(f'{role}: video messages not acknowledged')
            response.success = self.failure is None
            response.message = self.failure or json.dumps(
                {'status': 'video encoders flushed', 'sources': self.source_metadata},
                ensure_ascii=False, separators=(',', ':'), sort_keys=True,
            )
        except Exception as exc:
            response.success, response.message = False, str(exc)
        finally:
            self.encoders = {}
            for lock in reversed(locks):
                lock.release()
        return response


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--profile', required=True, type=Path)
    parser.add_argument('--check-profile', action='store_true')
    parser.add_argument('--camera-deployment', type=Path)
    parser.add_argument('--camera-config-dir', type=Path)
    args = parser.parse_args()
    profiles = yaml.safe_load(args.profile.read_text(encoding='utf-8'))['cameras']
    validate_camera_profiles(profiles)
    if bool(args.camera_deployment) != bool(args.camera_config_dir):
        parser.error('--camera-deployment and --camera-config-dir must be supplied together')
    if args.camera_deployment:
        deployment = yaml.safe_load(args.camera_deployment.read_text(encoding='utf-8'))
        validate_camera_deployment(profiles, deployment, args.camera_config_dir)
    if args.check_profile:
        print('Archive camera profile and encoders validated')
        return
    rclpy.init()
    node = ArchiveVideoNode(profiles)
    # Three workers process the camera streams; keep one free for start/stop
    # service callbacks while image encoding is busy.
    executor = MultiThreadedExecutor(num_threads=len(profiles) + 1)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
