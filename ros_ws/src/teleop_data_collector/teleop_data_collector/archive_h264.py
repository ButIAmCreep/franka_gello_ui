"""Encode timestamped YUV420P frames into independently indexed H.264 units.

This module deliberately owns no ROS node and does not start cameras. The
caller must convert input into the declared colour space before encoding and
must store the same colour description and provenance in devices.yaml.
"""
from __future__ import annotations

from dataclasses import dataclass
from fractions import Fraction
import json
from pathlib import Path
import subprocess
from typing import Any

# Temporary capture-speed trial; archive metadata uses the same preset.
DEFAULT_ARCHIVE_H264_PRESET = 'veryfast'


@dataclass(frozen=True)
class EncodedFrame:
    capture_timestamp_ns: int
    frame_id: str
    data: bytes
    keyframe: bool


def annexb_nal_types(data: bytes) -> list[int]:
    """Read Annex-B NAL types without changing payload bytes or SEI data."""
    starts: list[tuple[int, int]] = []
    i = 0
    while i + 3 < len(data):
        if data[i:i + 4] == b'\x00\x00\x00\x01':
            starts.append((i, i + 4))
            i += 4
        elif data[i:i + 3] == b'\x00\x00\x01':
            starts.append((i, i + 3))
            i += 3
        else:
            i += 1
    if not starts or starts[0][0] != 0:
        raise ValueError('encoded frame is not Annex-B')
    types = []
    for n, (_, payload) in enumerate(starts):
        end = starts[n + 1][0] if n + 1 < len(starts) else len(data)
        if payload >= end:
            raise ValueError('empty Annex-B NAL unit')
        types.append(data[payload] & 0x1f)
    return types


def inspect_h264_file(path: str | Path, expected: dict[str, Any]) -> dict[str, Any]:
    """Probe H.264 VUI and decode the complete elementary stream."""
    path = Path(path)
    result = subprocess.run(
        [
            'ffprobe', '-v', 'error', '-f', 'h264', '-select_streams', 'v:0',
            '-show_entries',
            'stream=codec_name,width,height,pix_fmt,color_range,color_space,'
            'color_primaries,color_transfer,has_b_frames',
            '-of', 'json', str(path),
        ],
        check=True,
        capture_output=True,
        text=True,
        timeout=60,
    )
    streams = json.loads(result.stdout).get('streams') or []
    if len(streams) != 1:
        raise ValueError('ffprobe did not find exactly one H.264 video stream')
    stream = streams[0]
    observed = {
        'codec': stream.get('codec_name'),
        'width': stream.get('width'),
        'height': stream.get('height'),
        'pixel_format': stream.get('pix_fmt'),
        'color_range': {'tv': 'limited', 'pc': 'full'}.get(stream.get('color_range')),
        'matrix': stream.get('color_space'),
        'primaries': stream.get('color_primaries'),
        'transfer': stream.get('color_transfer'),
        'b_frames': stream.get('has_b_frames'),
    }
    expected_values = {
        'codec': 'h264',
        'width': expected.get('width'),
        'height': expected.get('height'),
        'pixel_format': 'yuv420p',
        'color_range': expected.get('color_range'),
        'matrix': expected.get('matrix'),
        'primaries': expected.get('primaries'),
        'transfer': expected.get('transfer'),
        'b_frames': 0,
    }
    mismatches = {
        key: {'expected': value, 'observed': observed.get(key)}
        for key, value in expected_values.items()
        if observed.get(key) != value and not (
            key == 'pixel_format' and observed.get(key) == 'yuvj420p'
            and observed.get('color_range') == 'full' and expected.get('color_range') == 'full'
        )
    }
    if mismatches:
        raise ValueError(f'H.264 bitstream does not match profile: {mismatches}')

    subprocess.run(
        [
            'ffmpeg', '-v', 'error', '-xerror', '-f', 'h264', '-i', str(path),
            '-map', '0:v:0', '-f', 'null', '-',
        ],
        check=True,
        capture_output=True,
        timeout=300,
    )
    return observed


class ArchiveH264Encoder:
    """One libx264 encoder per camera and recording, with no B frames."""

    def __init__(self, *, width: int, height: int, fps: int, role: str,
                 color_range: str, matrix: str, primaries: str,
                 transfer: str, color_source: str):
        if type(width) is not int or type(height) is not int or width <= 0 or height <= 0 or width % 2 or height % 2:
            raise ValueError('H.264 dimensions must be positive even integers')
        if type(fps) is not int or fps <= 0:
            raise ValueError('fps must be a positive integer')
        if role not in ('head', 'wrist_left', 'wrist_right'):
            raise ValueError('camera role must identify head or a wrist')
        if (color_range not in ('limited', 'full') or
                not isinstance(color_source, str) or not color_source.strip() or
                color_source.strip().upper() in ('REPLACE', 'UNKNOWN', 'UNSPECIFIED')):
            raise ValueError('colour range and its provenance must be explicit')
        # The RGB-to-YCbCr adapter supports non-constant-luminance matrices.
        # BT.2020 constant-luminance has different piecewise equations and is
        # intentionally rejected instead of being encoded with the wrong math.
        matrices = {'bt709', 'bt470bg', 'smpte170m', 'smpte240m', 'bt2020nc'}
        primaries_values = {'bt709', 'bt470m', 'bt470bg', 'smpte170m', 'smpte240m', 'film', 'bt2020'}
        transfers = {'bt709', 'bt470m', 'bt470bg', 'smpte170m', 'smpte240m',
                     'linear', 'log100', 'log316', 'iec61966-2-1', 'bt2020-10', 'bt2020-12'}
        if matrix not in matrices or primaries not in primaries_values or transfer not in transfers:
            raise ValueError('explicit supported colour matrix, primaries and transfer required')

        self.description = {
            'codec': 'h264', 'encoder': 'libx264', 'preset': DEFAULT_ARCHIVE_H264_PRESET,
            'pixel_format': 'yuv420p', 'width': width, 'height': height,
            'fps': fps, 'role': role, 'crf': 18 if role == 'head' else 16,
            'gop': 30, 'b_frames': 0, 'closed_gop': True,
            'color': {'range': color_range, 'matrix': matrix, 'primaries': primaries,
                      'transfer': transfer, 'source': color_source},
        }

        import av
        self._codec = av.CodecContext.create('libx264', 'w')
        self._codec.width, self._codec.height = width, height
        self._codec.pix_fmt = 'yuv420p'
        self._codec.time_base = Fraction(1, fps)
        self._codec.framerate = Fraction(fps, 1)
        # PyAV 8 does not expose max_b_frames; x264-params below sets bframes=0.
        self._codec.gop_size = 30
        x264 = (f'keyint=30:min-keyint=30:scenecut=0:open-gop=0:'
                f'repeat-headers=1:annexb=1:bframes=0:'
                f'fullrange={"on" if color_range == "full" else "off"}:'
                f'colormatrix={matrix}:colorprim={primaries}:transfer={transfer}')
        self._codec.options = {'preset': DEFAULT_ARCHIVE_H264_PRESET,
                               'crf': '18' if role == 'head' else '16',
                               'x264-params': x264}
        self._codec.open()
        self._next_index = 0
        self._metadata: dict[int, tuple[int, str]] = {}
        self._last_capture_ns = 0
        self._last_packet_index = -1
        self._closed = False

    def push(self, frame: Any, *, capture_timestamp_ns: int, frame_id: str) -> list[EncodedFrame]:
        if self._closed:
            raise RuntimeError('encoder is closed')
        if (type(capture_timestamp_ns) is not int or capture_timestamp_ns <= self._last_capture_ns
                or not isinstance(frame_id, str) or not frame_id):
            raise ValueError('capture timestamps must increase and frame_id must be non-empty')
        if (frame.width != self._codec.width or frame.height != self._codec.height
                or frame.format.name != 'yuv420p'):
            raise ValueError('input must be native-size 8-bit yuv420p in the declared colour space')
        index = self._next_index
        frame.pts = index
        frame.time_base = self._codec.time_base
        self._metadata[index] = (capture_timestamp_ns, frame_id)
        self._next_index += 1
        self._last_capture_ns = capture_timestamp_ns
        return self._packets(self._codec.encode(frame))

    def finish(self) -> list[EncodedFrame]:
        if self._closed:
            raise RuntimeError('encoder is already closed')
        self._closed = True
        frames = self._packets(self._codec.encode(None))
        if self._metadata:
            raise RuntimeError('encoder did not return all input frames')
        return frames

    def _packets(self, packets: Any) -> list[EncodedFrame]:
        result = []
        for packet in packets:
            if (packet.pts not in self._metadata or packet.dts != packet.pts
                    or packet.pts != self._last_packet_index + 1):
                raise RuntimeError('missing or reordered encoded-frame timestamp')
            capture_ns, frame_id = self._metadata.pop(packet.pts)
            data = bytes(packet)
            types = annexb_nal_types(data)
            vcl = next((i for i, kind in enumerate(types) if kind in (1, 5)), None)
            if vcl is None:
                raise RuntimeError('encoded access unit contains no video frame')
            keyframe = types[vcl] == 5
            if keyframe and (7 not in types[:vcl] or 8 not in types[:vcl]):
                raise RuntimeError('IDR is missing SPS/PPS before the first slice')
            if keyframe != (packet.pts % 30 == 0):
                raise RuntimeError('encoded keyframe does not match fixed 30-frame GOP')
            self._last_packet_index = packet.pts
            result.append(EncodedFrame(capture_ns, frame_id, data, keyframe))
        return result
