from types import SimpleNamespace
from threading import Condition
from teleop_data_collector.archive_video_node import ArchiveVideoNode


def test_encoder_records_per_stage_processing_times(monkeypatch):
    from teleop_data_collector import archive_video_node as module
    monkeypatch.setattr(module, 'rgb_to_yuv420p', lambda *args, **kwargs: 'frame')
    timing = {key: {'total': 0.0, 'max': 0.0} for key in
              ('bridge', 'color_conversion', 'encode', 'publish', 'total')}
    metrics = {'received_images': 0, 'encoded_images': 0, 'processing_timing_ms': timing}
    node = SimpleNamespace(
        encoders={'head': SimpleNamespace(push=lambda *args, **kwargs: [])},
        failure=None, _metrics_condition=Condition(), _episode_metrics={'head': metrics},
        profiles={'head': {'width': 640, 'height': 400, 'matrix': 'bt709', 'color_range': 'full'}},
        source_metadata={}, bridge=SimpleNamespace(imgmsg_to_cv2=lambda *args, **kwargs: 'rgb'),
        _publish=lambda *args: None,
    )
    message = SimpleNamespace(width=640, height=400, encoding='rgb8', step=1920,
        is_bigendian=0, header=SimpleNamespace(frame_id='camera', stamp=SimpleNamespace(sec=1, nanosec=0)))
    ArchiveVideoNode._process_image(node, 'head', message)
    assert metrics['received_images'] == metrics['encoded_images'] == 1
    assert all(entry['total'] >= 0 and entry['max'] >= 0 for entry in timing.values())
    assert timing['total']['total'] > 0
