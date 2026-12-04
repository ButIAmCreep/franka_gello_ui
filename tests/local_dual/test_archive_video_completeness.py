from types import SimpleNamespace
import pytest
from teleop_data_collector.bag_validation import StreamSamples, _video_source_failures
from teleop_data_collector.archive_video_node import ArchiveVideoNode


def stream(times):
    return StreamSamples(bag_times_ns=list(times),header_times_ns=list(times))


def test_video_must_cover_each_source_frame_inside_its_interval():
    source=stream([1,2,3,4,5])
    assert _video_source_failures('/raw','/video',source,stream([1,2,3,4,5])) == []
    assert _video_source_failures('/raw','/video',source,stream([2,3,4]))
    assert _video_source_failures('/raw','/video',source,stream([1,2,3,4]))
    assert _video_source_failures('/raw','/video',source,stream([2,3,4,5]))
    assert _video_source_failures('/raw','/video',source,stream([2,4]))
    assert _video_source_failures('/raw','/video',source,stream([2,3,3,4]))
    assert _video_source_failures('/raw','/video',source,stream([]))
    assert _video_source_failures('/raw','/video',source,stream([2,3,6]))


def test_encoder_exception_stops_node_instead_of_silently_skipping_frames():
    def fail(*args,**kwargs): raise ValueError('synthetic conversion error')
    node=SimpleNamespace(encoders={'head':object()},profiles={'head':{}},failure=None,
        bridge=SimpleNamespace(imgmsg_to_cv2=fail),get_logger=lambda:SimpleNamespace(error=lambda _:None))
    with pytest.raises(RuntimeError,match='archive video encoding failed'):
        ArchiveVideoNode._on_image(node,'head',object())
    assert 'synthetic conversion error' in node.failure

