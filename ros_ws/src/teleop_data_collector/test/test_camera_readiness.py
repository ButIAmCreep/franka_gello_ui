from teleop_data_collector.camera_readiness import ReadinessTracker


def test_readiness_requires_every_distinct_topic():
    tracker = ReadinessTracker(['/a', '/b'])
    assert tracker.pending == {'/a', '/b'}
    assert tracker.mark('/a') is True
    assert tracker.mark('/a') is False
    assert tracker.pending == {'/b'}
    assert not tracker.complete
    assert tracker.mark('/b') is True
    assert tracker.complete


def test_unknown_topic_cannot_satisfy_readiness():
    tracker = ReadinessTracker(['/a'])
    assert tracker.mark('/unexpected') is False
    assert not tracker.complete
