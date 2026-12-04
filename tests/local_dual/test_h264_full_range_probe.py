import json
from types import SimpleNamespace

import pytest

from teleop_data_collector.archive_h264 import inspect_h264_file


@pytest.mark.parametrize('range_name,should_pass', [('pc', True), ('tv', False)])
def test_ffprobe_full_range_420_alias_still_checks_color_range(monkeypatch, tmp_path, range_name, should_pass):
    stream = {'codec_name': 'h264', 'width': 64, 'height': 64,
              'pix_fmt': 'yuvj420p', 'color_range': range_name,
              'color_space': 'bt709', 'color_primaries': 'bt709',
              'color_transfer': 'iec61966-2-1', 'has_b_frames': 0}
    monkeypatch.setattr('teleop_data_collector.archive_h264.subprocess.run',
                        lambda *args, **kwargs: SimpleNamespace(stdout=json.dumps({'streams': [stream]})))
    profile = {'width': 64, 'height': 64, 'color_range': 'full', 'matrix': 'bt709',
               'primaries': 'bt709', 'transfer': 'iec61966-2-1'}
    if should_pass:
        assert inspect_h264_file(tmp_path / 'sample.h264', profile)['pixel_format'] == 'yuvj420p'
    else:
        with pytest.raises(ValueError, match='color_range'):
            inspect_h264_file(tmp_path / 'sample.h264', profile)
