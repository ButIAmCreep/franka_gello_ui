import hashlib
import json
import pytest
from teleop_data_collector.archive_manifest import write_incomplete_manifest


def test_manifest_covers_payloads_and_itself_without_claiming_complete(tmp_path):
    (tmp_path/'data.mcap').write_bytes(b'episode data')
    (tmp_path/'metadata.yaml').write_text('metadata')
    manifest = json.loads(write_incomplete_manifest(tmp_path).read_text())
    assert manifest['status'] == 'incomplete'
    assert {entry['path'] for entry in manifest['files']} == {'data.mcap','metadata.yaml'}
    for entry in manifest['files']:
        data = (tmp_path/entry['path']).read_bytes()
        assert entry['size'] == len(data) and entry['sha256'] == hashlib.sha256(data).hexdigest()
    lines=(tmp_path/'checksums.sha256').read_text().splitlines()
    for line in lines:
        digest, path=line.split('  ',1)
        assert hashlib.sha256((tmp_path/path).read_bytes()).hexdigest()==digest
    assert len(lines)==3


def test_manifest_rejects_symbolic_links(tmp_path):
    (tmp_path/'data').write_text('original')
    (tmp_path/'link').symlink_to(tmp_path/'data')
    with pytest.raises(ValueError, match='symbolic links'):
        write_incomplete_manifest(tmp_path)
    assert not (tmp_path/'manifest.json').exists()


def test_local_recorder_finalization_produces_verifiable_inventory(tmp_path, monkeypatch):
    import yaml
    from types import SimpleNamespace
    from teleop_data_collector import rosbag_recording_node as module
    logger = SimpleNamespace(info=lambda *_: None, warn=lambda *_: None, error=lambda *_: None)
    node = SimpleNamespace(get_logger=lambda: logger)
    bag = tmp_path/'episode0'; bag.mkdir(); (bag/'data.mcap').write_bytes(b'synthetic')
    (bag/'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
        'storage_identifier': 'mcap', 'relative_file_paths': ['data.mcap'],
        'topics_with_message_count': [{'topic_metadata': {'name': '/arm',
            'type': 'sensor_msgs/msg/JointState'}, 'message_count': 2}]}}))
    report={'streams': {'/arm': {'message_count': 2, 'first_source_header_ns': 1,
        'last_source_header_ns': 2, 'first_bag_time_ns': 1, 'last_bag_time_ns': 2,
        'source_full_timing': {'timestamp_count': 2, 'frequency_hz': 1.,
                               'max_internal_gap_ms': 1., 'nonmonotonic_count': 0}}}}
    recorder=module.RosbagEpisodeRecorder(node,tmp_path,'episode',(),30,(),
        provenance={'control_config_id':'local-dual-franka-hand-v1'},postflight=lambda _: ((),report))
    recorder._current_bag_dir=bag
    recorder._process=SimpleNamespace(poll=lambda:None,wait=lambda **kw:0,returncode=0)
    monkeypatch.setattr(module,'_signal_process_group',lambda *_: None)
    recorder.stop()
    state=json.loads((bag/'collection_state.json').read_text())
    manifest=json.loads((bag/'manifest.json').read_text())
    assert state['finalized'] is True and manifest['status']=='incomplete'
    for line in (bag/'checksums.sha256').read_text().splitlines():
        digest,path=line.split('  ',1)
        assert digest==hashlib.sha256((bag/path).read_bytes()).hexdigest()
    assert {'data.mcap','metadata.yaml','channel_stats.json','collection_state.json'} == {
        entry['path'] for entry in manifest['files']}


def test_revalidation_updates_stats_and_all_hashes(tmp_path):
    import yaml
    from teleop_data_collector.revalidate_bag import revalidate_bag
    (tmp_path/'data.mcap').write_bytes(b'example')
    (tmp_path/'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
        'topics_with_message_count': [{'topic_metadata': {'name': '/arm',
            'type': 'sensor_msgs/msg/JointState'}, 'message_count': 2}]}}))
    state={'state':'incomplete','finalized':False,'failures':['old'],
           'source_topic_contract':{'arm':{'topic':'/arm','type':'sensor_msgs/msg/JointState'}}}
    (tmp_path/'collection_state.json').write_text(json.dumps(state))
    write_incomplete_manifest(tmp_path)
    old=(tmp_path/'checksums.sha256').read_text()
    report={'streams': {'/arm': {'message_count':2, 'first_source_header_ns':1,
        'last_source_header_ns':2, 'first_bag_time_ns':1, 'last_bag_time_ns':2,
        'source_full_timing': {'timestamp_count':2,'frequency_hz':1.,
                               'max_internal_gap_ms':1.,'nonmonotonic_count':0}}}}
    new=revalidate_bag(tmp_path,inspect=lambda *args,**kwargs:((),report))
    assert new['finalized'] and (tmp_path/'checksums.sha256').read_text()!=old
    assert (tmp_path/'channel_stats.json').exists()
    for line in (tmp_path/'checksums.sha256').read_text().splitlines():
        digest,path=line.split('  ',1)
        assert digest==hashlib.sha256((tmp_path/path).read_bytes()).hexdigest()


def test_revalidation_never_leaves_stale_manifest_on_failure(tmp_path,monkeypatch):
    import yaml
    from teleop_data_collector import revalidate_bag as module
    (tmp_path/'data.mcap').write_bytes(b'example')
    (tmp_path/'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
        'topics_with_message_count': []}}))
    (tmp_path/'collection_state.json').write_text(json.dumps({'state':'incomplete',
       'source_topic_contract':{'arm':{'topic':'/arm','type':'sensor_msgs/msg/JointState'}}}))
    write_incomplete_manifest(tmp_path)
    def fail(_): raise OSError('test disk error')
    monkeypatch.setattr(module,'write_incomplete_manifest',fail)
    with pytest.raises(RuntimeError,match='regeneration failed'):
        module.revalidate_bag(tmp_path,inspect=lambda *args,**kwargs:((),{'streams':{}}))
    assert not (tmp_path/'manifest.json').exists()
    assert not (tmp_path/'checksums.sha256').exists()
    assert json.loads((tmp_path/'collection_state.json').read_text())['state']=='incomplete'


def test_verifier_detects_tampering_and_unlisted_files(tmp_path):
    from teleop_data_collector.archive_manifest import verify_manifest
    (tmp_path/'data.mcap').write_bytes(b'original')
    write_incomplete_manifest(tmp_path)
    assert verify_manifest(tmp_path)['format_compliance_verified'] is False
    (tmp_path/'data.mcap').write_bytes(b'modified')
    with pytest.raises(ValueError, match='checksum mismatch'):
        verify_manifest(tmp_path)
    (tmp_path/'data.mcap').write_bytes(b'original')
    (tmp_path/'unlisted').write_bytes(b'extra')
    with pytest.raises(ValueError, match='do not match'):
        verify_manifest(tmp_path)
