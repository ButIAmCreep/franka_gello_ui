import pytest
from teleop_runtime.local_dual.input_transport import InputFrame, InputReceiver, encode_input


def frame(seq=1, session='a', ticks=2063, timestamp=1000000000, active=True):
    return InputFrame(session, seq, ticks, timestamp, active)


def test_roundtrip_and_replay_rejected():
    receiver=InputReceiver(max_age_ns=250000000)
    receiver.receive(encode_input(frame(seq=0,active=False)), now_ns=1100000000)
    data=encode_input(frame())
    assert receiver.receive(data, now_ns=1100000000) == frame()
    with pytest.raises(ValueError, match='sequence'): receiver.receive(data, now_ns=1100000000)


def test_stale_future_bad_types_rejected():
    receiver=InputReceiver(max_age_ns=250000000)
    with pytest.raises(ValueError, match='stale'): receiver.receive(encode_input(frame()), now_ns=2000000000)
    with pytest.raises(ValueError, match='future'): receiver.receive(encode_input(frame()), now_ns=999999999)
    with pytest.raises(ValueError): encode_input(frame(ticks=True))
    with pytest.raises(ValueError): encode_input(frame(active=1))


def test_session_cannot_change_while_engaged():
    receiver=InputReceiver(max_age_ns=250000000)
    receiver.receive(encode_input(frame(seq=0,active=False)), now_ns=1100000000)
    receiver.receive(encode_input(frame()), now_ns=1100000000)
    with pytest.raises(ValueError, match='session'): receiver.receive(encode_input(frame(session='b')), now_ns=1100000000)
    receiver.receive(encode_input(frame(seq=2,active=False)), now_ns=1100000000)
    assert receiver.receive(encode_input(frame(session='b',active=False)), now_ns=1100000000).session_id=='b'


def test_first_packet_must_be_released():
    receiver=InputReceiver(max_age_ns=250000000)
    with pytest.raises(ValueError, match='released'): receiver.receive(encode_input(frame(active=True)), now_ns=1100000000)
    assert receiver.receive(encode_input(frame(active=False)), now_ns=1100000000).engaged is False


def test_authenticated_frames_reject_tampering_and_wrong_key():
    from teleop_runtime.local_dual.input_transport import encode_authenticated, AuthenticatedReceiver
    key=b'a'*32
    receiver=AuthenticatedReceiver(key, max_age_ns=250000000)
    packet=encode_authenticated(frame(seq=0,active=False),key)
    assert receiver.receive(packet,now_ns=1100000000).engaged is False
    wrong=AuthenticatedReceiver(b'b'*32,max_age_ns=250000000)
    with pytest.raises(ValueError,match='authentication'): wrong.receive(packet,now_ns=1100000000)
    tampered=packet.replace(b'2063',b'2062')
    with pytest.raises(ValueError,match='authentication'): receiver.receive(tampered,now_ns=1100000000)


def test_authenticated_receiver_requires_long_secret():
    from teleop_runtime.local_dual.input_transport import AuthenticatedReceiver
    with pytest.raises(ValueError): AuthenticatedReceiver(b'a',max_age_ns=250000000)
