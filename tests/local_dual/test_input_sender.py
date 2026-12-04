from teleop_runtime.local_dual.input_sender import InputSender
from teleop_runtime.local_dual.input_transport import InputReceiver


class Socket:
    def __init__(self): self.sent=[]
    def sendto(self,data,address): self.sent.append((data,address))
    def close(self): pass


class Source:
    def __init__(self): self.sample=(2063,1.0,None)
    def right_gripper_snapshot(self): return self.sample


class Operator:
    def poll_hands(self): return {'right':False}


def test_sender_produces_timestamped_loopback_release():
    sock=Socket(); source=Source(); sender=InputSender(source,Operator(),sock=sock,clock_ns=lambda:1100000000)
    assert sender.send_once() is True
    data,address=sock.sent[0]
    assert address==('127.0.0.1', 5603)
    frame=InputReceiver(max_age_ns=250000000).receive(data,now_ns=1100000000)
    assert frame.raw_ticks==2063 and frame.engaged is False


def test_sender_suppresses_stale_or_missing_input():
    sock=Socket(); source=Source(); sender=InputSender(source,Operator(),sock=sock,clock_ns=lambda:2000000000)
    assert sender.send_once() is False
    source.sample=(None,None,'missing')
    assert sender.send_once() is False
    assert sock.sent == []


def test_signed_sender_is_accepted_only_with_matching_secret():
    from teleop_runtime.local_dual.input_transport import AuthenticatedReceiver
    sock=Socket(); source=Source(); key=b'k'*32
    sender=InputSender(source,Operator(),sock=sock,clock_ns=lambda:1100000000,secret=key)
    assert sender.send_once() is True
    frame=AuthenticatedReceiver(key,max_age_ns=250000000).receive(sock.sent[0][0],now_ns=1100000000)
    assert frame.raw_ticks==2063


def test_secret_file_permissions_and_symlink(tmp_path):
    import pytest
    from teleop_runtime.local_dual.input_sender import load_secret_file
    f=tmp_path/'secret';f.write_bytes(b'k'*32);f.chmod(0o600)
    assert load_secret_file(f)==b'k'*32
    f.chmod(0o644)
    with pytest.raises(ValueError,match='permissions'): load_secret_file(f)
    link=tmp_path/'link';link.symlink_to(f)
    with pytest.raises((ValueError,OSError)): load_secret_file(link)
