from teleop_runtime.local_dual.gripper_mapping import GripperCalibration
from teleop_runtime.local_dual.hand_gate import HandGate, HandGateConfig
from teleop_runtime.local_dual.hand_supervisor import HandSupervisor
from teleop_runtime.local_dual.hand_bridge_core import HandBridgeCore
from teleop_runtime.local_dual.input_transport import InputFrame, encode_authenticated


class Driver:
    def __init__(self):self.moves=[];self.stops=0
    def request_move(self,width,speed):self.moves.append((width,speed));return 'goal'
    def stop(self):self.stops+=1


def build():
    key=b'k'*32; driver=Driver(); accepted=[]
    cal=GripperCalibration(open_ticks=2000,closed_ticks=1000,verified=True)
    gate=HandGate(HandGateConfig(max_width_m=.08,max_speed_m_s=.02,source_timeout_s=.25,
       state_timeout_s=.25,max_initial_delta_m=.005,input_calibration_verified=True,hardware_limits_verified=True))
    sup=HandSupervisor(gate,driver,lambda *x: accepted.append(x))
    return key,driver,sup,HandBridgeCore(key,cal,sup),accepted


def send(core,key,seq,ticks,ns,engaged):
    return core.receive(encode_authenticated(InputFrame('abc',seq,ticks,ns,engaged),key),now_ns=ns)


def test_release_engage_and_input_timeout_stops_goal():
    key,driver,sup,core,accepted=build()
    core.feedback(.04,now_ns=1000000000)
    send(core,key,1,1500,1000000000,False);core.tick(now_ns=1000000000)
    send(core,key,2,1500,1010000000,True);core.tick(now_ns=1010000000)
    core.feedback(.04,now_ns=1110000000)
    send(core,key,3,2000,1110000000,True);core.tick(now_ns=1110000000)
    assert len(driver.moves)==1
    core.feedback(.04,now_ns=2000000000)
    core.tick(now_ns=2000000000)
    assert driver.stops==1 and sup.gate.fault and not accepted


def test_invalid_authenticated_packet_forces_stop():
    key,driver,sup,core,_=build()
    core.feedback(.04,now_ns=1000000000)
    send(core,key,1,1500,1000000000,False);core.tick(now_ns=1000000000)
    send(core,key,2,1500,1010000000,True);core.tick(now_ns=1010000000)
    core.feedback(.04,now_ns=1110000000);send(core,key,3,2000,1110000000,True);core.tick(now_ns=1110000000)
    core.receive(b'not authentic',now_ns=1120000000)
    assert driver.stops==1 and sup.gate.fault
    assert core.input_engaged(now_ns=1120000000) is False


def test_hand_engagement_status_is_false_before_input_and_after_timeout():
    key, _, _, core, _ = build()
    assert core.input_engaged(now_ns=1_000_000_000) is False
    send(core,key,1,1500,1_000_000_000,False)
    assert core.input_engaged(now_ns=1_000_000_000) is False
    send(core,key,2,1500,1_100_000_000,True)
    assert core.input_engaged(now_ns=1_200_000_000) is True
    assert core.input_engaged(now_ns=1_400_000_001) is False


def test_reversal_waits_for_new_feedback_without_ignoring_stale_input():
    key, driver, supervisor, core, _ = build()
    waiting = {'value': True}
    driver.waiting_for_fresh_stop_feedback = lambda now, feedback: waiting['value']
    core.feedback(.04, now_ns=1_000_000_000)
    send(core,key,1,1500,1_000_000_000,False)
    core.tick(now_ns=1_000_000_000)
    send(core,key,2,1500,1_400_000_000,True)
    core.tick(now_ns=1_400_000_000)
    assert supervisor.gate.fault is None and not driver.moves
    core.feedback(.04, now_ns=1_410_000_000)
    waiting['value'] = False
    send(core,key,3,1500,1_410_000_000,True)
    core.tick(now_ns=1_410_000_000)
    assert supervisor.gate.fault is None
    waiting['value'] = True
    core.tick(now_ns=1_800_000_001)
    assert supervisor.gate.fault == 'input stale or from the future'
