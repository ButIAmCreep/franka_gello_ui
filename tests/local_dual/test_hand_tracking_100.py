import pytest
from teleop_runtime.local_dual.hand_gate import HandGate, HandGateConfig
from teleop_runtime.local_dual.hand_supervisor import HandSupervisor
class Driver:
 def __init__(self): self.moves=[]; self.stops=0; self.ready=True
 def request_move(self,w,s): self.moves.append((w,s)); return f'g{len(self.moves)}'
 def stop(self): self.stops+=1; self.ready=False
 def ready_for_goal(self): return self.ready

def setup():
 d=Driver(); g=HandGate(HandGateConfig(.08,.1,.25,.25,.005,True,True)); return d,HandSupervisor(g,d,lambda *_:None)
def tick(s,t,x,w,engaged=True,stamp=None):
 return s.update(engaged=engaged,now=t,input_fraction=x,input_time=t if stamp is None else stamp,measured_width_m=w,state_time=t)
def test_full_close_from_aligned_open():
 d,s=setup();tick(s,1,1,.08);tick(s,1.1,0,.08)
 assert d.moves[-1] == pytest.approx((0,.1))
def test_reverse_stops_then_waits_for_driver_to_be_ready():
 d,s=setup();tick(s,1,1,.08);tick(s,1.1,0,.08);s.goal_accepted('g1',1.11);tick(s,1.2,1,.07)
 assert d.stops==1
 tick(s,1.3,1,.07);assert len(d.moves)==1
 d.ready=True;tick(s,1.4,1,.07);assert d.moves[-1] == pytest.approx((.08,.1))
def test_stale_input_stops_move():
 d,s=setup();tick(s,1,1,.08);tick(s,1.1,0,.08);s.goal_accepted('g1',1.11);tick(s,1.6,0,.07,stamp=1.1)
 assert d.stops==1 and s.gate.fault
def test_release_stops_move():
 d,s=setup();tick(s,1,1,.08);tick(s,1.1,0,.08);tick(s,1.2,0,.07,engaged=False)
 assert d.stops==1

def test_calibration_clamps_small_overshoot_but_rejects_large_overshoot():
 from teleop_runtime.local_dual.gripper_mapping import GripperCalibration
 c=GripperCalibration(open_ticks=2070,closed_ticks=1000,verified=True)
 assert c.open_fraction(2091)==1.0
 with pytest.raises(ValueError): c.open_fraction(2168)
