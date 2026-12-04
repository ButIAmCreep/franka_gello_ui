import pytest
from teleop_runtime.local_dual.bridge_config import parse_bridge_config


def valid():
    return {'gello':{'right':{'direction_and_zero_verified':True,'hand_input_verified':True,'gripper_endpoints':{
      'open_raw_ticks':2063,'closed_raw_ticks':1457,'motor_id':8,'verified_for_motion':True}}},
      'right_gripper':{'model':'franka_hand','control_verified':True,'telemetry_verified':True,
      'max_width_m':.08,'max_speed_m_s':.02,'source_timeout_s':.25,'state_timeout_s':.25,
      'max_initial_delta_m':.005,'joint_names':['fr3_finger_joint1','fr3_finger_joint2']}}


def test_unverified_calibration_prevents_motion_config():
    c=valid();c['gello']['right']['direction_and_zero_verified']=False
    with pytest.raises(ValueError,match='verified'):parse_bridge_config(c)
    c=valid();c['gello']['right']['gripper_endpoints']['verified_for_motion']=False
    with pytest.raises(ValueError,match='verified'):parse_bridge_config(c)


def test_bridge_requires_valid_real_hand_parameters():
    c=valid();cal,gate,names=parse_bridge_config(c)
    assert cal.open_ticks==2063 and gate.max_width_m==.08 and len(names)==2
    c=valid();c['right_gripper']['max_speed_m_s']=.101
    with pytest.raises(ValueError):parse_bridge_config(c)
    c=valid();del c['right_gripper']['joint_names']
    with pytest.raises(ValueError):parse_bridge_config(c)
