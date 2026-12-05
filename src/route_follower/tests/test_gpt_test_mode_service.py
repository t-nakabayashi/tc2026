"""隔離したROS domainでモード切替サービスとheartbeatの整合を確認する。"""
import os,subprocess,sys
from pathlib import Path
import pytest


@pytest.mark.parametrize('recovery_enabled', [False, True])
def test_service_applies_mode_and_publishes_it_without_starting(recovery_enabled):
    script = r'''
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import SetBool
from tc_route_msgs.msg import FollowerState
from route_follower.route_follower_node import RouteFollowerNode
recovery_enabled=__RECOVERY_ENABLED__
args=['--ros-args','-r','__ns:=/gpt_mode_contract_test','-p','use_ai_advice:=true']
if recovery_enabled:args.extend(['-p','recovery_enabled:=true'])
rclpy.init(args=args)
follower=RouteFollowerNode();probe=Node('gpt_mode_probe');executor=SingleThreadedExecutor()
assert follower.core.recovery_enabled == recovery_enabled
executor.add_node(follower);executor.add_node(probe);states=[]
probe.create_subscription(FollowerState,'follower_state',states.append,10)
client=probe.create_client(SetBool,'route_follower/set_gpt_test_mode')
try:
    assert client.wait_for_service(timeout_sec=2.)
    for enabled in (True,False):
        expected_mode=enabled and recovery_enabled
        states.clear();future=client.call_async(SetBool.Request(data=enabled));deadline=time.monotonic()+5.
        while time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.05)
            if future.done() and any(s.gpt_test_mode==expected_mode for s in states):break
        assert future.done() and future.result().success == (not enabled or recovery_enabled)
        assert follower.core.gpt_test_mode==expected_mode
        assert any(s.gpt_test_mode==expected_mode for s in states)
        assert all(not s.target_valid for s in states)
finally:
    executor.shutdown();probe.destroy_node();follower.destroy_node();rclpy.shutdown()
'''.replace('__RECOVERY_ENABLED__', repr(recovery_enabled))
    env=dict(os.environ,ROS_DOMAIN_ID='196',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    env['PYTHONPATH']=str(Path(__file__).resolve().parents[1])+os.pathsep+env.get('PYTHONPATH','')
    r=subprocess.run([sys.executable,'-c',script],env=env,capture_output=True,text=True,timeout=20)
    assert r.returncode==0,r.stdout+r.stderr
