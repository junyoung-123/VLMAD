"""One user-requested native Dock action, with cancellation and state verification."""
import time,json
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from action_msgs.srv import CancelGoal
from irobot_create_msgs.action import Dock
from irobot_create_msgs.msg import DockStatus,WheelStatus
from sensor_msgs.msg import Joy,BatteryState

rclpy.init();node=Node('user_requested_dock_once');seen={};handle=None;terminal=False;sent=False

def read(name,message):seen[name]=(time.monotonic(),message)
for topic,typ in [('dock_status',DockStatus),('wheel_status',WheelStatus),('battery_state',BatteryState),('joy',Joy)]:
    node.create_subscription(typ,'/'+topic,lambda m,t=topic:read(t,m),qos_profile_sensor_data)

def spin_future(f,timeout):
    rclpy.spin_until_future_complete(node,f,timeout_sec=timeout)
    if not f.done():raise RuntimeError('ROS request timeout')
    return f.result()

def fresh(topic,age=2):
    record=seen.get(topic)
    return record[1] if record and time.monotonic()-record[0]<age else None

def cancel_all(action,required=False):
    client=node.create_client(CancelGoal,action+'/_action/cancel_goal')
    try:
        if not client.wait_for_service(timeout_sec=3):
            if required:raise RuntimeError(action+' cancel service unavailable')
            return
        out=spin_future(client.call_async(CancelGoal.Request()),8)
        print('CANCEL',action,'return_code',out.return_code,'goals',len(out.goals_canceling),flush=True)
        if out.return_code not in (0,2):raise RuntimeError('Cannot cancel '+action)
    finally:node.destroy_client(client)

try:
    cancel_all('/undock',True)
    end=time.monotonic()+4
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
    dock=fresh('dock_status');wheel=fresh('wheel_status')
    print('BEFORE_DOCK',dock,'WHEELS',wheel,flush=True)
    if dock is None or wheel is None:raise RuntimeError('Dock/wheel telemetry unavailable')
    if dock.is_docked:
        print('ALREADY_DOCKED',flush=True);terminal=True
    else:
        if not wheel.wheels_enabled:raise RuntimeError('Wheels disabled: native docking not started')
        if not dock.dock_visible:raise RuntimeError('Dock not visible: no blind docking attempt')
        client=ActionClient(node,Dock,'/dock')
        if not client.wait_for_server(timeout_sec=5):raise RuntimeError('Dock action server unavailable')
        sent=True
        handle=spin_future(client.send_goal_async(Dock.Goal()),15)
        if not handle.accepted:raise RuntimeError('Create3 rejected Dock goal')
        print('DOCK_ACCEPTED',flush=True)
        outcome=handle.get_result_async();deadline=time.monotonic()+70;last_print=0
        while not outcome.done() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            joy=fresh('joy',.5)
            if joy and len(joy.buttons)>5 and (joy.buttons[4] or joy.buttons[5]):
                raise RuntimeError('Manual joystick takeover; cancelling Dock')
            wheel=fresh('wheel_status')
            if wheel and not wheel.wheels_enabled:raise RuntimeError('Wheels disabled during Dock')
            if time.monotonic()-last_print>10:
                print('DOCK_PROGRESS',fresh('dock_status'),flush=True);last_print=time.monotonic()
        if not outcome.done():raise RuntimeError('Dock timeout')
        result=outcome.result();terminal=True
        print('DOCK_RESULT',result.status,result.result,flush=True)
        if result.status!=4:raise RuntimeError('Dock did not succeed')
    end=time.monotonic()+5
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
    dock=fresh('dock_status');battery=fresh('battery_state')
    print('FINAL_DOCK',dock,flush=True)
    if battery:print('BATTERY charging_status=',battery.power_supply_status,'voltage=',battery.voltage,'current=',battery.current,flush=True)
    if not dock or not dock.is_docked:raise RuntimeError('Dock completion not confirmed by fresh sensor')
    print('DOCK_SENSOR_CONFIRMED',flush=True)
except Exception as exc:
    print('DOCK_ERROR',str(exc),flush=True)
    if sent and not terminal:
        try:cancel_all('/dock',True)
        except Exception as cancel_error:print('DOCK_CANCEL_UNVERIFIED',repr(cancel_error),flush=True)
finally:
    node.destroy_node();rclpy.shutdown()
