#!/usr/bin/env python3
"""TurtleBot motor gateway: separate joystick, chat, and bounded local autonomy.

ONE publisher to Create3 /cmd_vel (TwistStamped). Do not run beside the stock
unremapped teleop publisher. Default joystick; no automatic motor arming.
VLM and autonomous requests are independent and mutually exclusive. Manual
L1/R1 overrides either immediately. Lost sensors/watchdog imply zero velocity.
"""
import json
import math
import socket
import time
import uuid
from nano_peer import NanoPeer
from collections import deque
MAX_CHAT_DISTANCE_M=3.0
from pathlib import Path
EVENT_LOG=Path(__file__).resolve().parent/"gateway_events.jsonl"

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Joy, LaserScan, BatteryState
from nav_msgs.msg import Odometry
from irobot_create_msgs.msg import DockStatus
try:
    from irobot_create_msgs.msg import HazardDetectionVector, WheelStatus   # 2026-11-13 read-only contact sensing
except Exception:
    HazardDetectionVector=WheelStatus=None
from irobot_create_msgs.action import Undock, Dock
from std_msgs.msg import String

from mode_policy import (
    ModePolicy, finite, clamp_chat, lidar_safe, nearest, angle_delta, body_gap, STOP_GAP, TURN_GAP, MANUAL_TTL,
    MAX_CHAT_DURATION, MAX_LOCAL_AUTO_METERS, SENSOR_TTL,
)

UDP_PORT=5566
NANO_IP="192.0.2.20"
NANO_IPS=frozenset(("198.51.100.11",))
MODES=("joystick","chat","auto")

class Gateway(Node):
    def __init__(self):
        super().__init__("separated_control_gateway")
        self.declare_parameter("output_topic","/cmd_vel")
        target=self.get_parameter("output_topic").value
        self.output_topic=target
        self.events=deque(maxlen=50)
        self.output_conflict=False
        self.conflict_checked_at=-float("inf")
        self.output=self.create_publisher(TwistStamped,target,10)
        self.statepub=self.create_publisher(String,"/control/mode_status",10)
        self.create_subscription(TwistStamped,"/control/manual_cmd_vel",self.on_manual,10)
        self.create_subscription(Joy,"/joy",self.on_joy,10)
        self.create_subscription(LaserScan,"/scan",self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,"/odom",self.on_odom,qos_profile_sensor_data)
        self.create_subscription(DockStatus,"/dock_status",self.on_dock,qos_profile_sensor_data)
        self.bump_at=-1e9;self.wheel_ma=None;self.wheel_at=-1e9;self.seg_peak_ma=0
        if HazardDetectionVector is not None:
            self.create_subscription(HazardDetectionVector,"/hazard_detection",self.on_hazard,qos_profile_sensor_data)
            self.create_subscription(WheelStatus,"/wheel_status",self.on_wheel,qos_profile_sensor_data)
        # Read-only battery telemetry for the Nano display (2026-11-10).
        self.battery=None
        self.battery_at=-float("inf")
        self.create_subscription(BatteryState,"/battery_state",self.on_battery,qos_profile_sensor_data)

        # The official Create3 undock action runs only on explicit user command.
        # No navigation or motor action is requested at startup.
        self.undock_client=ActionClient(self,Undock,"/undock")
        # 2026-11-10: native Create3 Dock on explicit chat request only (dock must be visible).
        self.dock_client=ActionClient(self,Dock,"/dock")
        self.dock_visible=None
        self.undock_goal=None
        self.policy=ModePolicy()
        self.manual=(0.0,0.0)
        self.scan=None
        self.scan_at=-float("inf")
        self.docked=None
        self.dock_at=-float("inf")
        self.odom_at=-float("inf")
        self.pos=None
        self.yaw=None
        self.active=None
        self.last_sent=0.0
        self.nano_peer=NanoPeer()
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sock.bind(("0.0.0.0",UDP_PORT))
        self.create_timer(0.05,self.tick)
        self.create_timer(1.0,self.publish_status)
        self.get_logger().info(f"gateway: default joystick, output {target}, Nano allowlist {sorted(NANO_IPS)}")
        self.publish_zero()

    def send(self,addr,msg):
        try:self.sock.sendto(json.dumps(msg,ensure_ascii=False).encode(),addr)
        except OSError:pass
        if "scan_fresh" not in msg and msg.get("action")!="events":   # skip status/event polls
            self.log_event("reply",msg)

    def log_event(self,kind,msg):
        # 2026-11-10: every command and every reply/rejection with the LiDAR gaps at that moment.
        try:
            gaps={k:(round(min(v,12.0),3) if v is not None else None) for k,v in
                  (("front_gap",body_gap(self.scan,"forward")),("rear_gap",body_gap(self.scan,"back")),("turn_gap",body_gap(self.scan,"left")))} \
                  if self.scan_fresh() else {"scan":"stale"}
            ev={"wall":round(time.time(),2),"kind":kind,**{k:msg.get(k) for k in ("id","action","mode","ok","status","message","distance","distance_m","duration","angle_deg","direction") if k in msg},**gaps}
            self.events.append(ev)
            with EVENT_LOG.open("a") as f:f.write(json.dumps(ev,ensure_ascii=False)+"\n")
            if EVENT_LOG.stat().st_size>2_000_000:EVENT_LOG.replace(EVENT_LOG.with_suffix(".jsonl.1"))
        except Exception as exc:
            try:self.get_logger().warning("event log failed: "+str(exc))
            except Exception:pass

    def refresh_output_conflict(self):
        now=time.monotonic()
        if self.output_topic!="/cmd_vel":
            self.output_conflict=False
        elif now-self.conflict_checked_at>=1.0:
            try:
                endpoints=self.get_publishers_info_by_topic("/cmd_vel")
                other=[p.node_name for p in endpoints
                       if p.node_name not in (self.get_name(),)]
                conflicting=bool(other)
                if conflicting!=self.output_conflict:
                    self.get_logger().error(
                        "Motor output disabled: other /cmd_vel publisher "+str(other))
                self.output_conflict=conflicting
            except Exception as ex:
                self.output_conflict=True
                self.get_logger().error("Cannot verify exclusive motor publisher: "+str(ex))
        self.conflict_checked_at=now

    def publish(self,lin=0.0,ang=0.0):
        if self.output_conflict:return
        msg=TwistStamped()
        msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id="base_footprint"
        msg.twist.linear.x=float(lin)
        msg.twist.angular.z=float(ang)
        self.output.publish(msg)
        self.last_sent=time.monotonic()

    def publish_zero(self):
        self.publish()

    def publish_status(self):
        data={
            "mode":self.policy.mode,"manual_button":self.policy.manual_pressed,
            "chat_ready":self.policy.mode=="chat" and self.scan_fresh(),
            "auto_local_ready":self.policy.mode=="auto" and self.scan_fresh() and self.odom_fresh(),
            "nav2_semantic_ready":False,"dock_visible":self.dock_visible,
                "pose_odom":[round(self.pos[0],3),round(self.pos[1],3),round(self.yaw,4)] if self.pos is not None and self.yaw is not None else None,
            "output_conflict":self.output_conflict,
            "active_action":None if self.active is None else self.active["action"],
            "controller_connected":time.monotonic()-self.policy.manual_time<2.0,
        }
        m=String()
        m.data=json.dumps(data,ensure_ascii=False)
        self.statepub.publish(m)

    def on_manual(self,m):
        vals=(m.twist.linear.x,m.twist.angular.z)
        if not all(finite(x) for x in vals) or abs(vals[0])>0.52 or abs(vals[1])>2.0:
            self.manual=(0.,0.);return
        self.manual=(float(vals[0]),float(vals[1]))
        self.policy.manual_cmd_time=time.monotonic()

    def on_joy(self,m):
        now=time.monotonic()
        buttons=m.buttons
        pressed=(len(buttons)>5 and (buttons[4]!=0 or buttons[5]!=0))
        overridden=self.policy.on_joy(pressed,now)
        if overridden:
            self.finish(False,"Joystick override; automatic request cancelled")
            self.publish_zero()
        if not pressed:
            self.manual=(0.,0.)
            self.policy.manual_cmd_time=-float("inf")

    def on_scan(self,m):
        if len(m.ranges)>0 and m.angle_increment!=0 and any(
            finite(x) and m.range_min<=x<=m.range_max for x in m.ranges
        ):
            self.scan=m
            self.scan_at=time.monotonic()

    def on_battery(self,m):
        self.battery=m
        self.battery_at=time.monotonic()

    def battery_fields(self,now):
        m=self.battery
        if m is None or now-self.battery_at>10 or not math.isfinite(m.percentage):
            return {"battery_percent":None,"battery_charging":None,"battery_current_a":None}
        current=round(float(m.current),2) if math.isfinite(m.current) else None
        # Create3 reports power_supply_status=UNKNOWN on the dock; positive
        # current is the reliable charging signal.
        charging=m.power_supply_status==BatteryState.POWER_SUPPLY_STATUS_CHARGING or (current is not None and current>0.05)
        return {"battery_percent":round(float(m.percentage)*100,1),"battery_charging":bool(charging),"battery_current_a":current}

    def on_hazard(self,m):
        # 2026-11-13: Create3 bumper (type 1 = BUMP). Currently not published on this robot; ready if enabled.
        if any(getattr(d,"type",None)==1 for d in m.detections):self.bump_at=time.monotonic()

    def on_wheel(self,m):
        # 2026-11-13: wheel motor current, logged per distance segment to calibrate contact (stall) detection.
        self.wheel_ma=(int(m.current_ma_left),int(m.current_ma_right));self.wheel_at=time.monotonic()
        if self.active and self.active.get("action")=="auto_distance":
            self.seg_peak_ma=max(self.seg_peak_ma,abs(self.wheel_ma[0]),abs(self.wheel_ma[1]))

    def on_dock(self,m):
        self.docked=bool(m.is_docked)
        self.dock_visible=bool(m.dock_visible)
        self.dock_at=time.monotonic()

    def on_odom(self,m):
        q=m.pose.pose.orientation
        y=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        x=m.pose.pose.position.x
        z=m.pose.pose.position.y
        if not all(finite(a) for a in (y,x,z)):return
        if self.active is not None and self.active["action"] in ("turn_angle","auto_survey"):
            last=self.active["last_yaw"]
            self.active["turned"]+=angle_delta(y,last)
            self.active["last_yaw"]=y
        self.yaw=y
        self.pos=(float(x),float(z))
        self.odom_at=time.monotonic()

    def scan_fresh(self):
        return self.scan is not None and time.monotonic()-self.scan_at < SENSOR_TTL

    def odom_fresh(self):
        return self.pos is not None and self.yaw is not None and time.monotonic()-self.odom_at<SENSOR_TTL

    def sensor_safe(self,action,require_odom=False):
        # No arbitrary GUI lock: real dock and obstacle conditions gate movement.
        if self.docked is True and time.monotonic()-self.dock_at<2.0:
            return False,"TurtleBot4가 충전 도크에 결합되어 있습니다. 언도킹 후 주행하세요."
        if not self.scan_fresh():
            return False,"LiDAR 데이터가 끊겨 주행을 중지했습니다."
        if not lidar_safe(self.scan,action):
            d=body_gap(self.scan,action if action in ("forward","back") else "left")
            if action=="forward":limit=STOP_GAP;label="전방"
            elif action=="back":limit=STOP_GAP;label="후방"
            else:limit=TURN_GAP;label="회전 경로(360°)"
            if d is None:
                return False,"LiDAR "+label+" 거리 정보가 없어 주행을 중지했습니다."
            return False,f"LiDAR {label} 장애물: 몸체와 {max(d,0):.2f}m (안전여유 {limit:.2f}m 이하) 때문에 정지했습니다."
        if require_odom and not self.odom_fresh():
            return False,"오도메트리 데이터가 끊겨 주행을 중지했습니다."
        return True,"ok"

    def start_undock(self,addr,req_id):
        now=time.monotonic()
        if self.active:
            return False,"다른 동작이 진행 중입니다."
        if now-self.dock_at>=2.0 or self.docked is None:
            return False,"충전 도크 센서 상태가 최신이 아닙니다."
        if self.docked is False:
            return False,"이미 언도킹된 상태입니다."
        if not self.scan_fresh() or not self.odom_fresh():
            return False,"LiDAR 또는 오도메트리 데이터가 끊겼습니다."
        if not self.undock_client.server_is_ready():
            return False,"Create3 언도킹 액션 서버를 사용할 수 없습니다."
        self.undock_goal=None
        self.active={"mode":"chat","action":"undock","id":req_id,"addr":addr,
                     "started":now,"deadline":now+42.0}
        try:
            future=self.undock_client.send_goal_async(Undock.Goal())
            future.add_done_callback(lambda f:self.on_undock_accepted(f,req_id))
        except Exception as exc:
            self.active=None
            return False,"언도킹 요청 오류: "+str(exc)
        return True,"Create3 기본 언도킹 동작 시작 요청"

    def start_dock(self,addr,req_id):
        now=time.monotonic()
        if self.active:return False,"다른 동작이 진행 중입니다."
        if now-self.dock_at>=2.0 or self.docked is None:return False,"충전 도크 센서 상태가 최신이 아닙니다."
        if self.docked is True:return False,"이미 도킹된 상태입니다."
        if not self.dock_visible:return False,"도크가 보이지 않습니다. 도크 정면 1m 이내로 이동한 뒤 다시 시도하세요."
        if not self.scan_fresh() or not self.odom_fresh():return False,"LiDAR 또는 오도메트리 데이터가 끊겼습니다."
        if not self.dock_client.server_is_ready():return False,"Create3 도킹 액션 서버를 사용할 수 없습니다."
        self.undock_goal=None
        self.active={"mode":"chat","action":"dock","id":req_id,"addr":addr,"started":now,"deadline":now+90.0}
        try:
            future=self.dock_client.send_goal_async(Dock.Goal())
            future.add_done_callback(lambda f:self.on_undock_accepted(f,req_id))
        except Exception as exc:
            self.active=None
            return False,"도킹 요청 오류: "+str(exc)
        return True,"Create3 기본 도킹 동작 시작 요청"

    def on_undock_accepted(self,future,req_id):
        try:
            handle=future.result()
            if handle is None or not handle.accepted:
                if self.active and self.active.get("id")==req_id:
                    self.finish(False,"Create3가 언도킹을 거부했습니다.")
                return
            if self.active is None or self.active.get("id")!=req_id:
                handle.cancel_goal_async()
                return
            self.undock_goal=handle
            result=handle.get_result_async()
            result.add_done_callback(lambda f:self.on_undock_finished(f,req_id))
        except Exception as exc:
            if self.active and self.active.get("id")==req_id:
                self.finish(False,"언도킹 수락 확인 실패: "+str(exc))

    def on_undock_finished(self,future,req_id):
        if self.active is None or self.active.get("id")!=req_id:
            return
        try:
            outcome=future.result()
            want_docked=self.active.get("action")=="dock"
            succeeded=(outcome.status==GoalStatus.STATUS_SUCCEEDED
                       and outcome.result is not None
                       and bool(outcome.result.is_docked)==want_docked)
            label="도킹" if want_docked else "언도킹"
            if succeeded:
                self.finish(True,"Create3 "+label+" 완료")
            else:
                self.finish(False,"Create3 "+label+" 실패 또는 취소 (status="+str(outcome.status)+")")
        except Exception as exc:
            self.finish(False,"언도킹 결과 수신 오류: "+str(exc))

    def finish(self,ok,reason):
        seg=self.active
        self.active=None
        if seg is not None and seg.get("action") in ("undock","dock"):
            goal=self.undock_goal
            self.undock_goal=None
            if goal is not None and not ok:
                try:goal.cancel_goal_async()
                except Exception as exc:
                    self.get_logger().error("Undock cancellation failed: "+str(exc))
        self.publish_zero()
        if seg is not None and seg.get("addr") is not None:
            self.send(seg["addr"],{**({"peak_wheel_ma":self.seg_peak_ma} if seg.get("action")=="auto_distance" else {}),"id":seg["id"],"action":seg["action"],
                "mode":seg["mode"],"ok":bool(ok),
                "status":"done" if ok else "blocked","message":reason})

    def start_motion(self,action,speed,duration,addr,id):
        if not finite(duration) or not 0.05<float(duration)<=MAX_CHAT_DURATION:
            return False,"chat duration must be 0.05-3 seconds"
        if self.active:return False,"another command active"
        ok,why=self.sensor_safe(action)
        if not ok:return False,why
        lin,ang=clamp_chat(action,speed)
        now=time.monotonic()
        self.active={"mode":"chat","action":action,"id":id,"addr":addr,
            "linear":lin,"angular":ang,"started":now,"deadline":now+float(duration)}
        return True,"bounded chat motion accepted"

    def start_turn(self,direction,angle,addr,id,auto=False):
        if direction not in ("left","right"):return False,"invalid direction"
        if not finite(angle) or not 1<=float(angle)<=180:return False,"angle must be 1-180 degrees"
        if self.active:return False,"another command active"
        ok,why=self.sensor_safe(direction,True)
        if not ok:return False,why
        now=time.monotonic()
        goal=math.radians(float(angle))*(1 if direction=="left" else -1)
        self.active={"mode":"auto" if auto else "chat",
            "action":"auto_survey" if auto else "turn_angle",
            "id":id,"addr":addr,"goal":goal,"turned":0.0,"last_yaw":self.yaw,
            "started":now,"deadline":now+min(18.0,float(angle)/11.0+5.0)}
        return True,"odometry-feedback rotation accepted"

    def start_distance(self,distance,addr,id,mode="auto"):
        # 2026-11-10: signed distance (negative = reverse) also for chat ("move_distance").
        # chat move_distance may cover up to 3 m in one go (LiDAR footprint + odometry checked every tick).
        cap=MAX_CHAT_DISTANCE_M if mode=="chat" else MAX_LOCAL_AUTO_METERS
        if not finite(distance) or not 0.10<=abs(float(distance))<=cap:
            return False,f"distance must be 0.10-{cap} meters per segment"
        if self.active:return False,"another command active"
        direction="forward" if float(distance)>0 else "back"
        ok,why=self.sensor_safe(direction,True)
        if not ok:return False,why
        now=time.monotonic()
        self.seg_peak_ma=0
        self.active={"mode":mode,"action":"auto_distance","id":id,"addr":addr,"dir":direction,
            "distance":abs(float(distance)),"origin":self.pos,"heading":self.yaw,
            "started":now,"deadline":now+min(80.,abs(float(distance))/0.045+6.)}
        return True,"bounded LiDAR-guarded relative navigation accepted"

    def handle_packet(self,payload,addr):
        if addr[0] not in NANO_IPS and not self.nano_peer.allows(addr[0]):
            return
        try:
            obj=json.loads(payload.decode("utf-8"))
            if not isinstance(obj,dict):raise ValueError("expected object")
        except (ValueError,UnicodeError):
            self.send(addr,{"ok":False,"status":"error","message":"invalid JSON"})
            return
        req_id=str(obj.get("id") or uuid.uuid4().hex[:8])[:48]
        action=str(obj.get("action","")).strip().lower()
        now=time.monotonic()
        if action=="events":
            n=max(1,min(50,int(obj.get("n",10)) if str(obj.get("n",10)).isdigit() else 10))
            self.send(addr,{"ok":True,"id":req_id,"action":"events","status":"done","events":list(self.events)[-n:]})
            return
        if action!="status":self.log_event("request",{**obj,"id":req_id,"action":action})
        if action=="status":
            self.send(addr,{"ok":True,"id":req_id,"status":"done",
                "mode":self.policy.mode,"active":None if not self.active else self.active["action"],
                "controller_connected":now-self.policy.manual_time<2,
                "scan_fresh":self.scan_fresh(),"odom_fresh":self.odom_fresh(),
                "nav2_semantic_ready":False,"output_conflict":self.output_conflict,
                "dock_visible":self.dock_visible if now-self.dock_at<2 else None,
                "pose_odom":[round(self.pos[0],3),round(self.pos[1],3),round(self.yaw,4)] if self.pos is not None and self.yaw is not None and self.odom_fresh() else None,
                "manual_button":self.policy.manual_pressed,
                "wheel_current_ma":list(self.wheel_ma) if self.wheel_ma is not None and now-self.wheel_at<1.0 else None,
                "bump_recent_s":round(now-self.bump_at,1) if now-self.bump_at<30 else None,
                "manual_input_fresh":now-self.policy.manual_cmd_time<MANUAL_TTL,
                "manual_inhibited":self.policy.inhibit_manual,
                "is_docked":self.docked if now-self.dock_at<2 else None,
                "front_distance_m":round(nearest(self.scan,0,32),3)
                    if self.scan_fresh() and nearest(self.scan,0,32) is not None else None,
                "rear_distance_m":round(nearest(self.scan,180,35),3)
                    if self.scan_fresh() and nearest(self.scan,180,35) is not None else None,
                "forward_clear":self.scan_fresh() and lidar_safe(self.scan,"forward"),
                "back_clear":self.scan_fresh() and lidar_safe(self.scan,"back"),
                "turn_clear":self.scan_fresh() and lidar_safe(self.scan,"left"),
                **({k:(round(min(v,12.0),3) if v is not None else None) for k,v in (("front_gap_m",body_gap(self.scan,"forward")),("rear_gap_m",body_gap(self.scan,"back")),("turn_gap_m",body_gap(self.scan,"left")))} if self.scan_fresh() else {}),
                **self.battery_fields(now)})
            return
        if action=="stop":
            self.policy.stop()
            self.finish(False,"user stop")
            self.send(addr,{"ok":True,"id":req_id,"action":"stop","status":"done",
                "mode":self.policy.mode,"message":"automatic motion cancelled; joystick selected"})
            return
        if action=="halt":
            # A bounded chat step stops without losing the explicitly
            # selected chat mode; emergency stop resets to joystick.
            self.finish(False,"segment halted")
            self.send(addr,{"ok":True,"id":req_id,"action":"halt","status":"done",
                "mode":self.policy.mode,"message":"segment stopped"})
            return
        if action=="select_mode":
            if self.output_conflict:
                self.send(addr,{"ok":False,"id":req_id,"action":action,
                   "status":"blocked","message":"duplicate /cmd_vel publishers; stock joystick only"})
                return
            requested=str(obj.get("mode","")).lower()
            ok,reason=self.policy.select(requested,now)
            if ok:
                self.finish(False,"mode switched")
            self.send(addr,{"ok":ok,"id":req_id,"action":action,
                "status":"done" if ok else "blocked","mode":self.policy.mode,"message":reason})
            return

        ischat=action in ("forward","back","left","right","turn_angle","undock","dock","move_distance")
        isauto=action in ("auto_distance","auto_survey","auto_nav_goal")
        expected="chat" if ischat else "auto" if isauto else None
        if expected is None:
            self.send(addr,{"ok":False,"id":req_id,"action":action,
                "status":"rejected","message":"unsupported action (legacy dock/undock disabled)"})
            return
        if self.output_conflict:
            self.send(addr,{"ok":False,"id":req_id,"action":action,
               "status":"blocked","message":"motor output conflict; automatic commands disabled"})
            return
        # A valid chat/auto request implicitly selects its mode.
        # The physical joystick always has priority, and its button cancels
        # the active segment. The GUI needs no separate arming step.
        if self.policy.mode!=expected or self.policy.cancelled:
            ok,reason=self.policy.select(expected,now)
            if not ok:
                self.send(addr,{"ok":False,"id":req_id,"action":action,
                    "status":"blocked","message":reason})
                return
            if self.active and self.active.get("mode")!=expected:
                self.finish(False,"mode changed")
        if not self.policy.autonomous_allowed(now,expected):
            self.send(addr,{"ok":False,"id":req_id,"action":action,
                "status":"blocked","message":"release the joystick and retry"})
            return
        if action=="auto_nav_goal":
            self.send(addr,{"ok":False,"id":req_id,"action":action,
                "status":"blocked","message":"semantic Nav2 goals unavailable: map/TF/calibration not validated"})
            return
        if action=="undock":
            ok,msg=self.start_undock(addr,req_id)
        elif action=="dock":
            ok,msg=self.start_dock(addr,req_id)
        elif action=="move_distance":
            ok,msg=self.start_distance(obj.get("distance_m"),addr,req_id,mode="chat")
        elif action in ("forward","back","left","right"):
            ok,msg=self.start_motion(action,obj.get("speed","slow"),obj.get("duration",0.5),addr,req_id)
        elif action=="turn_angle":
            ok,msg=self.start_turn(str(obj.get("direction","")).lower(),
                                    obj.get("angle_deg"),addr,req_id)
        elif action=="auto_distance":
            ok,msg=self.start_distance(obj.get("distance_m"),addr,req_id)
        else:
            ok,msg=self.start_turn(str(obj.get("direction","left")).lower(),
                                    obj.get("angle_deg",90.0),addr,req_id,True)
        self.send(addr,{"ok":ok,"id":req_id,"action":action,
            "status":"started" if ok else "blocked","mode":self.policy.mode,"message":msg})

    def tick(self):
        now=time.monotonic()
        self.refresh_output_conflict()
        for _ in range(8):
            try:data,addr=self.sock.recvfrom(4096)
            except BlockingIOError:break
            self.handle_packet(data,addr)
        if self.output_conflict:
            if self.active and self.active.get("action") in ("undock","dock"):
                self.finish(False,"다른 모터 발행자 감지로 도킹/언도킹 취소")
            else:
                self.active=None
            self.policy.mode="joystick"
            return
        if self.active and self.active.get("action") in ("undock","dock"):
            # The Create3 action itself controls the base while (un)docking.
            # Do not send periodic zero /cmd_vel that would fight that action.
            if self.policy.mode!="chat" or self.policy.manual_pressed:
                self.finish(False,"수동 조이스틱 우선권: 언도킹 취소")
            # 2026-11-13 (user approved): Create3 runs its own (un)dock motion; a single late LiDAR scan during it
            # is not a fault. Allow up to DOCK_SENSOR_TTL before cancelling.
            elif (self.scan is None or time.monotonic()-self.scan_at>DOCK_SENSOR_TTL or
                  self.pos is None or time.monotonic()-self.odom_at>DOCK_SENSOR_TTL):
                self.finish(False,"센서 통신 중단: 언도킹 취소")
            elif now>=self.active["deadline"]:
                self.finish(False,"도킹/언도킹 제한시간 초과: 취소 요청")
            return
        if self.policy.manual_allowed(now):
            self.publish(*self.manual)
            return
        if self.policy.mode=="joystick" or not self.active:
            self.publish_zero()
            return

        seg=self.active
        if seg["mode"]!=self.policy.mode or self.policy.manual_pressed:
            self.finish(False,"manual takeover or mode changed")
            return
        if now>=seg["deadline"]:
            if seg["action"] in ("turn_angle","auto_survey","auto_distance"):
                self.finish(False,"movement deadline reached before odometry goal")
            else:self.finish(True,"time-bounded motion complete")
            return
        action=seg["action"]
        if action in ("forward","back","left","right"):
            ok,why=self.sensor_safe(action)
            if not ok:self.finish(False,why);return
            self.publish(seg["linear"],seg["angular"])
        elif action in ("turn_angle","auto_survey"):
            if not self.odom_fresh():
                self.finish(False,"odometry stale");return
            remaining=seg["goal"]-seg["turned"]
            if abs(remaining)<=math.radians(2):
                self.finish(True,"angle reached (2 deg tolerance)");return
            direction="left" if remaining>=0 else "right"
            ok,why=self.sensor_safe(direction,True)
            if not ok:self.finish(False,why);return
            speed=math.copysign(min(0.27,max(0.055,abs(remaining)*0.9)),remaining)
            self.publish(0.0,speed)
        elif action=="auto_distance":
            sign=-1.0 if seg.get("dir")=="back" else 1.0
            ok,why=self.sensor_safe(seg.get("dir","forward"),True)
            if not ok:self.finish(False,why);return
            if time.monotonic()-self.bump_at<1.0 and seg.get("dir")!="back":
                self.finish(False,"범퍼 접촉 (LiDAR에 안 보이는 낮은 장애물): 정지");return
            dx=self.pos[0]-seg["origin"][0]
            dy=self.pos[1]-seg["origin"][1]
            traveled=sign*(dx*math.cos(seg["heading"])+dy*math.sin(seg["heading"]))
            cross=abs(-dx*math.sin(seg["heading"])+dy*math.cos(seg["heading"]))
            if cross>0.14:self.finish(False,"path deviated; stop");return
            remain=seg["distance"]-traveled
            if remain<=0.025:self.finish(True,"local distance completed");return
            head_error=angle_delta(seg["heading"],self.yaw)
            if abs(head_error)>0.20:self.finish(False,"heading drift; stop");return
            yaw_rate=max(-0.12,min(0.12,head_error*1.2))
            # 2026-11-13 (user approved): up to 0.18 m/s in the open, old 0.085 m/s cap within 0.5 m of an obstacle
            # in the travel direction; stop gaps (lidar_safe) unchanged.
            g=body_gap(self.scan,"back" if sign<0 else "forward")
            vmax=AUTO_FAST_MPS if (g is not None and g>AUTO_SLOW_GAP_M) else 0.085
            speed=min(vmax,max(0.045,remain*0.45))
            self.publish(sign*speed,yaw_rate)
        else:
            self.finish(False,"invalid active action")

    def destroy_node(self):
        # A SIGTERM may already have invalidated the ROS context. Never
        # attempt to publish through an invalid rclpy context on shutdown.
        if rclpy.ok():
            try:
                self.publish_zero()
            except Exception as exc:
                self.get_logger().warning("shutdown zero publish failed: "+str(exc))
        self.sock.close()
        super().destroy_node()

DOCK_SENSOR_TTL=5.0;   # 2026-11-13 (user approved): LiDAR motor restarts ~2.3 s after undock begins
AUTO_FAST_MPS=0.085;AUTO_SLOW_GAP_M=0.5   # 2026-11-13: 0.18 too loud (user) -> original 0.085

def main():
    rclpy.init()
    node=Gateway()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=="__main__":
    main()
