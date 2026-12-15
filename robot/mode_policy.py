"""Pure mode-selection and watchdog rules for TurtleBot motor routing.

No ROS imports; deterministic unit tests can exercise safety transitions.
"""
import math
from dataclasses import dataclass, field

MODES = ("joystick", "chat", "auto")
MAX_CHAT_DURATION = 3.0
MAX_LOCAL_AUTO_METERS = 0.75
COMMAND_TTL = 0.20
MANUAL_TTL = 0.20
SENSOR_TTL = 0.45


def finite(v):
    try: return math.isfinite(float(v))
    except (ValueError, TypeError): return False


def finite_speed(linear,angular):
    return finite(linear) and finite(angular) and abs(float(linear))<=0.25 and abs(float(angular))<=0.42


def clamp_chat(action, requested_speed="slow"):
    if action not in ("forward","back","left","right"):
        raise ValueError("unrecognized direction")
    # Fast is deliberately reduced from the old experimental 0.5 m/s and 1.9 rad/s.
    p={"slow":(0.10,0.22),"fast":(0.16,0.32)}[requested_speed if requested_speed in ("slow","fast") else "slow"]
    if action=="forward":return (p[0],0.0)
    if action=="back":return (-p[0],0.0)
    if action=="left":return (0.0,p[1])
    return (0.0,-p[1])


# TurtleBot4 TF base_link->rplidar_link yaw is +90 deg (measured with tf2_echo 2026-11-10).
LIDAR_YAW_DEG=90.0


def nearest(scan,center_deg,half_deg):
    """Return minimum valid range for an angular sector; unknown is unsafe."""
    if scan is None:return None
    best=float("inf")
    for i,r in enumerate(scan.ranges):
        if not finite(r) or float(r)<scan.range_min or float(r)>scan.range_max: continue
        # LaserScan angles are in rplidar_link; convert to base_link (robot front = 0 deg).
        a=math.degrees(scan.angle_min+i*scan.angle_increment)+LIDAR_YAW_DEG
        diff=(a-center_deg+180)%360-180
        if abs(diff)<=half_deg:best=min(best,float(r))
    return best if math.isfinite(best) else None


# Footprint-based clearance (2026-11-10): TurtleBot4 top plate diameter 342 mm -> radius 0.171 m.
# base_link->rplidar_link x=-0.040. Margins cover 0.16 m/s x 0.45 s sensor TTL + braking/noise.
ROBOT_RADIUS=0.171
LIDAR_X=-0.040
SIDE_MARGIN=0.02
STOP_GAP=0.10    # forward/back: min free distance in front of / behind the body edge
TURN_GAP=0.05    # in-place turn: min free distance around the whole body (360 deg)


def scan_points(scan):
    """Valid LaserScan returns as (x,y) in base_link."""
    if scan is None:return []
    pts=[]
    for i,r in enumerate(scan.ranges):
        if not finite(r) or float(r)<scan.range_min or float(r)>scan.range_max: continue
        a=scan.angle_min+i*scan.angle_increment+math.radians(LIDAR_YAW_DEG)
        pts.append((float(r)*math.cos(a)+LIDAR_X,float(r)*math.sin(a)))
    return pts


def body_gap(scan,action):
    """Free distance (m) between the robot body and the nearest return on its swept path.
    inf = nothing on the path; None = no valid LiDAR data (unsafe)."""
    pts=scan_points(scan)
    if not pts:return None
    R=ROBOT_RADIUS;best=float("inf")
    for x,y in pts:
        if action in ("forward","back"):
            if abs(y)>R+SIDE_MARGIN:continue
            edge=math.sqrt(max(0.0,R*R-y*y))
            along=x if action=="forward" else -x
            if along<=0:continue
            best=min(best,along-edge)
        else:
            best=min(best,math.hypot(x,y)-R)
    return best


def lidar_safe(scan,action):
    if action not in ("forward","back","left","right"):return False
    g=body_gap(scan,action)
    if g is None:return False
    return g>(STOP_GAP if action in ("forward","back") else TURN_GAP)


def angle_delta(a,b):
    return (a-b+math.pi)%(2*math.pi)-math.pi


@dataclass
class ModePolicy:
    mode:str="joystick"
    manual_pressed:bool=False
    inhibit_manual:bool=False
    manual_time:float=float("-inf")
    manual_cmd_time:float=float("-inf")
    selected_at:float=0.0
    cancelled:bool=False

    def select(self,requested,now):
        if requested not in MODES:return False,"invalid mode"
        if requested!="joystick" and self.manual_pressed:
            return False,"release joystick L1/R1 before changing control mode"
        self.mode=requested
        self.selected_at=now
        self.cancelled=False
        return True,requested

    def on_joy(self,pressed,now):
        # 2026-11-12: a connected DS4 streams /joy at ~18 Hz even when idle. Only a held L1/R1
        # (and the release edge) counts as manual activity, so an idle controller no longer blocks chat/auto.
        was=self.manual_pressed
        self.manual_pressed=bool(pressed)
        if pressed or was:
            self.manual_time=now
        if not pressed:
            self.inhibit_manual=False
        if pressed and self.mode!="joystick":
            self.mode="joystick"
            self.cancelled=True
            return True
        return False

    def stop(self):
        self.mode="joystick"
        self.cancelled=True
        self.inhibit_manual=True

    def manual_allowed(self,now):
        return (
            self.mode=="joystick" and self.manual_pressed and not self.inhibit_manual
            and now-self.manual_time <= MANUAL_TTL
            and now-self.manual_cmd_time <= MANUAL_TTL
        )

    def autonomous_allowed(self,now,mode):
        return (
            self.mode==mode and not self.manual_pressed and not self.cancelled
            and now-self.manual_time >= 0.15
        )
