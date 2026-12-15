#!/usr/bin/env python3
"""Keep RPLidar scans available for TurtleBot safety after sensor restart.

This node is not a motor-velocity publisher. The only request it may send is
std_srvs/Empty to /start_motor (RPLidar sensor spinning, NOT robot drive).
2026-11-10: if the rplidar driver process itself died (e.g. "Cannot start scan: 80008000"
after the docked power-saver restart), relaunch the stock driver
(turtlebot4_bringup rplidar.launch.py, sensor only) instead of waiting for a service that no longer exists.
"""
import subprocess
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty

class LidarWatch(Node):
    def __init__(self):
        super().__init__("turtlebot4_lidar_safety_autoheal")
        self.started=time.monotonic()
        self.last_scan=-1e7
        self.last_attempt=-1e7
        self.pending=None
        self.pending_at=0.0
        self.messages=0
        self.child=None
        self.motor_tries=0
        self.create_subscription(LaserScan,"/scan",self.on_scan,qos_profile_sensor_data)
        self.motor=self.create_client(Empty,"/start_motor")
        self.create_timer(5.0,self.check);self.create_timer(1.0,self._first_check)

    def _first_check(self):
        # run one check ~1 s after start (instead of waiting for the 5 s timer)
        if getattr(self,"_first_done",False):return
        self._first_done=True
        if not self.driver_pids() and time.monotonic()-self.last_scan>=12:
            self.last_attempt=time.monotonic();self.respawn_driver()

    def on_scan(self,msg):
        self.last_scan=time.monotonic();self.motor_tries=0
        self.messages+=1

    def check(self):
        now=time.monotonic()
        if now-self.last_scan<12:
            return
        # 2026-11-12: the 45 s start-up grace only matters while some driver is starting; with no driver at all
        # relaunch immediately (no reason to wait).
        if now-self.started<45 and self.driver_pids():
            return
        # 2026-11-12: a turtlebot4.service restart started a second rplidar driver next to ours; both fought for
        # /dev/RPLIDAR (no scans, start_motor "acknowledged" forever). Duplicate drivers, or two start_motor tries
        # that did not bring scans back -> SIGKILL every rplidar driver; the next check relaunches exactly one.
        pids=self.driver_pids()
        if len(pids)>1 or (self.motor_tries>=2 and pids):
            self.get_logger().error("RPLidar stale with %d driver(s) after %d start_motor tries; killing %s for a clean relaunch"%(len(pids),self.motor_tries,pids))
            for pid in pids:subprocess.run(["kill","-9",str(pid)])
            self.child=None;self.motor_tries=0;self.pending=None;self.last_attempt=now-25;return
        if now-self.last_attempt<(150 if self.driver_alive() else 30):
            return
        if self.pending is not None and not self.pending.done():
            if now-self.pending_at<20 and self.driver_alive():
                return
            self.pending.cancel();self.pending=None      # 2026-11-11: driver died mid-call -> never answered
        if not self.driver_alive():
            self.last_attempt=now;self.respawn_driver();return
        if not self.motor.service_is_ready():
            self.last_attempt=now
            if self.driver_alive():
                self.get_logger().warning("RPLidar start_motor not available; no command sent")
            else:
                self.respawn_driver()
            return
        self.last_attempt=now
        self.get_logger().warning("RPLidar scan stale >12s; requesting sensor-only /start_motor")
        self.pending=self.motor.call_async(Empty.Request());self.pending_at=now;self.motor_tries+=1
        self.pending.add_done_callback(self.on_result)

    def driver_pids(self):
        out=subprocess.run(["pgrep","-f","rplidar_ros/rplidar_composition"],capture_output=True,text=True).stdout
        return [int(x) for x in out.split()]

    def driver_alive(self):
        if self.child is not None and self.child.poll() is None:return True
        return subprocess.run(["pgrep","-f","rplidar_ros/rplidar_composition"],stdout=subprocess.DEVNULL).returncode==0

    def respawn_driver(self):
        self.get_logger().error("RPLidar driver process is gone; relaunching stock turtlebot4_bringup rplidar.launch.py")
        log=open("/home/ubuntu/control_mode_runtime/rplidar_respawn.log","a")
        self.child=subprocess.Popen(["bash","-lc","source /opt/ros/jazzy/setup.bash && exec ros2 launch turtlebot4_bringup rplidar.launch.py"],
                                    stdout=log,stderr=subprocess.STDOUT,start_new_session=True)

    def on_result(self,f):
        try:
            f.result()
            self.get_logger().info("RPLidar sensor motor start acknowledged")
        except Exception as exc:
            self.get_logger().error("RPLidar start_motor failed: "+repr(exc))

def main():
    rclpy.init()
    node=LidarWatch()
    try:
        if "--probe" in sys.argv:
            until=time.monotonic()+5.0
            while time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=0.2)
            print("LIDAR_READONLY_PROBE messages=",node.messages,
                  "age=",round(time.monotonic()-node.last_scan,2)
                   if node.messages else None,flush=True)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=="__main__":
    main()
