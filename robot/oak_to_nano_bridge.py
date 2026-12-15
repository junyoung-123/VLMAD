#!/usr/bin/env python3
"""Read-only OAK compressed images + Create3 battery -> Nano existing TCP receiver. No motor topics."""
import os, socket, struct, pickle, threading, time
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, BatteryState, LaserScan

HOST=os.getenv("NANO_STREAM_HOST","198.51.100.11")
PORT=5578
class Relay(Node):
    def __init__(self):
        super().__init__("oak_to_nano_bridge")
        self.latest={}
        self.lock=threading.Lock()
        self.count=0
        self.create_subscription(CompressedImage,"/oakd/rgb/preview/image_raw/compressed",lambda m:self.take("rgb",m),qos_profile_sensor_data)
        self.create_subscription(CompressedImage,"/oakd/left/image_raw/compressed",lambda m:self.take("left",m),qos_profile_sensor_data)
        self.create_subscription(CompressedImage,"/oakd/right/image_raw/compressed",lambda m:self.take("right",m),qos_profile_sensor_data)
        # Read-only battery telemetry for the Nano display (2026-11-10).
        self.battery=None
        self.create_subscription(BatteryState,"/battery_state",self.take_battery,qos_profile_sensor_data)
        # Read-only LiDAR scan for Nano camera+LiDAR fusion (2026-11-10), same stream as camera/battery.
        self.scan=None
        self.create_subscription(LaserScan,"/scan",self.take_scan,qos_profile_sensor_data)
        threading.Thread(target=self.send_loop,daemon=True).start()
    def take_battery(self,msg):
        with self.lock: self.battery=(msg,time.monotonic())
    def battery_payload(self,now):
        with self.lock: rec=self.battery
        fresh=rec is not None and now-rec[1]<=10
        m=rec[0] if fresh else None
        num=lambda x,k=1:round(float(x)*k,2) if x is not None and x==x else None
        return {"kind":"battery","percent":num(m.percentage,100) if m else None,
                "current_a":num(m.current) if m else None,"voltage_v":num(m.voltage) if m else None,
                "power_supply_status":int(m.power_supply_status) if m else None,
                "age_s":round(now-rec[1],1) if rec else None}
    def take_scan(self,msg):
        import array
        r=array.array('f',msg.ranges).tobytes()
        with self.lock: self.scan=({"kind":"scan","frame_id":msg.header.frame_id,
            "stamp":msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,"angle_min":float(msg.angle_min),
            "angle_increment":float(msg.angle_increment),"range_min":float(msg.range_min),
            "range_max":float(msg.range_max),"ranges_f32":r},time.monotonic())
    def take(self,kind,msg):
        with self.lock: self.latest[kind]=(bytes(msg.data),time.monotonic())
    def send_loop(self):
        while rclpy.ok():
            try:
                with socket.create_connection((HOST,PORT),timeout=4) as sock:
                    sock.settimeout(5)
                    self.get_logger().info("Connected Nano video receiver %s:%s"%(HOST,PORT))
                    last={}
                    battery_sent=0.0
                    while rclpy.ok():
                        with self.lock: frames=dict(self.latest)
                        now=time.monotonic()
                        for kind in ("rgb","left","right"):
                            val=frames.get(kind)
                            if not val or now-val[1]>2 or last.get(kind)==val[1]:continue
                            last[kind]=val[1]
                            payload= {"kind":"camera","rgb_jpeg":val[0]} if kind=="rgb" else {"kind":"stereo","left_jpeg":val[0],"right_jpeg":frames["right"][0]} if kind=="left" and frames.get("right") and now-frames["right"][1]<2 else None
                            if payload is not None:
                                data=pickle.dumps(payload,protocol=4)
                                sock.sendall(struct.pack("!Q",len(data))+data)
                                self.count+=1
                        with self.lock: sc=self.scan
                        if sc and now-sc[1]<=1.0 and last.get("scan")!=sc[1]:
                            last["scan"]=sc[1]
                            data=pickle.dumps(dict(sc[0],age_s=round(now-sc[1],3)),protocol=4)
                            sock.sendall(struct.pack("!Q",len(data))+data)
                        if now-battery_sent>=1.0:
                            battery_sent=now
                            data=pickle.dumps(self.battery_payload(now),protocol=4)
                            sock.sendall(struct.pack("!Q",len(data))+data)
                        if self.count and self.count%250==0:
                            self.get_logger().info("frames_sent=%s"%self.count)
                            self.count+=1
                        time.sleep(.15)
            except Exception as e:
                self.get_logger().warning("Nano camera connection retry: %s"%e)
                time.sleep(2)
def main():
    rclpy.init()
    n=Relay()
    try:rclpy.spin(n)
    finally:n.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
