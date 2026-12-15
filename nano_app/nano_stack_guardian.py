#!/usr/bin/env python3
"""Nano boot/runtime guardian for TurtleBot camera, VFM, VLM and gateway.

Never sends driving, docking or mode-selection commands.
Never restarts the display, ROS motor publisher or robot network.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time
import urllib.request

from robot_endpoint import DEFAULT_IP, STATE, _ip, _record, probe_status, probe_lan_broadcast

HERE=Path(__file__).resolve().parent
DATA=HERE/"data"
HEALTH=DATA/"nano_stack_health.json"
SERVICES=("nano-live.service","nano-vlm.service","nano-semantic-vfm.service")
ROBOT_NAMES=("turtlebot4.local",)
KNOWN_IPS=("198.51.100.3","192.0.2.10","192.0.2.99")
WIFI_DEVICE="wlP1p1s0"
INTERVAL=15.0
# Robot host-key fingerprint previously verified at both configured Wi-Fi IPs.
# IP discovery must never select a different company's robot sharing the LAN.
TRUSTED_ROBOT_ED25519="SHA256:P2rMsKzoIV+vsYEUViVNEFf9H8ORHn+qYbEhaTciyi4"
verified_hosts={}

def shell(argv,timeout=3.0):
    try:
        p=subprocess.run(argv,capture_output=True,text=True,timeout=timeout,check=False)
        return p.returncode,p.stdout.strip(),p.stderr.strip()
    except (OSError,subprocess.TimeoutExpired) as exc:
        return 255,"",type(exc).__name__

def age(path):
    try:
        return round(max(0.0,time.time()-path.stat().st_mtime),1)
    except OSError:
        return None

def atomic_json(path,record):
    path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_suffix(".json.tmp")
    temp.write_text(json.dumps(record,ensure_ascii=False,sort_keys=True)+"\n")
    os.replace(temp,path)

def checked_addresses():
    """Known TurtleBot endpoints plus the robot's local mDNS name only."""
    pairs=[]
    try:
        last=json.loads(STATE.read_text())
        pairs.append((last.get("host"),"last_verified"))
    except (OSError,ValueError,TypeError):
        pass
    pairs.append((os.environ.get("TURTLEBOT_ROBOT_IP"),"override"))
    for name in ROBOT_NAMES:
        for cmd in (
            ["avahi-resolve-host-name","-4",name],
            ["getent","ahostsv4",name]
        ):
            rc,out,_=shell(cmd,timeout=1.7)
            if rc==0:
                for row in out.splitlines()[:4]:
                    for token in row.split():
                        address=_ip(token)
                        if address and address.startswith(("10.","172.","192.")):
                            pairs.append((address,"mdns:"+name))
    for ip in KNOWN_IPS:
        pairs.append((ip,"configured"))
    visited=set()
    for ip,source in pairs:
        address=_ip(ip)
        if not address or address in visited:
            continue
        visited.add(address)
        yield address,source

def local_network_cidr():
    rc,out,_=shell(["ip","-o","-4","addr","show","dev",WIFI_DEVICE],timeout=2)
    if rc!=0:
        return None
    for part in out.split():
        if "/" in part:
            try:
                import ipaddress
                subnet=ipaddress.ip_interface(part).network
                if subnet.version==4 and subnet.is_private and 16<=subnet.prefixlen<=30:
                    return str(subnet)
            except ValueError:
                pass
    return None

def robot_ssh_identity_matches(ip):
    addr=_ip(ip)
    if not addr:
        return False
    cached=verified_hosts.get(addr)
    if cached is not None and time.monotonic()-cached<60:
        return True
    code,pubkey,_=shell(["ssh-keyscan","-T","2","-t","ed25519",addr],timeout=4.0)
    if code!=0 or not pubkey:
        return False
    try:
        fingerprints=subprocess.run(
            ["ssh-keygen","-lf","-"],input=pubkey,capture_output=True,
            text=True,timeout=2.0,check=False)
    except (OSError,subprocess.TimeoutExpired):
        return False
    verified=fingerprints.returncode==0 and TRUSTED_ROBOT_ED25519 in fingerprints.stdout
    if verified:verified_hosts[addr]=time.monotonic()
    return verified

def discover():
    for ip,source in checked_addresses():
        result=probe_status(ip,timeout=0.55)
        if result is not None and robot_ssh_identity_matches(ip):
            _record(ip,source,result)
            return ip,result
    # A status-only LAN broadcast also works when the robot gets a new DHCP
    # address and does not advertise a working .local hostname.
    subnet=local_network_cidr()
    if subnet:
        found=probe_lan_broadcast(subnet,timeout=0.85)
        if found:
            ip,result=found
            if robot_ssh_identity_matches(ip):
                _record(ip,"lan_status_broadcast",result)
                return ip,result
    return None,None

def health_vlm():
    try:
        with urllib.request.urlopen("http://127.0.0.1:8088/health",timeout=1.5) as f:
            obj=json.loads(f.read(500))
        return obj.get("status")=="ok"
    except (OSError,ValueError,TimeoutError):
        return False

def current_wifi():
    rc,out,_=shell(["nmcli","-t","-f","GENERAL.STATE,IP4.ADDRESS",
                    "device","show",WIFI_DEVICE],timeout=3.0)
    ip=None
    for line in out.splitlines():
        if line.startswith("IP4.ADDRESS"):
            addr=line.split(":",1)[-1].split("/",1)[0]
            ip=_ip(addr)
    return {"connected":rc==0 and "GENERAL.STATE:100" in out,
            "ip":ip}

class Guardian:
    def __init__(self):
        self.started=time.monotonic()
        self.last_start={}
        self.last_vlm_restart=-float("inf")
        self.vlm_failures=0
        self.last_message=None
    def ensure_services(self,results):
        for unit in SERVICES:
            if unit=="nano-semantic-vfm.service":
                # 2026-11-10: VFM is optional (4B VLM uses its memory). Disabled = intentionally off.
                rc,out,_=shell(["systemctl","--user","is-enabled",unit],timeout=3.0)
                if out.strip()!="enabled":
                    results[unit]="disabled"
                    continue
                from inference_budget import lease_active
                if lease_active():
                    results[unit]="paused_for_local_vision"
                    continue
            rc,out,_=shell(["systemctl","--user","is-active",unit],timeout=3.0)
            results[unit]=out if rc==0 else out or "unknown"
            if rc!=0 and time.monotonic()-self.last_start.get(unit,-float("inf"))>90:
                self.last_start[unit]=time.monotonic()
                code,_,err=shell(["systemctl","--user","reset-failed",unit],timeout=3.0)
                code,_,err=shell(["systemctl","--user","start",unit],timeout=8.0)
                print("service_recover",unit,"started" if code==0 else err[:120],flush=True)
    def cycle(self):
        online_ip,robot=discover()
        wifi=current_wifi()
        services={}
        self.ensure_services(services)
        vlm=health_vlm()
        if vlm:
            self.vlm_failures=0
        else:
            self.vlm_failures+=1
            if (self.vlm_failures>=10
                and time.monotonic()-self.started>180
                and time.monotonic()-self.last_vlm_restart>600
                and services.get("nano-vlm.service")=="active"):
                self.last_vlm_restart=time.monotonic()
                rc,_,err=shell(["systemctl","--user","restart","nano-vlm.service"],timeout=12)
                print("vlm_unhealthy_recovery", "requested" if rc==0 else err[:120],flush=True)
        cam_age=age(DATA/"camera_latest.jpg")
        stereo_age=age(DATA/"stereo_left_latest.jpg")
        vfm_age=age(DATA/"semantic_occ_latest.npz")
        record={
            "updated_at":round(time.time(),2),
            "robot_online":bool(online_ip),
            "robot_ip":online_ip,
            "robot_mode":robot.get("mode") if robot else None,
            "robot_is_docked":robot.get("is_docked") if robot else None,
            "robot_controller_connected":bool(robot.get("controller_connected")) if robot else False,
            "robot_scan_fresh":robot.get("scan_fresh") if robot else False,
            "robot_odom_fresh":robot.get("odom_fresh") if robot else False,
            "robot_output_conflict":robot.get("output_conflict") if robot else None,
            "robot_battery_percent":robot.get("battery_percent") if robot else None,
            "robot_battery_charging":robot.get("battery_charging") if robot else None,
            "robot_battery_current_a":robot.get("battery_current_a") if robot else None,
            "wifi_connected":wifi["connected"],"nano_ip":wifi["ip"],
            "camera_age_seconds":cam_age,
            "stereo_age_seconds":stereo_age,
            "semantic_vfm_age_seconds":vfm_age,
            "camera_online":cam_age is not None and cam_age<5,
            "vlm_healthy":vlm,
            "services":services,
            "needs_robot_power_or_network":not bool(online_ip),
            "needs_robot_gateway_nano_ip_update":
                False  # A verified status reply already proves gateway access.
        }
        atomic_json(HEALTH,record)
        digest=(bool(online_ip),wifi["connected"],record["camera_online"],vlm,
                tuple(services.values()))
        if self.last_message!=digest:
            self.last_message=digest
            print("stack_health",json.dumps({
                k:record[k] for k in ("robot_online","robot_ip","wifi_connected",
                    "nano_ip","camera_online","vlm_healthy","services")
            },ensure_ascii=False),flush=True)
        return record
    def run(self,once=False):
        while True:
            begin=time.monotonic()
            try:
                record=self.cycle()
                if once:
                    print(json.dumps(record,ensure_ascii=False),flush=True)
                    return
            except Exception as exc:
                print("guardian_cycle_error",type(exc).__name__,str(exc)[:140],flush=True)
                if once:raise
            time.sleep(max(1,INTERVAL-(time.monotonic()-begin)))

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--once",action="store_true")
    args=parser.parse_args()
    Guardian().run(once=args.once)
