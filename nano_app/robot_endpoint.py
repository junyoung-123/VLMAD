#!/usr/bin/env python3
"""Discover the authorized TurtleBot UDP gateway without issuing movement.

This module is safe to import from the Nano GUI. Discovery runs only in the
background guardian, never on the UI or motor-command thread.
"""
import ipaddress
import json
import os
from pathlib import Path
import socket
import time

HERE = Path(__file__).resolve().parent
STATE = HERE / "data" / "robot_endpoint.json"
DEFAULT_IP = "198.51.100.3"
PORT = 5566
MAX_ENDPOINT_AGE = 90.0

def _ip(value):
    try:
        addr=ipaddress.ip_address(str(value).strip())
        return str(addr) if addr.version==4 and (addr.is_private or addr.is_loopback) and not addr.is_multicast and not addr.is_unspecified else None
    except (ValueError, TypeError):
        return None

def current_robot():
    """Return the freshest verified endpoint, or the configured safe fallback."""
    override=_ip(os.environ.get("TURTLEBOT_ROBOT_IP"))
    if override:
        return override,PORT
    try:
        record=json.loads(STATE.read_text())
        age=time.time()-float(record.get("seen_at",0))
        address=_ip(record.get("host"))
        if address and 0<=age<=MAX_ENDPOINT_AGE:
            return address,PORT
    except (OSError,ValueError,TypeError):
        pass
    return DEFAULT_IP,PORT

def _record(host,source,reply):
    """Store only a successfully validated status response."""
    address=_ip(host)
    if address is None:
        raise ValueError("bad IP")
    if not is_gateway_reply(reply,reply.get("id")):
        raise ValueError("unvalidated TurtleBot gateway response")
    data={"host":address,"port":PORT,"seen_at":time.time(),
          "source":str(source),"mode":str(reply.get("mode"))}
    STATE.parent.mkdir(parents=True,exist_ok=True)
    temp=STATE.with_suffix(".json.tmp")
    temp.write_text(json.dumps(data,ensure_ascii=False))
    os.replace(temp,STATE)
    return data

def is_gateway_reply(response,expected_id):
    return (
        isinstance(response,dict)
        and response.get("ok") is True
        and response.get("id")==expected_id
        and response.get("status")=="done"
        and response.get("mode") in ("joystick","chat","auto")
        and isinstance(response.get("scan_fresh"),bool)
        and isinstance(response.get("odom_fresh"),bool)
        and isinstance(response.get("output_conflict"),bool)
    )

def probe_status(host,timeout=0.7,port=PORT):
    """Read-only UDP 'status'. Never sends velocity, select_mode, or undock."""
    address=_ip(host)
    if address is None:
        return None
    nonce=os.urandom(6).hex()
    request=json.dumps({"action":"status","id":nonce}).encode("utf-8")
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sock.settimeout(timeout)
    try:
        sock.sendto(request,(address,int(port)))
        until=time.monotonic()+timeout
        while time.monotonic()<until:
            try:
                raw,peer=sock.recvfrom(4096)
            except socket.timeout:
                break
            if peer[0]!=address or peer[1]!=port:
                continue
            try:
                result=json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError,ValueError):
                continue
            if is_gateway_reply(result,nonce):
                return result
    except OSError:
        return None
    finally:
        sock.close()
    return None

def probe_lan_broadcast(network_cidr,timeout=0.8,port=PORT):
    """Discover a local gateway that responds to a read-only status broadcast.

    No range scan, SSH login, drive command, or mode switching is performed.
    The responding host must belong to our local private subnet.
    """
    try:
        network=ipaddress.ip_network(network_cidr,strict=False)
        if network.version!=4 or not network.is_private or network.prefixlen<16:
            return None
    except (ValueError,TypeError):
        return None
    nonce=os.urandom(6).hex()
    request=json.dumps({"action":"status","id":nonce}).encode("utf-8")
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET,socket.SO_BROADCAST,1)
    sock.settimeout(timeout)
    try:
        sock.sendto(request,(str(network.broadcast_address),int(port)))
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            try:
                raw,peer=sock.recvfrom(4096)
            except socket.timeout:
                break
            try:
                if int(peer[1])!=int(port) or ipaddress.ip_address(peer[0]) not in network:
                    continue
                result=json.loads(raw.decode("utf-8"))
            except (ValueError,UnicodeDecodeError,TypeError):
                continue
            if is_gateway_reply(result,nonce):
                return peer[0],result
    except OSError:
        return None
    finally:
        sock.close()
    return None
