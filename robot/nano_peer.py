"""Resolve Nano Wi-Fi address off the ROS thread; pin its SSH host identity."""
import ipaddress
import socket
import subprocess
import threading
import time

FINGERPRINT='SHA256:fLA3JmKom9FqVLFgpgjMk9sMydN97Unruo3jqkZYCxU'
class NanoPeer:
    def __init__(self):
        self.verified=(frozenset(),0.0)
        threading.Thread(target=self.refresh,daemon=True).start()
    def allows(self,address):
        peers,expiry=self.verified
        return time.monotonic()<expiry and address in peers
    def refresh(self):
        while True:
            peers=set()
            try:
                addresses={r[4][0] for r in socket.getaddrinfo('sequor-nano.local',22,socket.AF_INET,socket.SOCK_STREAM)}
                for address in addresses:
                    if not ipaddress.ip_address(address).is_private:
                        continue
                    keys=subprocess.run(['ssh-keyscan','-T','2','-t','ed25519',address],capture_output=True,text=True,timeout=4)
                    if keys.returncode or not keys.stdout:
                        continue
                    check=subprocess.run(['ssh-keygen','-lf','-'],input=keys.stdout,capture_output=True,text=True,timeout=2)
                    if check.returncode==0 and any(len(row.split())>1 and row.split()[1]==FINGERPRINT for row in check.stdout.splitlines()):
                        peers.add(address)
                self.verified=(frozenset(peers),time.monotonic()+30)
            except (OSError,subprocess.TimeoutExpired):
                self.verified=(frozenset(),0.0)
            time.sleep(10)
