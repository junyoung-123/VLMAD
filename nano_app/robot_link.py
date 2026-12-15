"""Robot chat-link control (2026-11-12).

connect()    : (re)start the robot's turtlebot-chat-mux (remapped joystick + sole /cmd_vel gateway) and wait for it.
disconnect() : stop it -> the supervisor hands the robot back to the stock joystick teleop (manual only).
watchdog     : `python3 robot_link.py watch` — while the user has NOT pressed 연결 해제, re-start the link when the
               gateway stops answering (e.g. turtlebot4.service restarted and the supervisor failed back to stock).
Never sends motion commands.
"""
import json,os,socket,subprocess,sys,time,uuid
from pathlib import Path
HERE=Path(__file__).resolve().parent;DATA=HERE/'data'
OFF=DATA/'robot_link_off';LOG=DATA/'robot_link_log.jsonl'
UNIT='turtlebot-chat-mux'

def robot():
    try:
        from nano_robot_endpoint_20261016 import current_robot;return current_robot()
    except Exception:return ('192.0.2.10',5566)

def log(event,**kw):
    try:
        with open(LOG,'a') as f:f.write(json.dumps(dict(time=time.time(),event=event,**kw),ensure_ascii=False)+'\n')
    except Exception:pass

def ssh(cmd,timeout=30):
    host=robot()[0]
    p=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=5',f'ubuntu@{host}',cmd],
                     capture_output=True,text=True,timeout=timeout)
    return p.returncode,(p.stdout+p.stderr).strip()

def gateway_ok(timeout=1.5):
    s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);s.settimeout(timeout);rid='link'+uuid.uuid4().hex[:6]
    try:
        s.sendto(json.dumps({'action':'status','id':rid}).encode(),robot())
        end=time.time()+timeout
        while time.time()<end:
            d,_=s.recvfrom(8192);o=json.loads(d.decode())
            if o.get('id')==rid:return bool(o.get('ok')),o
    except Exception:pass
    finally:s.close()
    return False,None

def unit_state():
    try:
        rc,out=ssh(f'systemctl --user is-active {UNIT}',timeout=12);return out.splitlines()[-1] if out else 'unknown'
    except Exception as e:return 'unreachable'

def connect(wait=30):
    try:OFF.unlink()
    except FileNotFoundError:pass
    try:rc,out=ssh(f'systemctl --user reset-failed {UNIT} stock-teleop-fallback 2>/dev/null; systemctl --user restart {UNIT}',timeout=40)
    except Exception as e:log('connect_fail',err=str(e));return False,'로봇에 SSH 접속 실패: '+str(e)
    end=time.time()+wait
    while time.time()<end:
        time.sleep(2)
        ok,_=gateway_ok()
        if ok:log('connected');return True,'로봇 연결됨 (채팅/AD 사용 가능)'
    log('connect_timeout');return False,'게이트웨이가 시간 안에 응답하지 않았습니다 (로봇 ROS 기동 중일 수 있음)'

def disconnect():
    OFF.write_text(json.dumps({'at':time.time()}))
    try:rc,out=ssh(f'systemctl --user stop {UNIT}',timeout=40)
    except Exception as e:log('disconnect_fail',err=str(e));return False,'로봇에 SSH 접속 실패: '+str(e)
    log('disconnected');return True,'연결 해제됨'

def watch(period=10,miss_needed=3):
    misses=0;restarts=[]
    while True:
        time.sleep(period)
        if OFF.exists():misses=0;continue
        ok,_=gateway_ok()
        if ok:misses=0;continue
        misses+=1
        if misses<miss_needed:continue
        st=unit_state()
        if st=='unreachable':misses=0;continue          # robot off / network down: nothing to restart
        if st=='active' and misses<miss_needed*3:continue  # supervisor still starting / waiting for ROS
        restarts=[t for t in restarts if time.time()-t<600]
        if len(restarts)>=3:continue                    # back off: 3 restarts in 10 min
        restarts.append(time.time());log('auto_reconnect',unit=st)
        connect(wait=40);misses=0

if __name__=='__main__':
    a=sys.argv[1] if len(sys.argv)>1 else 'status'
    if a=='watch':watch()
    elif a=='connect':print(connect())
    elif a=='disconnect':print(disconnect())
    else:print(gateway_ok()[0],unit_state(),'off' if OFF.exists() else 'auto')
