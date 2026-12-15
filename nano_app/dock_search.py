"""Find the Create3 dock before docking (2026-11-10).

"도킹해" when the dock IR is not visible:
  1. turn in place in 45 deg steps (gateway 360 deg footprint check), checking the Create3 dock_visible flag;
  2. at each heading also ask the camera VLM for the dock; if seen with a LiDAR range > 0.9 m,
     approach it (camera+LiDAR, odometry) to ~0.7 m and re-check dock_visible;
  3. as soon as dock_visible is true, the robot's own Create3 Dock action takes over.
Every motion goes through the robot gateway (LiDAR gated); stop/cancel aborts.
"""
import time
DOCK_NAME='robot charging dock'
STEP_DEG=45.0

class NotFound(RuntimeError):pass

def find(pipeline,progress=lambda s:None):
    """Return a log list once dock_visible is true; raise NotFound otherwise."""
    import visual_approach as va
    token=getattr(pipeline,'cancel_generation',0);log=[]
    def status():
        s=pipeline._request({'action':'status'},False)
        if not s.get('ok'):raise NotFound('게이트웨이 상태 확인 실패')
        if getattr(pipeline,'cancel_generation',0)!=token:raise NotFound('정지 요청으로 취소했습니다.')
        return s
    def visible(wait=1.2):
        end=time.monotonic()+wait
        while True:
            s=status()
            if s.get('is_docked'):return 'docked'
            if s.get('dock_visible'):return True
            if time.monotonic()>end:return False
            time.sleep(0.3)
    if visible(0.5):return log
    approached=False
    for i in range(int(360/STEP_DEG)):
        progress(f'도크 찾는 중 … ({i*STEP_DEG:.0f}°)')
        try:seen=va.locate(DOCK_NAME,'near')
        except Exception:seen=None
        if seen and not approached:
            d=seen.get('distance_m')
            log.append(f'카메라: 도크 후보 방향 {seen["bearing_deg"]:+.0f}°'+(f', LiDAR {d:.2f}m' if d else ''))
            arrived,alog=va.run('',(DOCK_NAME,'near'),pipeline,progress,arrive=0.70)
            log+=alog;approached=True
            if visible(1.5):log.append('도크 IR 신호 확인');return log
        if visible(0.3):log.append('도크 IR 신호 확인');return log
        res=pipeline._request({'action':'turn_angle','direction':'left','angle_deg':STEP_DEG,'speed':'slow'},True)
        if not res.get('ok') or res.get('status')!='done':raise NotFound('회전 중단: '+str(res.get('message','')))
        log.append(f'왼쪽 {STEP_DEG:.0f}° 회전')
        if visible(1.5):log.append('도크 IR 신호 확인');return log
    raise NotFound('한 바퀴 돌았지만 도크를 찾지 못했습니다. 도크가 보이는 곳(정면 1m 안쪽)으로 옮긴 뒤 다시 시도하세요.')
