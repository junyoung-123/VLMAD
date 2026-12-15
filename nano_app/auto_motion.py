"""VLM-first autonomy orchestration, independent of chat control.

Only explicitly bounded metric local navigation can be executed. Semantic
object destinations remain plan-only until Nav2 map/TF/calibration exist.
"""
import json
import re
from auto_planner import plan

METER=re.compile(r"(?<!\d)(\d+(?:\.\d+)?)\s*(?:m\b|미터|met(?:re|er)s?\b)",re.I)
CM=re.compile(r"(?<!\d)(\d+(?:\.\d+)?)\s*(?:cm\b|센티(?:미터)?)",re.I)
DEG=re.compile(r"(\d+(?:\.\d+)?)\s*(?:도\b|degrees?\b)",re.I)
FORWARD_WORDS=("앞","전진","직진","forward","go ","이동")
REAR_WORDS=("뒤","후진","back","후방")

def explicit_local_goal(text):
    low=str(text).lower()
    if any(w in low for w in REAR_WORDS):
        return None,"안전을 위해 자율 후진은 지원하지 않습니다."
    dist=METER.search(low)
    cm=CM.search(low)
    if dist or cm:
        if not any(w in low for w in FORWARD_WORDS):
            return None,"거리만으로 방향을 추측하지 않습니다. '앞으로 0.3m 자율주행'을 입력하세요."
        meters=float(dist.group(1)) if dist else float(cm.group(1))/100.0
        if not 0.10<=meters<=0.75:
            return None,"자율주행 1회 거리는 0.10~0.75m만 허용합니다."
        return {"action":"auto_distance","distance_m":round(meters,3)},None
    angle=DEG.search(low)
    if angle and any(w in low for w in ("회전","돌아","돌려","rotate","turn")):
        a=float(angle.group(1))
        if not 1<=a<=90:
            return None,"자율 탐색 회전은 한 번에 1~90도만 허용합니다."
        left=any(w in low for w in ("왼","좌로","좌회전","left"))
        right=any(w in low for w in ("오른","우로","우회전","right"))
        if left == right:
            return None,"'왼쪽 45도 탐색 회전'처럼 방향을 지정하세요."
        return {"action":"auto_survey","direction":"left" if left else "right","angle_deg":a},None
    return None,"사물 목표까지의 자율경로는 Nav2 지도/보정 검증 전 실행할 수 없습니다."

def run_autonomy(text,pipeline):
    import re as _re
    undock_note=''
    if not _re.search(r'도킹|도크|충전',str(text)):
        # 2026-11-12: autonomous mode started on the dock -> undock first
        from map_goto import ensure_undocked
        ok,msg=ensure_undocked(pipeline,getattr(pipeline,'progress',None) or (lambda s:None))
        if not ok:return '실행 차단: '+msg
        undock_note=(msg+'\n') if msg else ''
    r=_run_autonomy(text,pipeline)
    return undock_note+r

def _run_autonomy(text,pipeline):
    goal,reason=explicit_local_goal(text)
    if goal is None and not str(reason).startswith('사물'):
        return '실행 차단: '+str(reason)
    if goal is None:
        # 2026-11-10: object goals use camera VLM + LiDAR fusion -> Nav2 path (VFM not required).
        import fusion_navigation
        result=fusion_navigation.run(text,pipeline,getattr(pipeline,'progress',None) or (lambda s:None))
        head='목적지 앞 안전거리 도착 확인' if result['status']=='arrived' else '자율주행 중단: '+str(result.get('reason',''))
        return head+'\n'+'\n'.join(result.get('log',[]))
    scene_plan='명시적 거리/각도 목표: 센서 안전 검증 후 실행'
    state=pipeline._request({"action":"status"},False)
    if not state.get("ok"):
        return "실행 차단: TurtleBot4 제어 게이트웨이 연결에 실패했습니다."
    if not state.get("scan_fresh") or not state.get("odom_fresh"):
        return "실행 차단: LiDAR 또는 오도메트리 데이터가 최신 상태가 아닙니다."
    result=pipeline._request(goal,True)
    if not result.get("ok") or result.get("status")!="done":
        return ("자율주행이 실행되지 않았거나 안전 조건으로 중단됐습니다.\n"
                +json.dumps(result,ensure_ascii=False))
    return ("제한된 구간 자율주행 완료 (센서·오도메트리 피드백)\n"
            +json.dumps(result,ensure_ascii=False)
            +"\n\n다음 탐색 계획:\n"+scene_plan)

