#!/usr/bin/env python3
import base64,io,json,re
from pathlib import Path
import requests
from PIL import Image

MODEL="http://127.0.0.1:8088/v1/chat/completions"
CAM=Path.home()/"nano_app/data/camera_latest.jpg"
VOX=Path.home()/"nano_app/data/semantic_voxel_latest.jpg"

SYSTEM="""You are a TurtleBot visual navigation planner.
Return JSON only with exactly this shape:
{"goal":"user goal","status":"plan_only","steps":[{"type":"observe","instruction":"..."},{"type":"navigate","target":"..."},{"type":"reobserve","instruction":"..."}],"need_reobserve":true}
Never output raw wheel velocities, cmd_vel, durations, or claim execution.
Use the current camera image for semantics and the voxel-view image for coarse free-space/geometry context.
Never invent a visible object or free path. If the target or safe route is not confidently supported by the images, plan observe/reobserve instead.
"""

def extract_json(text):
    text=text.strip()
    try:return json.loads(text)
    except Exception:
        m=re.search(r"{.*}",text,re.S)
        if not m: raise ValueError("no json")
        return json.loads(m.group(0))

def normalize(obj,goal):
    if not isinstance(obj,dict): raise ValueError("not object")
    steps=obj.get("steps")
    if not isinstance(steps,list) or not steps: raise ValueError("no steps")
    safe=[]
    for s in steps[:8]:
        if not isinstance(s,dict): continue
        typ=str(s.get("type",s.get("action","observe"))).lower()
        if typ not in {"observe","navigate","reobserve","stop"}: typ="observe"
        out={"type":typ}
        if typ=="navigate":
            out["target"]=str(s.get("target",s.get("navigate",goal)))[:120]
        else:
            out["instruction"]=str(s.get("instruction",s.get("observe","reassess the scene")))[:160]
        safe.append(out)
    if not safe: raise ValueError("empty safe steps")
    return {"goal":goal[:200],"status":"plan_only","steps":safe,"need_reobserve":True}

def fallback(goal,visual_hint=""):
    return {
      "goal":goal[:200],
      "status":"plan_only",
      "steps":[
        {"type":"observe","instruction":"Inspect the current camera scene and confirm free space and semantic landmarks."},
        {"type":"navigate","target":goal[:120]},
        {"type":"reobserve","instruction":"Re-observe before any next navigation decision."}
      ],
      "need_reobserve":True,
      "note":"Planner fallback used; no robot command was sent.",
      "visual_hint":visual_hint[:180]
    }

def plan(goal):
    content=[{"type":"text","text":SYSTEM+"\nUser goal: "+goal[:300]}]
    if CAM.exists():
        with Image.open(CAM) as im:
            im.thumbnail((512,512)); b=io.BytesIO(); im.convert("RGB").save(b,"JPEG",quality=78)
        content.append({"type":"image_url","image_url":{"url":"data:image/jpeg;base64,"+base64.b64encode(b.getvalue()).decode()}})
    if VOX.exists():
        with Image.open(VOX) as im:
            im.thumbnail((512,512)); b=io.BytesIO(); im.convert("RGB").save(b,"JPEG",quality=75)
        content.append({"type":"image_url","image_url":{"url":"data:image/jpeg;base64,"+base64.b64encode(b.getvalue()).decode()}})
    try:
        r=requests.post(MODEL,json={"messages":[{"role":"user","content":content}],"max_tokens":220,"temperature":0,"stream":False},timeout=(2,45))
        r.raise_for_status()
        raw=r.json()["choices"][0]["message"]["content"]
        try: obj=normalize(extract_json(raw),goal)
        except Exception: obj=fallback(goal,raw)
    except Exception as e:
        obj=fallback(goal,str(e))
    return json.dumps(obj,ensure_ascii=False,indent=2)
