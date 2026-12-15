"""Nano-local VLM intent extraction, compiled into a closed action set."""
import math,requests
from vlm_protocol import INTENT_SCHEMA,INTENT_SYSTEM

def number(value,low,high):
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or not low<=value<=high:
        raise ValueError('invalid numeric intent field')
    return float(value)

def intent_to_steps(obj,speed='slow'):
    if not isinstance(obj,dict):raise ValueError('invalid intent object')
    action=obj.get('action')
    if speed not in ('slow','fast'):raise ValueError('invalid speed policy')
    if action in ('forward','back'):
        return [{'action':action,'duration':number(obj.get('duration_s'),.1,3),'speed':speed}]
    if action=='turn':
        direction=obj.get('direction')
        if direction not in ('left','right'):raise ValueError('ambiguous turn direction')
        return [{'action':'turn_angle','direction':direction,'angle_deg':number(obj.get('angle_deg'),1,180),'speed':'slow'}]
    if action=='stop':return [{'action':'stop'}]
    if action=='navigate':raise ValueError('사물 목적지 이동은 자율주행 모드와 검증된 좌표가 필요합니다.')
    raise ValueError('model rejected or unsupported command')

def plan(text,endpoint,speed='slow',post=None):
    response=(post or requests.post)(endpoint,json={
        'messages':[{'role':'system','content':INTENT_SYSTEM},{'role':'user','content':str(text)[:500]}],
        'max_tokens':110,'temperature':0,
        'response_format':{'type':'json_object','schema':INTENT_SCHEMA}},timeout=(3,35))
    response.raise_for_status()
    import json
    obj=json.loads(response.json()['choices'][0]['message']['content'])
    return intent_to_steps(obj,speed)
