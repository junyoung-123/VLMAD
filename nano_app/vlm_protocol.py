"""Closed high-level action protocol. No velocity or actuator fields exist."""
def item(action,properties=None,required=None):
    props={'action':{'const':action}}
    props.update(properties or {})
    return {'type':'object','properties':props,'required':['action']+(required or []),'additionalProperties':False}
SPEED={'type':'string','enum':['slow','fast']}
PLAN_SCHEMA={'type':'object','properties':{'steps':{'type':'array','minItems':1,'maxItems':12,'items':{'oneOf':[
    *[item(a,{'duration':{'type':'number','minimum':.1,'maximum':3},'speed':SPEED},['duration','speed']) for a in ['forward','back','left','right']],
    item('turn_angle',{'direction':{'type':'string','enum':['left','right']},'angle_deg':{'type':'number','minimum':1,'maximum':180},'speed':{'const':'slow'}},['direction','angle_deg','speed']),
    item('set_speed',{'speed':SPEED},['speed']),
    item('stop'),item('undock'),item('dock')]}},'summary':{'type':'string'}},'required':['steps'],'additionalProperties':False}

INTENT_SCHEMA={'type':'object','properties':{'action':{'type':'string','enum':['forward','back','turn','stop','navigate','reject']},'direction':{'type':['string','null'],'enum':['left','right',None]},'angle_deg':{'type':['number','null']},'duration_s':{'type':['number','null']},'target':{'type':['string','null']}},'required':['action','direction','angle_deg','duration_s','target'],'additionalProperties':False}
INTENT_SYSTEM='''Interpret a Korean or English mobile robot command. Return exactly one JSON object.
Actions forward/back require duration_s (default 0.5). turn requires direction left/right and angle_deg.
stop means stop immediately. navigate requires the destination object in English (chair, box, tv).
Negated movement without another positive command means reject. Unclear or multiple goals mean reject.
Use null for irrelevant fields. Never output velocities or claim execution.'''
