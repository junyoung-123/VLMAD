import base64,json,time
from pathlib import Path
import requests
APP=Path.home()/'nano_app';image=APP/'data/model_comparison_rgb.jpg'
SCHEMA={'type':'object','properties':{'chair_visible':{'type':'boolean'},'cable_visible':{'type':'boolean'},'description':{'type':'string'}},'required':['chair_visible','cable_visible','description'],'additionalProperties':False}
def check(port,label):
 t=time.monotonic()
 content=[{'type':'image_url','image_url':{'url':'data:image/jpeg;base64,'+base64.b64encode(image.read_bytes()).decode()}},{'type':'text','text':'사진에 의자가 보이나요? 검은 케이블이 보이나요? 실제 보이는 물체만 설명하세요. JSON의 chair_visible, cable_visible에 참/거짓을 넣고 description은 짧게 쓰세요.'}]
 r=requests.post(f'http://127.0.0.1:{port}/v1/chat/completions',json={'messages':[{'role':'user','content':content}],'max_tokens':140,'temperature':0,'response_format':{'type':'json_object','schema':SCHEMA}},timeout=(3,120))
 r.raise_for_status();o=r.json();raw=o['choices'][0]['message']['content']
 result={'label':label,'raw':raw,'seconds':round(time.monotonic()-t,2),'usage':o.get('usage'),'finish_reason':o['choices'][0].get('finish_reason'),'executed':False}
 try:result['response']=json.loads(raw)
 except ValueError:result['response']={};result['error']='invalid JSON'
 result['correct_visible_flags']=result['response'].get('chair_visible') is False and result['response'].get('cable_visible') is True
 print(json.dumps(result,ensure_ascii=False),flush=True)
 return result
if __name__=='__main__':
 import sys
 result=check(int(sys.argv[1]),sys.argv[2]);(APP/'data'/('vision_benchmark_'+sys.argv[2]+'.json')).write_text(json.dumps(result,ensure_ascii=False,indent=2))
