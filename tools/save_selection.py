from pathlib import Path
from device import run
import json,statistics
root=Path(__file__).resolve().parents[1]
old=json.loads((root/'reports/model_benchmark.json').read_text());new=json.loads((root/'reports/qwen_benchmark.json').read_text());final=json.loads((root/'reports/local_stack_verification.json').read_text())
rows=[]
for label,data in list(old.items())+[('qwen3_vl_2b_q4',new['qwen3_vl_2b_q4'])]:
 if isinstance(data,dict) and 'rows' in data:
  rows.append({'model':label,'core_intent_correct':data['correct'],'cases':data['total'],'mean_seconds':round(statistics.mean(r['seconds'] for r in data['rows']),2)})
commit=run('git -C ~/nano_app/runtime/llama_qwen3 rev-parse HEAD').strip()
selection={'selected_on':'2026-11-02','name':'Qwen3-VL-2B-Instruct','weights':'Qwen3VL-2B-Instruct-Q4_K_M.gguf','projector':'mmproj-Qwen3VL-2B-Instruct-Q8_0.gguf','source':'https://huggingface.co/Qwen/Qwen3-VL-2B-Instruct-GGUF','inference_host':'Nano','architecture':final['architecture'],'backend':'llama.cpp CPU','runtime_commit':commit,'runtime':'/home/sequororin/nano_app/runtime/llama_qwen3/build_cpu/bin/llama-server','endpoint':'http://127.0.0.1:8088','threads':3,'context':2048,'image_max_tokens':256,'benchmarks':rows,'motion_tested':False,'semantic_navigation_ready':False,'image_request_policy':'Temporarily pause semantic VFM when MemAvailable < 2048 MiB; resume automatically; capture untouched.'}
(root/'reports/selected_model.json').write_text(json.dumps(selection,ensure_ascii=False,indent=2))
lines=['# Nano ローカル構成 — 2026-11-02'.replace('ローカル構成','로컬 구성'),'','Qwen3-VL-2B-Instruct Q4_K_M + Q8 visual projector를 나노에서 CPU 추론한다.','VFM은 기존 GPU 실행을 유지한다. PC/클라우드 추론은 실행 경로에 없다.','','## 자체 명령 비교 (핵심 의도·수치 일치)','','| 모델 | 일치 | 평균 응답 |','|---|---:|---:|']
for r in rows:lines.append(f'| {r["model"]} | {r["core_intent_correct"]}/{r["cases"]} | {r["mean_seconds"]}초 |')
lines+=['','7개 문항의 소규모 확인이다. 일반 정확도나 주행 성공률을 뜻하지 않는다.','미사용 필드까지 완벽하게 맞춘 결과가 아니다. Qwen도 부정문을 오해석했다.','부정문·조건문·물체 회피 요청과 모델 대기 중 정지는 별도 실행 검증으로 차단한다.','','## 배포 후 확인','','- 나노 실제 planner: 전진 1초, 후진 0.5초, 오른쪽 45도 계획 확인. 이동 없음.','- 실제 planner 지연: 6.99초 / 4.15초 / 4.30초.','- 한국어 RGB VQA: 의자 없음, 검은 선이 좌우에 보임. 약 26.91초. 한 장면만 확인.','- 사진 질문 중 필요한 경우 VFM만 잠시 중단. 요청 후 자동 재개 확인.','- 카메라 약 6 FPS 유지, HCR Capture service active 유지.','- 로봇은 도킹 상태. 속도/도킹/언도킹 명령으로 이동시키지 않음.','- 신규 12개 + 기존 15개 테스트 통과.','','## 남은 한계','','- CPU VLM으로 시각 질문 응답이 느리다. CUDA VLM 빌드는 선택하지 않았으며 CPU 검증본을 배포했다.','- VFM 동시 상주 시 RAM 약 6.9/7.4 GiB, swap 약 1 GiB 사용. 장시간 부하 검증은 안 했다.','- VFM의 실제 OAK 좌표 보정과 Nav2 목적지 이동은 미검증으로 차단 유지.','- VQA는 촬영 시점의 이미지에 대한 답변이며 실시간 거리·경로 안전을 보증하지 않는다.','','## 파일/서비스','','- nano_app/: 나노 실행 코드 사본','- reports/local_stack_verification.json: 실제 배포 후 확인','- reports/selected_model.json: 모델과 실행기 버전','- runtime commit: '+commit,'- Nano nano-vlm.service.d/40-local-qwen.conf: 새 실행기/모델','- Nano nano-display.service.d/40-local-model.conf: 모델 URL/이름','- 원격 변경 전 백업: 파일명.before_qwen_local_20261102 및 .before_nano_local_20261102','- 롤백: nano-vlm의 40-local-qwen.conf, nano-display의 40-local-model.conf를 .conf 이외 이름으로 옮기고 daemon-reload 후 nano-vlm/nano-display 재시작. 새 명령 검증 코드는 500M과도 호환.','']
(root/'01_MODEL_STATUS.md').write_text('\n'.join(lines))
p=root/'00_PIPELINE.md';text=p.read_text().replace('VLM: 방향·각도·행동 계획','Qwen3-VL 2B: 방향·각도·행동 계획').replace('VLM: 시각 질문 답변','Qwen3-VL 2B: 한국어 시각 질문 답변');text+='\n현재 모델과 실측 결과: [01_MODEL_STATUS.md](01_MODEL_STATUS.md).\n';p.write_text(text)
run('cat > ~/nano_app/LOCAL_MODEL_SELECTION.json',data=json.dumps(selection,ensure_ascii=False,indent=2))
run('cat > ~/nano_app/LOCAL_MODEL_STATUS.md',data='\n'.join(lines))
print('SAVED_MODEL_SELECTION',json.dumps(rows),flush=True)
print(run('systemctl --user is-enabled nano-vlm nano-display nano-stack-guardian nano-semantic-vfm nano-live; systemctl --user is-active sequor-capture-autoboot'),flush=True)
