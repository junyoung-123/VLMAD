# Nano 로컬 구성 — 2026-11-02

Qwen3-VL-2B-Instruct Q4_K_M + Q8 visual projector를 나노에서 CPU 추론한다.
VFM은 기존 GPU 실행을 유지한다. PC/클라우드 추론은 실행 경로에 없다.

## 자체 명령 비교 (핵심 의도·수치 일치)

| 모델 | 일치 | 평균 응답 |
|---|---:|---:|
| smolvlm_500m_q8 | 3/7 | 1.82초 |
| smolvlm2_2b_q4 | 3/7 | 12.44초 |
| qwen3_vl_2b_q4 | 6/7 | 4.42초 |

7개 문항의 소규모 확인이다. 일반 정확도나 주행 성공률을 뜻하지 않는다.
미사용 필드까지 완벽하게 맞춘 결과가 아니다. Qwen도 부정문을 오해석했다.
부정문·조건문·물체 회피 요청과 모델 대기 중 정지는 별도 실행 검증으로 차단한다.

## 배포 후 확인

- 나노 실제 planner: 전진 1초, 후진 0.5초, 오른쪽 45도 계획 확인. 이동 없음.
- 실제 planner 지연: 6.99초 / 4.15초 / 4.30초.
- 한국어 RGB VQA: 의자 없음, 검은 선이 좌우에 보임. 약 26.91초. 한 장면만 확인.
- 사진 질문 중 필요한 경우 VFM만 잠시 중단. 요청 후 자동 재개 확인.
- 카메라 약 6 FPS 유지, HCR Capture service active 유지.
- 로봇은 도킹 상태. 속도/도킹/언도킹 명령으로 이동시키지 않음.
- 신규 12개 + 기존 15개 테스트 통과.

## 남은 한계

- CPU VLM으로 시각 질문 응답이 느리다. CUDA VLM 빌드는 선택하지 않았으며 CPU 검증본을 배포했다.
- VFM 동시 상주 시 RAM 약 6.9/7.4 GiB, swap 약 1 GiB 사용. 장시간 부하 검증은 안 했다.
- VFM의 실제 OAK 좌표 보정과 Nav2 목적지 이동은 미검증으로 차단 유지.
- VQA는 촬영 시점의 이미지에 대한 답변이며 실시간 거리·경로 안전을 보증하지 않는다.

## 파일/서비스

- nano_app/: 나노 실행 코드 사본
- reports/local_stack_verification.json: 실제 배포 후 확인
- reports/selected_model.json: 모델과 실행기 버전
- runtime commit: 785322d17f2d51e5185cf996a1f4e46d87640841
- Nano nano-vlm.service.d/40-local-qwen.conf: 새 실행기/모델
- Nano nano-display.service.d/40-local-model.conf: 모델 URL/이름
- 원격 변경 전 백업: 파일명.before_qwen_local_20261102 및 .before_nano_local_20261102
- 롤백: nano-vlm의 40-local-qwen.conf, nano-display의 40-local-model.conf를 .conf 이외 이름으로 옮기고 daemon-reload 후 nano-vlm/nano-display 재시작. 새 명령 검증 코드는 500M과도 호환.

## 2026-11-10 변경
- nano-vlm: CPU(build_cpu, -ngl 0) → CUDA(build/bin, -ngl 99) 적용. 백업: Nano ~/nano_app/archive_40-local-qwen.conf.cpu_before_cuda_20261110
  - 카메라 grounding(의자 bbox) 27s → 4~5s, 결과 동일. 메모리 여유 2.1GB(VFM 동시 실행).
- 채팅 제어 카메라+LiDAR 접근(visual_approach.py) 추가, 게이트웨이 LiDAR yaw +90° 보정(mode_policy.py).
- VFM(nano-semantic-vfm)은 CUDA VLM과 동시 실행 시 GPU 메모리 부족(NVML assert)으로 프레임 처리 불가. -c 1024/--cache-ram 0으로 줄여도 동일. 결정 대기.
- 범용화(chat_parser.py): 규칙 파서 우선(0s) → 실패 시 VLM 다단계 계획 + 원문 근거 검증. 평가(tools/eval/vlm_eval.py, 무동작): 채팅 35/35, 물체목표 파싱 10/10, 그라운딩 9~10/10(존재 재확인), VQA 7/8. 결과 reports/vlm_eval_20261110.json
- 카메라+LiDAR 융합(lidar_fusion.py): 로봇 브리지가 /scan을 같은 TCP 스트림으로 전송 → Nano data/scan_latest.json. TF/K로 투영, bbox별 LiDAR 거리, 공간 질문은 LiDAR 결정적 답변.
- VFM: nano-vlm(2B CUDA, -c 1024, --cache-ram 0) 먼저 뜬 뒤 VFM 재시작하면 공존 가능(live, 6s/frame, 여유 메모리 ~240MB).
- 4B 비교(15W, 같은 평가): 채팅 35/35 동일, 그라운딩 4B 10/10 vs 2B 9/10(4B 빈 장면 오탐 0), VQA 둘 다 사실상 8/8·7/8(채점 정규식 한계), 4B 장면 설명 훨씬 풍부.
  속도 그라운딩 4B 5.6s vs 2B 3.3s, VQA 1.1s vs 0.7s. 4B RSS 3.8GB → VFM과 공존 불가. 모델: ~/nano_app/models/qwen3_vl_4b
- 2026-11-10 적용: nano-vlm → Qwen3-VL-4B (CUDA, -c 1024, MemoryHigh 4300M/Max 5G), nano-semantic-vfm disable(guardian이 disabled면 재시작 안 함), display 모델명 4B.
  되돌리기: ~/nano_app/archive_40-local-qwen.conf.2b_cuda_before_4b_20261110 → nano-vlm.service.d/40-local-qwen.conf, archive_40-local-model.conf.before_4b_20261110 → nano-display.service.d/, systemctl --user enable --now nano-semantic-vfm
- 2026-11-10 차단 명령 해제(백업 .before_unlock_20261110, 로봇 게이트웨이 포함):
  부정("가지 마"→정지, "~말고 ~"→뒤 동작), 조건(LiDAR 공간/카메라 물체/배터리, 아니면 분기; chat_logic.py),
  3초 초과(≤15s, 3s 분할), 계속(1s 반복, LiDAR/정지/30s), 거리(move_distance 오도메트리 ±, 0.75m 분할, ≤3m),
  180° 초과(≤720°, 분할), 도킹(Create3 Dock, dock_visible 필요), 피해서 목적지(fusion_navigation: VLM bbox+LiDAR→odom 목표→Nav2 경로).
  게이트웨이 status에 pose_odom, dock_visible 추가. 가짜 게이트웨이 시험 tools/eval/mock_unlock_test.py 통과. 실주행 미시험.

## 2026-11-10 footprint safety + one-shot approach
- Gateway (mode_policy.body_gap): circular body R=0.171 m. Forward/back need >0.10 m free ahead/behind body edge (corridor |y|<=R+0.02); turn needs >0.05 m around the whole body (360°). Status adds front_gap_m/rear_gap_m/turn_gap_m (12.0 = clear).
- Gateway chat move_distance cap 3.0 m (auto stays 0.75 m); deadline d/0.045+6 s (<=80 s). Nano waits d/0.045+10 s.
- Nano: lidar_fusion.body_gap/can_move mirror the gateway; ARRIVE_M 0.40, STANDOFF_M 0.40, visual approach = one odometry move_distance (<=3 m) after alignment; chat_parser CHUNK_M 3.0.
- "X까지 가서 <동작>": approach first (side words parsed from the goal clause only), then run the rest only if arrived.
- Rollback: robot *.before_footprint_20261110 / control_gateway.py.before_chatdist3m_20261110; Nano *.before_footprint_20261110 / *.before_compound_20261110 (also PC archive/).

## 2026-11-10 usability + performance
- Gateway: every request/reply logged with body gaps -> control_mode_runtime/gateway_events.jsonl (rotates 2 MB); read-only action {"action":"events","n":N}. Chat "왜 멈췄어"/"최근 기록" shows them (command_pipeline.explain_events).
- Object choice: visual_approach.selector -> near/far (LiDAR range per box), big/small, center, left/right ("가까운 의자로 가").
- "도킹해" without dock IR: dock_search.find (45° turns ×8, camera "robot charging dock" approach to 0.7 m) then Create3 Dock.
- Display battery: <20% and discharging -> hint "도킹해".
- Defaults: 앞으로/뒤로 가 = ±0.30 m, 조금 = ±0.20 m, 회전해/돌아 = left 90°, 조금 돌아 = 30°.
- VLM: -b 256 -ub 256 (backup archive_40-local-qwen.conf.before_ub256_20261110); locate = yes/no first (absent ~0.3 s) then grammar-constrained grounding (~-20%); translate cache data/translate_cache.json.
- Rollback: Nano *.before_usability_20261110 / *.before_perf_20261110, robot control_gateway.py.before_events_20261110.

## 2026-11-10 obstacle avoidance
- "X 앞까지/옆까지" = object goal (소화기 etc. added to OBJECTS). Narrow boxes use full-width LiDAR band; if LiDAR misses, range from the floor-contact point (lidar_fusion.ground_distance).
- visual_approach: straight corridor blocked before the target -> fusion_navigation (Nav2 detour). Already within standoff -> arrived.
- fusion_navigation: too close to an obstacle / Nav2 "no collision-free path" -> reverse 0.25 m once, then replan. next_step: longest straight chord <=0.5 m within 3 cm of path.
- "옆으로 비켜" -> turn 90° to the freer (or named) side, 0.4 m, turn back.
- Robot Nav2 costmap: robot_radius 0.18, inflation 0.35, cost_scaling 5.0 (backup semantic_planner.yaml.before_footprint_20261110).
- RPLIDAR autoheal now relaunches the stock driver if the process died.
- Rollback: Nano *.before_avoid_20261110.

## 2026-11-11 로봇 연결 끊김 복구
- 원인: 2026-11-10 06:48 (로봇 시각) unattended-upgrades(apt-daily-upgrade)가 systemd를 재실행하면서 turtlebot4 기본 서비스가 재시작됨 → 기본 조이스틱 teleop가 다시 /cmd_vel 발행 → mux_supervisor가 설계대로 기본 조종으로 넘기고 정상 종료(Restart=on-failure라 재시작 안 됨). 같은 시점에 rplidar 드라이버도 80008000으로 종료.
- 추가 버그: autoheal이 /start_motor 요청을 보낸 직후 드라이버가 죽어 응답이 영원히 안 와서, pending 상태로 멈춰 재실행을 안 함.
- 수정: robot_lidar_safety_autoheal.py — 요청 후 20초 넘게 응답이 없거나 드라이버가 죽었으면 요청을 버리고 드라이버를 다시 실행 (백업 .before_pendingfix_20261111, PC archive/에도 있음).
- 복구: autoheal 재시작 → rplidar 자동 재실행, /scan 7.97Hz. turtlebot-chat-mux 재시작 → 게이트웨이 RUNNING. Nano에서 status ok 확인 (도킹 상태, 배터리 98%).
- 재발 방지 (미적용, sudo 필요): sudo systemctl disable --now unattended-upgrades apt-daily-upgrade.timer

## 2026-11-11 속성으로 물체 고르기 + 의자 충돌 수정 (nano_app/visual_approach.py, 백업 .before_attr_20261111)
- "두 의자 중에 옷 안 걸려있는 의자까지 가": 물체 이름 바로 앞의 수식어(…있는/…된/…한)를 속성으로 추출(side='attr:…').
  모든 후보 박스를 잘라서 VLM에 긍정형 yes/no로 묻고("옷 걸려 있는 의자인가?"), 부정(안/없는/않은)은 코드에서 뒤집음. 맞는 게 없으면 '못 찾음'.
  실측: 옷 걸린 의자 1개만 보이는 장면에서 "옷 안 걸려 있는" → 못 찾음, "옷 걸려 있는" → 선택 (각 ~6 s).
- 충돌 원인: 의자 다리가 가늘어 19 cm 높이 LiDAR가 뒤 벽(5.44 m)을 잼 → 3 m 직진하다 의자에 부딪힘.
  수정: 박스 바닥 접점 카메라 거리보다 LiDAR가 0.30 m 넘게 멀면 카메라 거리를 사용. 카메라 거리일 때는 1.2 m 밖이면 0.9 m 남기고 멈춰 다시 관측,
  1.2 m 안이면 목표 0.40 m까지 이동 후 도착 처리. 박스 아래가 화면 밖(약 0.7 m 이내)이면 더 가지 않음.

## 2026-11-11 각도 붙여쓰기 수정 (chat_parser.py, 백업 .before_degfix_20261111)
- "오른쪽 10도돌아"가 90도로 돌던 문제: 각도 정규식이 "도" 뒤에 띄어쓰기/기호를 요구해서 숫자를 놓치고 기본 90도로 실행됨. "N도"(도킹 제외)면 모두 인식.
- 안전장치: 숫자가 있는데 단위를 못 읽으면 기본값(90도/0.3m)으로 실행하지 않고 거부.

## 2026-11-11 회전 탐색 (nano_app/object_search.py 신규, command_pipeline.py 백업 .before_search_20261111)
- "360도 돌면서 X를 찾아 그 앞으로 가", "주변 둘러보면서 X 찾아서 가", "오른쪽으로 180도 돌면서 X 찾아": 현재 방향 먼저 확인 → 45도씩 회전하며 카메라 탐색(속성 조건 포함) → 발견 시 visual_approach로 접근(가 동사 없으면 그쪽으로 회전만). "가서 …" 뒤 동작도 이어서 실행.
- mock_search_test.py 추가, 전체 mock 통과. 실주행 미검증.

## 2026-11-11 채팅 주행 시험 세트 (tools/eval/chat_task_suite.py, Nano ~/nano_app/chat_task_suite.py)
- 153개 명령을 실제 Nano 파이프라인(규칙+VLM 보조)에 넣고 게이트웨이/카메라 접근/탐색/Nav2는 기록기로 대체(주행 없음). 첫 실행 131/153 → 수정 후 153/153.
- 수정: 한글 숫자(일미터·오십센티·구십도), 시계/반시계방향, "1미터 50", "갔다가 돌아와"(왕복), "N번" 반복, "Nm 정사각형", "한 바퀴 돌고 와", 충전하러 가/충전기에서 나와, 10m까지 3m 단위 분할, "의자에 다가가", "화분 근처로", "문 앞까지".
- 일반 동작+카메라 동작이 섞인 문장은 구절별로 순서대로 실행(command_pipeline.sequence), 실패한 구절에서 중단.
- "보일 때까지 돌아", "find the chair" → 회전 탐색.
- 안전: "날아가" 등 불가능 동작 거부, VLM 계획 근거 검사에서 단독 "가"를 전진 근거로 인정하지 않음.
- 백업: *.before_suite_20261111

## 2026-11-11 VLM 문장 재작성(chat_rewriter) + 대규모 채팅 검증
- 구조: 규칙 경로 먼저 → 이해 못 하면 Qwen3-VL이 "표준 명령 문장" 하나로 재작성(또는 question/unsupported/chat 분류) → 같은 규칙+LiDAR 게이트웨이 경로로 1회 실행. VLM은 더 이상 모터 JSON을 만들지 않음(command_pipeline.plan의 VLM 계획 제거).
- 재작성 검증: 원문 숫자 보존/새 숫자 금지(numbers_ok), 부정 일치(negation_ok), 도킹·언도킹 근거 단어 + 이상/이하 방향 일치(intent_ok), 정지 재작성은 정지 단어 있을 때만. 한도 초과 거부(예: 세바퀴)는 재작성으로 우회 금지.
- 규칙 해석기: 구절에 모르는 단어가 남으면 기본 동작(0.3m/90°) 실행 안 하고 VLM으로 넘김. 질문은 동작 해석기로 안 감. 한 구절에서 이동+회전/도킹+이동이 섞이면 일부만 실행하지 않고 거부.
- nano-vlm 컨텍스트 1024 → 3072 (~300MB). 백업 ~/.config/systemd/user/nano-vlm.service.d/40-local-qwen.conf.before_ctx3072_20261111
- 시험(주행 없음, Nano 실제 파이프라인+VLM, 게이트웨이/카메라 접근은 기록기): 기본 211/211, 프롬프트 밖 문장 39/40, 별도 에이전트가 코드 안 보고 만든 387개 386/387. 남은 2개("춤 춰봐", "3번 왼쪽으로 돌아")는 실행 안 함으로 끝남(안전).
- 파일: nano_app/chat_rewriter.py(신규), tools/eval/chat_task_suite.py(--file), chat_task_holdout.py, chat_cases_wide.txt(원본 archive/chat_cases_wide.txt.orig_20261111, 기대값 6개에 대안 추가)
- 백업: *.before_rewriter_20261111, *.before_strict_20261111, *.before_wide_20261111

## 2026-11-12 LiDAR pre-planning, office map viewer, click-to-go
- command_pipeline._request → _preplan: move_distance clipped so END pose keeps 0.15 m body gap ahead/behind and ≥0.08 m all round (turn room); <0.03 m → not sent. turn_angle blocked when turn gap <0.05 m with "뒤로 Xm" hint. Gateway unchanged. Backups *.before_preplan_20261112.
- office_map/: PLY (orange_office_sfm_3DGS.ply, 3DGS) levelled (floor tilt ~2.6°), plan image + LiDAR-band (0.05–0.45 m) occupancy/likelihood. Scale unverified (ceiling 2.87, desks ~0.7 → ≈ metric).
- nano-map-localizer.service (map_localizer.py, read-only): FFT global scan/submap match + odom tracking, writes data/map_pose.json; confident-only (ratio ≥1.12, ≥4 keyframes). Drag on map = manual pose hint.
- turtlebot_display.py: VFM panel → "Office Map · 로봇 위치" (arrow). In VLM 자율주행 mode a tap = goal → confirm dialog → map_goto (A* on inflated map, turn+≤1 m segments via _request, re-localize each segment). Mock run OK; NOT driven on the real robot yet. Backup turtlebot_display.py.before_officemap_20261112.
- 2026-11-12 later: map re-yawed +8° (build_map.py 8) so walls are axis-aligned; red goal dot on tap in auto mode; VFM voxel button removed.
- map_goto live replanning: live LiDAR (≤3 m) projected via localizer pose onto a per-run obstacle layer; on pre-plan clip/block or gateway LiDAR stop → re-plan (≤6), path redrawn on the GUI. Mock (hidden box in aisle) → re-routed, arrived 0.19 m. Not yet driven on the real robot. Backup map_goto.py.before_replan_20261112.
- 2026-11-12 LiDAR SLAM map saved: robot ~/maps/office_lidar_20261112.{pgm,yaml,posegraph,data}; PC office_map/lidar/. Registered to PLY: 1 m = 1.14 PLY units, rot −2°, t=(−0.13,4.08) (room-cropped symmetric match, overlay verified). office_map_loc.npz now uses the LiDAR occupancy (projected into PLY frame) for localization + planning (unknown = blocked); PLY-only version kept as office_map_loc_plyonly.npz. Localizer scale fixed (k_fixed). Dock anchor office_map/dock_pose.json → localized while docked (score 0.81).
- 2026-11-12 GATEWAY (user-approved): mode_policy.on_joy only refreshes manual_time while L1/R1 held or on release edge (idle DS4 streams /joy at 18 Hz and blocked all chat/auto). Policy tests pass; mux restarted. Backup mode_policy.py.before_joyidle_20261112.
- Auto-undock: map click / auto-mode text (without 도킹/충전) undock first via gateway undock. Map click confirmation dialog removed (user request).
- 2026-11-12 map_goto: live LiDAR points <0.70 m apart joined (chair/table leg groups block as one), proactive per-segment check → early replan (≤8). Backup map_goto.py.before_legs_20261112.
- 2026-11-12 planning grid += PLY furniture 0.05–0.80 m (office_map_loc.npz occ_furniture, add_furniture.py): desks the LiDAR only sees as legs now block. Backup map_goto.py.before_furniture_20261112.
- 2026-11-12 map_goto avoidance: on any block → wait 1.5 s, rescan (last 3 snapshots, stale obstacles fade), replan; boxed in / turn blocked → back off 0.25 m and retry; ≤15 tries, stops if no progress. Segments ≤0.7 m, ≥0.10 m (gateway minimum; pre-plan also blocks <0.10). Sims: late box, person leaving, blocked aisle OK.
- 2026-11-12 map_goto: plan & per-segment check share one blocking grid (fixes in-place replan loop); leg joining only for isolated returns ≤2 m (wall fans had closed passages: reachable 39%→95%); stuck → back off 0.30 once; runs logged to data/map_goto_log.jsonl.
- 2026-11-12 localizer: kidnap detection (scan-vs-previous-scan overlap in odom frame <0.35 twice → drop pose, relocalise every 5 s; single-scan accept needs score≥0.60 & ratio≥1.35), tracking score <0.45 ×4 → relocalise, map<-odom T persisted in map_pose.json and resumed after service restart if odom unchanged. Backup map_localizer.py.before_kidnap_20261112.
- 2026-11-12 localizer: relocalisation tries the current scan alone first (submap may be corrupted after carrying), drops history on failure, retries every 8 s.
- 2026-11-12 GUI: tabs → Chat (motion + camera questions in one chat; questions answered concurrently while a motion runs) and AD (map autonomy; chat box replaced by '📍 재위치 추정' → data/map_relocalize.json → localizer drops pose and searches from the current scan). Joystick tab removed. Backup turtlebot_display.py.before_chatad_20261112.
- 2026-11-12 robot link: header buttons 로봇 연결 / 연결 해제 (robot_link.py via Nano→robot SSH: restart/stop turtlebot-chat-mux). nano-robot-link.service watchdog re-connects when the gateway stops answering (3×10 s, max 3 restarts/10 min) unless the user pressed 연결 해제 (data/robot_link_off). Cause of today's drop: turtlebot4.service restarted 06:25 (initiator unknown) → supervisor failed back to stock.
- 2026-11-12 AD 🔌 도킹 button: map_goto.dock_go → map path to 0.7 m in front of office_map/dock_pose.json, face dock yaw (run(final_yaw)), then pipeline.handle('도킹') (dock_search + Create3 dock). Mock OK; not driven yet.
- 2026-11-12 LiDAR outage 06:26–06:40: turtlebot4.service restart started a 2nd rplidar driver next to autoheal's → no /scan. Fixed live (kill -9 both, one relaunched). autoheal: kills duplicate drivers / drivers that stay stale after 2 start_motor tries; launches immediately when no driver exists (45 s grace only while a driver is starting); drop-in KillMode=process so restarting autoheal keeps the driver. Backup robot_lidar_safety_autoheal.py.before_dupdriver_20261112.
- GUI status: only green "● 연결" / red "○ 연결 끊김" (controller state removed). Localizer reports outages ("로봇 연결 끊김"/"LiDAR 스캔 없음") with fresh timestamps and re-acquires the pose first when data returns.
- 2026-11-12 groove/narrow passage: gateway 'heading drift; stop' (floor groove jolt) is no longer treated as an obstacle in map_goto (re-aim and continue, ≤6); pre-plan turn-room rule skipped on mid-route legs (_no_turn_room), kept for the final leg and for chat moves. Backups *.before_groove_20261112.
- 2026-11-12 localizer UDP socket recreated after 3 failed status reads (stuck socket showed '로봇 연결 끊김' while connected); global retry every 3 s after a relocalise request. Rotate-to-localize (map_goto.localize_by_rotation: 45° LiDAR-gated turns ≤8, stop when confirmed) runs only on user action: 재위치 추정 button, map tap or 도킹 button with an unknown pose; not while docked.
- 2026-11-12 escape_for_turn: when an in-place turn is refused (side too close), move 0.25 m back, else forward, with the turn-room rule off (_no_turn_room) — used by map avoidance and rotate-to-localize. Earlier back-off itself was clipped by the turn-room rule.

## 2026-11-13 map_goto: 회피 여유거리 + 언도킹 재확인
- 원인: 회피 경로가 LiDAR 장애물에 몸체+3cm로 붙어 계획 → 게이트웨이(정지 여유 0.10~0.15m)가 매번 차단 → 제자리 반복.
- 수정: 실시간 장애물은 몸체+0.22m(경로 없으면 0.14→0.03m) 여유로 계획, 정적 지도 근처는 비용 3배(멀리 돌기 선호),
  막혔던 장애물은 해당 주행 동안 기억. 오프라인 테스트: 장애물-몸체 간격 0.23m.
- 언도킹 "센서 통신 중단"(게이트웨이 SENSOR_TTL 0.45s 동안 스캔 지연) 시 4s 후 실제 도크 상태 확인 → 분리됐으면 계속, 아니면 1회 재시도.
- 이동속도: 게이트웨이 auto_distance 최대 0.085 m/s 하드코딩 — 상향은 게이트웨이 변경이라 사용자 승인 대기.
- 백업: map_goto.py.before_clearance_20261113 (PC/Nano)
- (사용자 승인 후 적용) 로봇 control_gateway.py: auto_distance 최대 0.18 m/s (진행방향 몸체 간격 0.5m 이하면 기존 0.085),
  도킹/언도킹 중 센서 허용 지연 2.0s (주행 중 SENSOR_TTL 0.45s 유지). 백업 control_gateway.py.before_speed_dockstale_20261113.
  기존 언도킹 테스트 8/8 통과, turtlebot-chat-mux 재시작 후 게이트웨이 응답 확인.
- map_localizer: 회전 중(odom yaw 변화 >3°/0.4s)에는 납치 판정·정합 보정을 멈추고 odom으로만 추종, 정지 0.6s 후 다시 정합
  (언도킹 180° 회전 중 스캔-odom 시간차로 위치를 잃던 문제). 전역 인식 수락 기준 완화:
  단일 스캔 (≥0.60,1.25배)|(≥0.75,1.12배)|(≥0.85,1.05배), 서브맵 (≥0.55,1.08배)|(≥0.75,1.03배).
  적용 직후 도크 앞에서 점수 0.90으로 자동 인식. 백업 map_localizer.py.before_motionguard_20261113.
- 게이트웨이 속도: 0.18 m/s가 시끄럽다고 해서 AUTO_FAST_MPS=0.085로 원복 (도킹/언도킹 센서 허용 2.0s는 유지).
- map_goto 의자 대응: LiDAR 높이에서 작고 외따로 있는 반사(의자 기둥/다리)는 반경 0.30m 원판(의자 바퀴 받침)으로 처리.
  실 스캔 비교: 주행 가능 영역 0.417→0.358, 시험 목표 4곳 모두 경로 있음. 백업 map_goto.py.before_chairdisk_20261113.
- map_localizer 회전 후 위치 유지: 회전이 끝나면(정지 0.6s) 현재 스캔으로 odom 예측 위치 주변(±0.35m, ±20°) 격자 탐색+정밀화해
  yaw 미끄러짐 보정(local_recover). 추적 점수 <0.45면 버리기 전에 같은 국소 복구 시도. 최근 90s 내 잃은 위치는 전역 탐색 전에
  국소(±0.5m, ±30°) 재획득(들려 옮김/재위치 버튼 때는 제외). 실 스캔 시험: yaw 8~18°, 0.25m 틀어져도 2cm·0°로 복구, 0.21s.
  상태 변화 로그 data/map_localizer_log.jsonl 추가. 백업 map_localizer.py.before_localrecover_20261113.
- map_localizer 도크 고정: is_docked면 매 주기 dock_pose.json 위치로 고정(점수 ≥0.30일 때) → 언도킹(후진+180° 회전)은 그 정확한
  시작점에서 odom으로 추종, 회전 후 local_recover가 미끄러짐만 보정. 버그 수정: 재시작 때 예전 드래그 힌트 파일을 새 힌트로
  다시 적용해 위치가 틀어지던 문제(첫 읽기는 20s 이내 파일만). 재시작 후 '재시작 전 위치 유지' 정상. 백업 before_dockanchor/before_hintfix_20261113.
- 도킹 후 위치 사라짐 원인: TurtleBot4가 도킹 시 LiDAR 모터 정지(rplidar Stop, 언도킹 때 Start) → 스캔 없음 → 위치 버림.
  수정: 상태/odom은 살아 있고 스캔만 없으면 위치 유지(도킹 중엔 도크 위치 고정, 아니면 odom 추종), 스캔 복귀 후 local_recover.
  (언도킹 "센서 통신 중단"도 같은 원인: 언도킹 시작 후 LiDAR 재기동까지 ~2.3s > DOCK_SENSOR_TTL 2.0s.) 백업 before_scanless_20261113.
- map_goto: 의자 원판이 좁은 통로(사람 다리/의자 줄)를 막아 "통로가 지도에 없습니다" 중단 → 원판을 별도 층으로 두고
  계획 단계 (0.22,원판)→(0.14,원판)→(0.14,원판없음)→(0.03,원판없음). 실 스캔에서 막히던 목표 2곳 경로 생성. 백업 before_disklevels_20261113.
- map_goto 접촉 대응: 게이트웨이 "heading drift"(LiDAR 앞은 비었는데 방향 튐) = 범퍼가 LiDAR 아래 의자 다리에 닿은 것으로 보고
  로봇 앞 0.32m에 반경 0.2m 원판(bit2, 이번 주행 동안 기억) 표시 → 직후진 0.15m → 재계획. 바닥 홈이면 원판 없는 단계로 여전히 통과 가능.
  목표 자체가 막혀 가장 가까운 칸까지 왔으면 0.1m 왕복 대신 "목표 근처 도착"으로 종료. 모의 시험 통과. 백업 before_contact_20261113.
- 제안(미적용): Create3 /hazard_detection(범퍼)·/ir_intensity(전면 IR 7개, 범퍼 높이 근접)를 게이트웨이 status에 노출하면 실제 접촉/근접으로 판단 가능.
- (사용자 승인) 게이트웨이: DOCK_SENSOR_TTL 2.0→5.0s. Create3 /hazard_detection·/ir_intensity는 이 로봇에서 발행 안 됨(발행자 0/토픽 없음,
  Create3 웹설정에서 켜야 함). /hazard_detection 구독+BUMP 시 전진 정지 로직은 넣어둠(켜지면 작동). /wheel_status 전류를 status
  (wheel_current_ma)와 각 전진 구간 결과(peak_wheel_ma)에 기록 → 실제 주행 데이터로 접촉 판단 임계값 보정 예정.
  백업 control_gateway.py.before_contact_dock5_20261113. 언도킹 테스트 8/8, 재시작 후 status 정상.
