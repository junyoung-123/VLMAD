<div align="center">

# VLMAD

**TurtleBot4 온디바이스 VLM 자율주행**

한국어로 말하면 움직이고, 지도를 누르면 찾아가는 사무실 로봇.<br>
언어 모델 · 위치 추정 · 경로 계획을 전부 로봇에 실린 **Jetson Orin Nano 안에서** 실행합니다.

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)
![Jetson Orin Nano](https://img.shields.io/badge/Jetson-Orin%20Nano%208GB-76B900?logo=nvidia&logoColor=white)
![Qwen3-VL-4B](https://img.shields.io/badge/VLM-Qwen3--VL--4B%20(llama.cpp%20CUDA)-6E40C9)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![PyQt5](https://img.shields.io/badge/UI-PyQt5-41CD52?logo=qt&logoColor=white)

<img src="docs/demo_vlm.gif" width="800"><br>
<sub>실제 Nano 화면 녹화(3배속). "앞에 뭐가 보여?" → Nano 안의 VLM이 "붉은색 소화기와 검정색 문"이라고 답함 → "소화기 앞까지 가" → 카메라로 소화기를 찾아 LiDAR 안전 거리에서 정지.<br>
회사 내부가 찍혀서 카메라 화면은 블러 처리하고 소화기·도크만 선명하게 남겼습니다. 더 많은 영상은 <a href="#데모-영상">데모 영상</a>에 있습니다.</sub>

</div>

---

## 목차
- [한눈에 보기](#한눈에-보기)
- [데모 영상](#데모-영상)
- [시스템 구조](#시스템-구조)
- [핵심 설계 원칙](#핵심-설계-원칙)
- [주요 기능](#주요-기능)
- [성과](#성과)
- [문제 해결 기록](#문제-해결-기록)
- [폴더 구조](#폴더-구조)
- [실행 환경](#실행-환경)
- [남은 과제](#남은-과제)

---

## 한눈에 보기

| | |
|---|---|
| 🗣️ **Chat** | "의자 앞까지 가", "옷 안 걸린 의자 찾아서 가" 같은 한국어 명령을 수행하고, 카메라 질문에 답합니다. 이동과 질문을 한 채팅 창에서 동시에 처리합니다 |
| 🗺️ **AD** | 지도를 터치하면 경로를 계획해 이동하고, 장애물을 만나면 피해서 다시 경로를 짭니다. 재위치 추정 버튼과 자동 도킹 버튼이 있습니다 |
| 🧠 **온디바이스** | Qwen3-VL-4B, 위치 추정, 경로 계획을 모두 Jetson Orin Nano에서 실행합니다. PC와 클라우드는 실행 경로에 없습니다 |
| 🛡️ **안전** | 모터 명령은 게이트웨이 하나만 보냅니다. LiDAR로 몸체 주변 여유를 확인하고, 조이스틱을 우선하고, 센서가 끊기면 정지합니다 |

| 3D Gaussian Splatting 지도 | LiDAR SLAM 지도 | 로봇 카메라 시점 |
|:---:|:---:|:---:|
| <img src="docs/office_map_3dgs.png" width="280"> | <img src="docs/lidar_slam_map.png" width="150"> | <img src="docs/robot_camera_lowview.jpg" width="280"> |
| 경로 계획용 가구 형상 | 위치 추정용 벽 | LiDAR(19 cm)보다 낮은 의자 다리 |

<div align="center">
<img src="docs/map_route_demo.png" width="640"><br>
<sub>정합된 지도 위 A* 경로. 초록 원은 도크의 로봇, 빨간 점은 목표, 노란 선은 경로입니다. 같은 경로 계획 코드(<code>nano_app/map_goto.py</code>)로 PC에서 그린 그림입니다.</sub>
</div>

---

## 데모 영상

5분 동안 끊지 않고 녹화한 실제 Nano 화면입니다. 언도킹 → 채팅 명령 → 지도 목표 주행 → VLM 질문과 물체 접근 → 지도 기반 도킹까지 한 번에 진행했습니다.

| 지도 목표 주행 (6배속) | 지도 기반 도킹 (8배속) |
|:---:|:---:|
| <img src="docs/demo_ad.gif" width="420"> | <img src="docs/demo_dock.gif" width="420"> |
| 지도를 터치하면 A* 경로를 짜고, 회전 공간이 없으면 물러서서 다시 경로를 짭니다 | 도킹 버튼 → 지도로 도크 앞까지 이동 → 회피 1회 → 목표까지 0.03 m → Create3 도킹 완료 |

<img src="docs/gpu_usage.png" width="820">

같은 녹화 중 1초마다 기록한 Nano GPU 사용률입니다. VLM이 장면을 이해하고 물체를 찾는 구간에서만 99%까지 올라갑니다. 모델이 로봇에 실린 Nano 안에서 돈다는 근거입니다.

- 전체 영상(원래 속도, 5분): [docs/demo_full.mp4](docs/demo_full.mp4)
- 전체 영상(2배속, 2분 30초): [docs/demo_full_2x.mp4](docs/demo_full_2x.mp4)
- 원본(블러 없음, 1920x1200, 12월 18일 5분): [docs/raw/original_20261218_full.mp4](docs/raw/original_20261218_full.mp4)
- 원본(블러 없음, 1920x1200, 12월 17일 3분 44초): [docs/raw/original_20261217_full.mp4](docs/raw/original_20261217_full.mp4)

---

## 시스템 구조

```mermaid
flowchart TD
    subgraph NANO["Jetson Orin Nano"]
        UI["PyQt UI<br/>Chat 탭 · AD 탭"]
        RULE["규칙 해석기"]
        VLM["Qwen3-VL-4B<br/>문장 재작성 · 물체 찾기 · VQA"]
        CHECK["원문 대조 검증<br/>숫자 · 부정 · 도킹 근거"]
        FUSE["카메라 + LiDAR 융합"]
        LOC["map_localizer<br/>FFT 전역 탐색 + odom 추적"]
        GOTO["map_goto<br/>A* + 실시간 회피"]
        PRE["LiDAR 사전 계획<br/>끝 위치의 몸체 여유 확보"]
    end
    subgraph ROBOT["TurtleBot4 (RPi4, ROS 2)"]
        GW["control_gateway<br/>/cmd_vel 단일 발행자"]
        HW["Create3 모터 · 도킹<br/>RPLIDAR · OAK-D"]
        JOY["PS4 조이스틱"]
    end

    UI -->|한국어 명령| RULE
    RULE -->|해석 실패 시| VLM --> CHECK --> RULE
    RULE --> FUSE --> PRE
    UI -->|지도 터치| GOTO
    LOC --> GOTO --> PRE
    PRE -->|UDP| GW --> HW
    JOY -->|항상 우선| GW
    HW -->|scan · odom · 영상| FUSE
    HW -->|scan · odom| LOC
```

---

## 핵심 설계 원칙

> **1. 언어 모델은 모터를 직접 움직이지 않는다**
> 규칙 해석기를 먼저 씁니다. 해석에 실패한 문장만 VLM이 "표준 명령 문장"으로 바꿉니다. 바뀐 문장은 원문의 숫자, 부정 표현, 도킹 근거와 대조해 검증한 뒤 같은 규칙 경로로 실행합니다.

> **2. 모터 명령의 출구는 하나다**
> `/cmd_vel`에는 로봇의 게이트웨이만 명령을 보냅니다. 게이트웨이는 몸체 여유를 확인하고, 조이스틱을 우선하고, 센서가 끊기면 정지합니다. 다른 발행자가 감지되면 자동 동작을 취소합니다.

> **3. 애매하면 움직이지 않는다**
> 단위 없는 숫자, 모르는 단어, 원문에 근거 없는 도킹 요청은 실행하지 않고 거부합니다.

---

## 주요 기능

<details open>
<summary><b>🧠 온디바이스 VLM</b> — <code>tools/</code>, <code>reports/</code></summary>

- **모델 후보 비교 (7문항)**: SmolVLM 500M 3/7, SmolVLM2 2B 3/7, Qwen3-VL 2B 6/7.
- **CPU → CUDA**: 카메라 물체 찾기(grounding)가 27초에서 4~5초로 줄었습니다.
- **2B vs 4B**
  - 채팅 해석은 둘 다 35/35입니다.
  - grounding은 4B가 10/10(빈 장면 오탐 0), 2B가 9/10입니다. 그래서 4B를 채택했습니다.
- **메모리 제약**: 4B가 3.8 GB를 써서 시맨틱 점유 모델(VFM)과 동시에 돌릴 수 없습니다. VFM을 끄고 4B를 우선했습니다.
- **속도 최적화**: 물체 찾기는 먼저 "있다/없다"만 묻습니다(없으면 약 0.3초). 있을 때만 문법으로 제한한 위치 추출을 합니다.
</details>

<details open>
<summary><b>🗣️ 한국어 명령 해석</b> — <code>chat_parser.py</code> · <code>chat_rewriter.py</code> · <code>command_pipeline.py</code></summary>

- **규칙 해석기**: 거리, 각도, 한글 숫자(오십센티, 구십도), 반복(N번), 왕복, 정사각형 경로, 조건문, 부정문을 처리합니다.
- **VLM 재작성 검증**
  - 원문 숫자가 유지되고, 새 숫자가 생기지 않아야 합니다.
  - 부정 표현이 원문과 일치해야 합니다.
  - 도킹·정지는 원문에 근거 단어가 있어야 합니다.
  - 한도를 넘는 명령("세 바퀴")은 재작성으로 우회할 수 없습니다.
- **카메라 질문(VQA)**: 이동하는 중에도 같은 채팅 창에서 동시에 답합니다.
</details>

<details>
<summary><b>👁️ 카메라 + LiDAR 융합</b> — <code>lidar_fusion.py</code> · <code>visual_approach.py</code> · <code>object_search.py</code></summary>

- LiDAR 점을 카메라 영상에 투영해서 물체 박스마다 거리를 잽니다.
- **물체 고르기**: 가까운/먼, 큰/작은, 왼쪽/오른쪽, 속성("옷 안 걸린 의자")으로 고릅니다. 속성은 긍정형 yes/no로 묻고, 부정은 코드에서 뒤집습니다.
- **회전 탐색**: 45°씩 돌며 찾고, 찾으면 접근합니다.
- **얇은 의자 다리**: LiDAR가 다리 사이로 뒤쪽 벽을 재는 경우가 있습니다. 이때는 박스 바닥 접점으로 계산한 카메라 거리를 씁니다.
</details>

<details>
<summary><b>🗺️ 지도 생성과 정합</b> — <code>office_map/</code></summary>

- **3DGS PLY 지도 수평화**: 바닥 기울기 2.6°를 보정하고, 벽이 축과 나란하도록 +8° 돌렸습니다.
- **LiDAR SLAM 지도와 정합**: 1 m = 1.14 PLY 단위, −2°. 대칭 점수 매칭으로 맞췄습니다.
- **두 지도의 장점을 결합**
  - 위치 추정에는 LiDAR 지도의 정확한 벽을 씁니다.
  - 경로 계획에는 PLY의 가구 형상(0.05~0.80 m)을 더합니다. 그래서 LiDAR가 다리만 보는 책상도 막힌 곳으로 처리됩니다.
</details>

<details>
<summary><b>📍 위치 추정</b> — <code>map_localizer.py</code> (읽기 전용, 모터 명령 없음)</summary>

| 기능 | 방법 |
|---|---|
| 전역 탐색 | numpy FFT 상호상관으로 360°와 모든 위치를 탐색합니다. 1위 후보가 2위보다 충분히 앞설 때만 확정합니다 |
| 추적 | 오도메트리로 따라가고, 1.5초마다 지도와 정밀하게 맞춥니다 |
| 회전 후 보정 | 회전이 끝나면 ±35 cm, ±20° 안을 국소 탐색해서 바퀴 미끄러짐을 보정합니다(약 0.2초) |
| 도킹 중 | 도크 좌표로 고정합니다. LiDAR가 꺼져 스캔이 없을 때는 오도메트리로 유지합니다 |
| 들어 옮김 | 연속 스캔의 겹침이 크게 떨어지면 위치를 버리고 다시 찾습니다 |
| 재시작 | 지도-odom 변환을 저장해 두고, 로봇이 움직이지 않았으면 그대로 이어서 씁니다 |
</details>

<details>
<summary><b>🚗 지도 주행과 회피</b> — <code>map_goto.py</code></summary>

- **경로 계획**: 로봇 반경만큼 부풀린 격자에서 A*로 찾고, 직선으로 이어지는 경유점으로 줄입니다. 벽 근처는 비용을 높입니다.
- **실시간 회피**
  - LiDAR 장애물은 몸체에서 22 cm 띄워 계획합니다. 경로가 없으면 14 cm, 3 cm로 단계적으로 줄입니다.
  - 작고 외따로 찍히는 반사는 의자 바퀴 받침(반경 30 cm)으로 봅니다. 이 원은 길이 막히면 뺄 수 있는 별도 층입니다.
  - 경로 계획과 구간 실행 전 확인이 같은 장애물 격자를 써서, 제자리 재계획 반복이 없습니다.
- **접촉 추정**: LiDAR 앞이 비었는데 방향이 갑자기 튀면, 낮은 장애물에 닿은 것으로 봅니다. 그 자리를 기억하고 후진해서 우회합니다.
- **자동 도킹**: 도크 0.7 m 앞까지 이동하고, 방향을 맞춘 뒤 Create3 도킹을 실행합니다.
</details>

<details>
<summary><b>🛡️ 로봇 게이트웨이와 운영</b> — <code>robot/</code></summary>

- **몸체 여유**: 로봇을 반경 0.171 m 원으로 봅니다. 전진·후진은 0.10 m, 회전은 둘레 0.05 m 넘게 비어 있어야 합니다.
- **사전 계획**: Nano가 끝 위치에서도 여유가 남도록 이동 거리를 미리 자릅니다. 그래서 "가다가 안전 정지"하는 상황 자체가 줄었습니다.
- **조이스틱 우선**: 버튼을 누르거나 뗄 때만 수동 조작으로 판정합니다.
- **LiDAR 자동 복구**: 중복 드라이버를 정리하고, 멈춘 모터를 다시 켜고, 드라이버가 없으면 재실행합니다.
- **연결 감시**: 응답이 끊기면 자동으로 재연결합니다. 화면에 연결/해제 버튼이 있습니다.
- **이벤트 기록**: 모든 요청과 응답을 기록합니다. 채팅으로 "왜 멈췄어"라고 물으면 이 기록으로 답합니다.
</details>

---

## 성과

| 항목 | 결과 | 확인 방법 |
|---|---|---|
| 물체 찾기 속도 | **27 s → 4~5 s** | CPU → CUDA 전환 |
| 모델 선택 | 4B grounding **10/10**, 빈 장면 오탐 0 | 2B는 9/10 |
| 채팅 명령 | 기본 **211/211** · 처음 보는 문장 **39/40** · 별도 AI 에이전트가 만든 문장 **386/387** | 주행 없는 파이프라인 시험 |
| 지도 터치 이동 | 목표까지 **0.02~0.26 m**에서 도착 판정 (확인한 도착 기록 6회) | 실제 로봇 |
| 도킹 버튼 | 도크 앞까지 이동해서 **도킹 성공** | 실제 로봇 |
| 위치 복구 | 18°·25 cm 틀어진 상태에서 **2 cm·0°**로 복구 (0.21 s) | 실제 스캔 |
| 언도킹 회전 보정 | 7.5° 보정, 매칭 **0.48 → 0.93** | 실제 로봇 |
| 회피 여유 | 장애물-몸체 간격 **3 cm → 0.23 m** | 계획 시뮬레이션 |

> 387문장은 코드를 보지 않은 별도 AI 에이전트가 만든 세트입니다. 실패 사례를 보고 해석기를 보완하고 기대값 6개에 대안을 추가한 뒤의 결과이며, 남은 1개는 위험한 동작 없이 "실행 안 함"으로 끝났습니다(안전한 실패).

---

## 문제 해결 기록

| 증상 | 원인 (근거) | 조치 |
|---|---|---|
| 채팅 명령이 안 먹음 | 놓아 둔 컨트롤러가 `/joy`를 18 Hz로 발행 | 버튼을 누르거나 뗄 때만 수동으로 판정 |
| LiDAR 스캔 없음 | 서비스 재시작으로 드라이버 2개가 충돌 (프로세스 목록) | 중복 정리, 드라이버 유지(KillMode=process) |
| 경로가 책상을 뚫음 | LiDAR는 책상 다리만 봄 | PLY 가구 형상 추가, 다리 점 연결 |
| 통로가 막힘 | 벽 점까지 이어서 부채꼴 장애물이 생김 (주행 가능 영역 39%) | 외따로 떨어진 점만 연결 → 95% |
| 제자리 회피 반복 | 경로 계획과 실행 전 확인의 격자가 다름 | 같은 격자로 통일, 진전이 없으면 후진 |
| 회피 경로가 계속 막힘 | 경로는 3 cm까지 붙는데 게이트웨이는 10~15 cm에서 정지 (주행 기록) | 22 cm 여유로 계획, 단계적으로 완화 |
| 도킹 후 위치가 사라짐 | 도킹하면 LiDAR 모터가 꺼짐 (rplidar Stop/Start 로그) | 오도메트리로 유지, 도크 좌표로 고정 |
| 언도킹 "센서 통신 중단" | LiDAR가 다시 켜지는 데 약 2.3 s | 도킹·언도킹 중에만 허용 시간 5 s |
| 의자에 부딪힘 | 의자 바퀴가 LiDAR(19 cm)보다 낮음 (앞은 비었는데 방향이 튐) | 접촉으로 추정 → 기억 → 후진·우회 |

📄 전체 변경 기록: [`01_MODEL_STATUS.md`](01_MODEL_STATUS.md) · 상세 정리: [`reports/PROJECT_OVERVIEW_20261130.md`](reports/PROJECT_OVERVIEW_20261130.md)

---

## 폴더 구조

```text
VLMAD/
├── nano_app/              # Jetson Orin Nano 실행 코드
│   ├── turtlebot_display.py     # PyQt UI (Chat · AD 탭, 지도 뷰어)
│   ├── command_pipeline.py      # 명령 실행, LiDAR 사전 계획
│   ├── chat_parser.py           # 규칙 해석기
│   ├── chat_rewriter.py         # VLM 재작성 + 원문 대조 검증
│   ├── lidar_fusion.py          # 카메라-LiDAR 융합
│   ├── visual_approach.py       # 물체 접근
│   ├── object_search.py         # 회전 탐색
│   ├── map_localizer.py         # 위치 추정 (FFT + odom)
│   ├── map_goto.py              # A* 지도 주행, 회피, 도킹
│   └── robot_link.py            # 로봇 연결 / 재연결
├── robot/                 # TurtleBot4 (RPi) 코드
│   ├── control_gateway.py       # /cmd_vel 단일 발행 게이트웨이
│   ├── mode_policy.py           # 몸체 여유 · 조이스틱 정책
│   └── robot_lidar_safety_autoheal.py
├── office_map/            # 지도 생성 · LiDAR-PLY 정합 · 지도 데이터
├── tools/                 # 모델 빌드 · 벤치마크 · 배포
│   └── eval/                    # 주행 없는 평가 하네스 (mock gateway, 홀드아웃 세트)
├── tests/                 # 단위 테스트
├── reports/               # 벤치마크 · 평가 결과
└── docs/                  # README 이미지 · 데모 영상 (카메라 블러 처리)
```

---

## 실행 환경

| 구분 | 내용 |
|---|---|
| 로봇 | TurtleBot4 (Create3, RPi4, ROS 2 Jazzy, RPLIDAR, OAK-D) |
| 온보드 컴퓨터 | Jetson Orin Nano 8 GB |
| 추론 | llama.cpp `llama-server` (CUDA) + Qwen3-VL-4B GGUF |
| Nano 서비스 | `nano-vlm` · `nano-display` · `nano-map-localizer` · `nano-robot-link` (systemd user) |
| 로봇 서비스 | `turtlebot-chat-mux` (게이트웨이) · `turtlebot4-lidar-autoheal` |

> 코드의 IP 주소는 공개용 예시 주소(192.0.2.x, 198.51.100.x)로 바꿨습니다. 실제 주소는 `nano_app/robot_endpoint.py` 등에서 설정합니다.
> 모델 가중치(GGUF)와 원본 PLY는 용량 때문에 포함하지 않았습니다.

---

## 남은 과제

- [ ] 실제 로봇에서 회피, 접촉 대응, 회전으로 위치 찾기 검증
- [ ] 바퀴 전류로 접촉을 판단하는 임계값 보정 (Create3 범퍼·IR 토픽이 발행되지 않음)
- [ ] 카메라 깊이 정보로 LiDAR보다 낮거나 위로 튀어나온 장애물 감지
- [ ] VFM과 VLM 4B를 함께 돌릴 수 있도록 메모리 최적화
