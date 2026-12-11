# 시스템과 ROS 2 패키지

Thor에서 자연어 해석·물체 인식·공간 메모리·계획·로봇 제어를 실행하고, 3090 Ti에서 제조사 Docker 기반 Isaac Sim·SDK 서버와 센서 IO를 실행합니다.

```mermaid
flowchart LR
  subgraph THOR[Thor · ROS 2 Jazzy]
    U[자연어 명령] --> O[Task 오케스트레이터]
    O --> L[Gemma 언어 해석]
    O --> P[YOLOE · RGB-D 인식]
    P --> M[Semantic DB]
    O --> M
    O --> C[Plan coordinator · 제어권 관리]
    C --> E[통합 실행기 · tools]
    N[전역 경로 계획 · Nav2 참조] --> E
  end
  subgraph SIM[3090 Ti · ROS 2 Humble]
    B[RGB-D 브리지 · 게이트웨이]
    I[제조사 Docker · Isaac Sim · SDK 서버]
    I --> B
    B --> I
  end
  B -->|ROS 2 RGB-D| P
  B <-->|ROS 2 장면·접촉·그리퍼·렌더| E
  E <-->|RBY1 SDK · 로봇 명령·상태| I
```

## 패키지

| 패키지 | 장비 | 역할 |
| --- | --- | --- |
| `rby1_interfaces` | 양쪽 | 공통 메시지·서비스·액션 IDL |
| `rby1_sim_bridge` | 3090 Ti | RGB-D, 장면·접촉 상태와 그리퍼·렌더 IO |
| `rby1_language` | Thor | Ollama/Gemma 기반 지시 해석 |
| `rby1_perception` | Thor | YOLOE 검출, 깊이 기하 계산, 관측과 목표 고정 |
| `rby1_semantic_memory` | Thor | 관측의 SQLite 저장·조회 |
| `rby1_task_orchestrator` | Thor | 작업 순서·진행·취소·결과 관리 |
| `rby1_mobile_manipulation` | Thor | lease·SDK 소유권, 전신 협응·파지·운반·배치 |
| `rby1_navigation` | Thor | Nav2 경로·속도 참조; SDK를 직접 소유하지 않음 |
| `rby1_bringup` | 양쪽 | 장비별 launch·구성 계약 |

언어·인식·DB 처리는 주기적인 SDK 송신과 분리합니다. 단일 실행기가 SDK 명령 스트림을 소유하며, 전역 주행에서 로컬 베이스·몸통·팔 접근 제어로 참조를 이어받습니다. 각 단계마다 별도 제어기를 시작하는 방식이 아닙니다.

## 더 보기

- [Task/Plan 요청과 실행 흐름](TASK_ORCHESTRATION_V030.md)
- [토픽·서비스·액션·좌표·시각·제어권](INTERFACES.md)
- [C++ 전역 경로 계획기](../USV_GLOBAL_INTEGRATION.md)
- [시뮬레이터 게이트웨이 계약](../network/THOR_SIM_GATEWAY.md)
- [최초 설치](../INSTALLATION.md) · [간단 실행](../../scripts/QUICK_START.md)
