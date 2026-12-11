# RBY1 Mobile Manipulation

**자연어 지시를 물체 인식·이동·전신 조작으로 연결하는 ROS 2 기반 시스템**

<p align="center">
  <img src="docs/assets/rby1-project-cover.jpg" alt="RBY1 모바일 매니퓰레이션의 물체 인식과 이동·조작을 표현한 개념도" width="100%">
</p>

<p align="center">
  <a href="#대표-시연">시연 영상</a> ·
  <a href="#시스템-구조">시스템 구조</a> ·
  <a href="#간단-실행">간단 실행</a> ·
  <a href="docs/manual/RBY1%20사용자%20매뉴얼.pdf">사용자 매뉴얼 PDF</a> ·
  <a href="#문의-및-지원">문의 및 지원</a>
</p>

RBY1이 **“빨간 캔을 노란색 박스에 넣어줘”** 같은 지시를 받아 물체와 목적지를 확인하고, 이동·접근·파지·운반·배치까지 수행하도록 만든 연구 프로젝트입니다. 기존 언어 해석, RGB-D 인식, 공간 메모리, 내비게이션과 전신 제어를 ROS 2 모듈로 연결해 작업을 오케스트레이션합니다.

**Thor**가 인식·판단·계획·작업 제어를 담당하고, **3090 Ti**가 제조사 Docker 기반 Isaac Sim과 시뮬레이터 SDK 서버, 가상 센서와 물리 환경을 구동합니다. 아래 시연과 검증 기록은 시뮬레이션 결과이며, 실로봇에서 검증한 결과는 포함하지 않습니다.

## 대표 시연

| 시연 | 확인할 수 있는 동작 | 실행 환경 |
| --- | --- | --- |
| [단거리 캔 옮기기](#단거리-캔-옮기기) | 같은 테이블의 빨간 캔을 노란 박스에 배치하고 준비 자세로 복귀 | 3090 Ti 로컬 Isaac Sim |
| [두 테이블 사이 연속 운반](#두-테이블-사이-연속-운반) | 빨간 캔→분홍 박스, 파란 캔→노란 박스의 연속 이동·조작 | 3090 Ti 로컬 Isaac Sim |
| [카트 투입과 싱크대 정리](#카트-투입과-싱크대-정리) | 캔을 카트 왼쪽 통에 버리고 과일 세 개를 싱크대 바구니에 수납 | 3090 Ti 로컬 Isaac Sim |
| [베이스·몸통·팔 협응](#베이스몸통팔-협응) | 높이·거리·방향이 다른 손끝 목표에 전신을 협응해 도달 | 3090 Ti 로컬 Isaac Sim |
| [움직이는 손 위의 사과 파지](#움직이는-손-위의-사과-파지) | 손이 원운동하는 동안 사과를 추종해 파지·들어 올리기 | 로컬 동적 파지 진단 |
| [굴러가는 사과 추적·파지](#굴러가는-사과-추적파지) | RGB-D와 RViz로 목표를 확인하며 움직이는 사과를 파지·들어 올리기 | 로컬 동적 파지 진단 |

### 단거리 캔 옮기기

빨간 캔을 같은 테이블의 노란 박스로 옮기고 준비 자세로 복귀합니다. 약 1분의 영상에서 접근부터 물리 파지·배치까지 이어지는 작업을 볼 수 있습니다.

[![시연 미리보기](docs/assets/demos/short.jpg)](docs/media/RBY1_Short_Common_20261104.mp4)

[영상 파일 보기·다운로드](docs/media/RBY1_Short_Common_20261104.mp4)

<details>
<summary><strong>두 테이블 사이 연속 운반</strong> · 3분 19초</summary>

<a id="두-테이블-사이-연속-운반"></a>

빨간 캔을 분홍 박스로, 파란 캔을 노란 박스로 옮깁니다. 두 명령을 한 시뮬레이션에서 이어서 수행하며, 주행에서 전신 접근 제어로 인계하는 구간을 보여줍니다.

[![시연 미리보기](docs/assets/demos/two-tables.jpg)](docs/media/RBY1_Long_Common_20261104.mp4)

[영상 파일 보기·다운로드](docs/media/RBY1_Long_Common_20261104.mp4)

</details>

<details>
<summary><strong>카트 투입과 싱크대 정리</strong> · 3분 38초</summary>

<a id="카트-투입과-싱크대-정리"></a>

빨간 캔을 청소 카트 왼쪽 통에 버리고, 사과·오렌지·라임을 싱크대 바구니에 담습니다. 카트 장면과 후속 과일 실행을 연결한 편집본입니다.

[![시연 미리보기](docs/assets/demos/cart-sink.jpg)](docs/media/RBY1_Cart_Sink_Common_20261104.mp4)

[영상 파일 보기·다운로드](docs/media/RBY1_Cart_Sink_Common_20261104.mp4)

</details>

<details>
<summary><strong>베이스·몸통·팔 협응</strong> · 53초</summary>

<a id="베이스몸통팔-협응"></a>

높이와 거리가 다른 손끝 목표 다섯 개에 도달합니다. 베이스 이동, 몸통 높이 조절과 팔 제어가 함께 이뤄지는 구간을 보여줍니다.

[![시연 미리보기](docs/assets/demos/whole-body.jpg)](docs/media/RBY1_Whole_Body_Reach_20261104.mp4)

[영상 파일 보기·다운로드](docs/media/RBY1_Whole_Body_Reach_20261104.mp4)

</details>

<details>
<summary><strong>움직이는 손 위의 사과 파지</strong> · 14초</summary>

<a id="움직이는-손-위의-사과-파지"></a>

시뮬레이션의 손이 원운동을 계속하는 동안 사과를 잡고 약 10.9cm 들어 올렸습니다. 로봇뷰, RViz와 Top View를 함께 보여주는 로컬 진단 영상입니다.

[![시연 미리보기](docs/assets/demos/moving-hand.jpg)](docs/media/RBY1_Moving_Hand_Apple_20261117.mp4)

[영상 파일 보기·다운로드](docs/media/RBY1_Moving_Hand_Apple_20261117.mp4)

</details>

<details>
<summary><strong>굴러가는 사과 추적·파지</strong> · 17초</summary>

<a id="굴러가는-사과-추적파지"></a>

상판 위를 굴러가는 사과를 RGB-D로 추적해 움직이는 상태에서 잡고 약 10.75cm 들어 올렸습니다. 이 영상의 RViz 화면은 같은 성공 실행의 기록을 재생한 화면입니다.

[![시연 미리보기](docs/assets/demos/rolling-apple.jpg)](docs/media/RBY1_Rolling_Apple_Grasp_20261117.mp4)

[영상 파일 보기·다운로드](docs/media/RBY1_Rolling_Apple_Grasp_20261117.mp4)

</details>

앞의 네 영상은 2026-11-04의 3090 Ti 로컬 시연이며, 동적 사과 두 영상은 2026-11-17의 후속 로컬 진단입니다. [영상 파일·해시·검증 범위](docs/DEMOS.md)를 확인할 수 있습니다. ROS 2 Task/Plan 경로와 영상별 실행 환경을 구분합니다.

## 주요 기능

- **자연어 작업 해석** — Ollama의 Gemma 3 4B로 물체·목적지와 작업 순서를 해석합니다.
- **RGB-D 인식과 공간 메모리** — 고정 카메라의 YOLOE11s 검출과 깊이 기반 기하 계산으로 물체의 3D 위치를 추정하고, 관측을 `SemanticMapDB`에 저장·조회합니다.
- **경로 계획과 주행** — 자체 C++ global planner 연동 경로와 Nav2 주행 참조 경로를 제공합니다. 실행 구성은 [전역 경로 계획](docs/USV_GLOBAL_INTEGRATION.md)과 [시스템 구조](docs/architecture/README.md)에 정리돼 있습니다.
- **전신 협응과 물리 조작** — 베이스·몸통 Z/yaw·팔을 조율하고, 그리퍼 접촉과 실측 상태로 파지·들기·배치를 판정합니다.
- **ROS 2 작업 오케스트레이션** — Task/Plan Action, 제어권 lease와 SDK 소유권 잠금으로 실행·취소·정리 과정을 관리합니다.

## 시스템 구조

<p align="center">
  <img src="docs/assets/rby1-system-architecture.png" alt="Thor의 언어·인식·공간 메모리·작업 제어와 3090 Ti의 제조사 Docker·Isaac Sim·SDK 서버·센서 IO를 연결한 시스템 구조도" width="100%">
</p>

[구조도 원본 · HTML Canvas](docs/assets/rby1-system-architecture.html)

위 그림은 Thor 통합 작업 경로입니다. ROS 2는 관측·작업 요청과 상태를 연결하고, 로봇의 관절·베이스 명령과 로봇 상태는 RBY1 SDK로 주고받습니다. Nav2는 주행 참조를 제공하며, 실제 SDK 명령 스트림은 한 실행기가 소유합니다.

[패키지 구조](docs/architecture/README.md) · [Task/Plan 실행 흐름](docs/architecture/TASK_ORCHESTRATION_V030.md) · [메시지·서비스·액션 계약](docs/architecture/INTERFACES.md)

## 간단 실행

아래 명령은 **ROS·SDK·모델·장면 에셋과 장비별 설정이 준비된 기존 3090 Ti·Thor 환경**에서 실행합니다. 최초 설치는 [설치 및 연결 안내](docs/INSTALLATION.md), [3090 Ti 배포 안내](deploy/3090/README.md)와 [Thor 배포 안내](deploy/thor/README.md)를 따릅니다.

3090 Ti 데스크톱에서 터미널 네 개를 열고, 각 터미널의 저장소 루트에서 실행합니다.

```bash
# 터미널 A · 시뮬레이터 시작 후 "Simulator ready" 확인
bash scripts/rby1.sh sim

# 터미널 B · 카메라와 시뮬레이터 게이트웨이
bash scripts/rby1.sh io

# 터미널 C · SSH로 Thor 시스템 시작
bash scripts/thor.sh thor

# 터미널 D · 준비 검사를 마친 뒤 작업 요청
bash scripts/thor.sh task "빨간 캔을 노란색 박스에 넣어줘"
```

간편 실행 스크립트는 기존 설치본과 모델을 사용합니다. 장비별 경로·주소·인터페이스를 설정하는 방법과 종료 순서는 [간단 실행 방법](scripts/QUICK_START.md)을 참고하세요. `io`와 `thor` 명령은 시뮬레이터 동작 요청을 활성화하며, 마지막 명령은 실제 시뮬레이션 작업을 실행합니다.

연락용 이메일과 특정 장비의 경로·주소는 공개 파일에서 분리했습니다. 실제 접속 값은 Git에서 제외한 로컬 설정에 둡니다. [장비별 설정과 기존 환경 유지](docs/PUBLICATION_PRIVACY.md)

성공 기준은 **캔의 박스 내부 배치 → 공통 준비 자세 복귀 → SDK 정리·센서 복구 → Task Action `SUCCEEDED`**입니다. 카메라 렌더링은 동작 중 해제됐다가 종료 후 복구될 수 있습니다.

## 문서

| 목적 | 문서 |
| --- | --- |
| 시스템·노드·제어·토픽의 전체 설명 | **[RBY1 사용자 매뉴얼 PDF](docs/manual/RBY1%20사용자%20매뉴얼.pdf)** |
| 설치된 환경에서 일상 실행 | [간단 실행 방법](scripts/QUICK_START.md) |
| 소스 준비와 최초 설치·연결 | [설치 및 연결 안내](docs/INSTALLATION.md) · [3090 Ti](deploy/3090/README.md) · [Thor](deploy/thor/README.md) |
| ROS 2 패키지와 작업 API | [아키텍처](docs/architecture/README.md) · [Task/Plan](docs/architecture/TASK_ORCHESTRATION_V030.md) · [인터페이스](docs/architecture/INTERFACES.md) |
| 폴더의 역할 | [디렉터리 구조](docs/FOLDER_LAYOUT.md) |
| 장면·모델 외부 에셋 준비 | [에셋 출처와 준비](docs/ASSET_SOURCES.md) · [탕비실 Scene](docs/PANTRY_SCENE.md) |
| 영상 파일과 검증 범위 | [시연 카탈로그](docs/DEMOS.md) · [영상 해시 목록](docs/media/demo_manifest.json) |

## 지원 범위

단거리 캔 옮기기, 두 테이블 연속 운반, 카트 투입과 싱크대 과일 정리를 기존 ROS 2 Task/Plan 경로로 연결합니다. 동적 사과 시연은 별도의 로컬 진단 결과입니다. 영상의 실행 환경과 범위는 [시연 안내](docs/DEMOS.md)를 확인하세요.

지원 물체·목적지와 작업 순서는 [Task/Plan 계약](docs/architecture/TASK_ORCHESTRATION_V030.md)을 따릅니다. 임의의 물체·시작 자세·목적지 조합에 대한 성공을 보장하는 것은 아니며, 실행 직전 관측·기하·충돌·제어권 검사를 수행합니다.

## 라이선스와 외부 구성 요소

프로젝트 자체 코드는 **[AGPL-3.0-only](LICENSE)**로 제공합니다.
적용 범위와 예외는 [라이선스 안내](LICENSING.md), 외부 코드·모델·에셋의 원래 조건과 원문은 [외부 라이선스 고지](THIRD_PARTY_NOTICES.md)에 있습니다.

기존 자체 전역 경로 계획기도 AGPL-3.0-only로 제공하며, 기존 parser·Semantic DB는 MIT 허가와 저작권 고지를 유지합니다. [구성 요소별 라이선스·배포 범위](docs/THIRD_PARTY_COMPONENTS.md)를 참고하세요. 현재 저장소는 **Private으로 유지**합니다.

제조사 시뮬레이터·SDK, 모델 가중치와 장면 에셋에는 각 배포처의 라이선스가 적용됩니다. **MobileCLIP 모델과 Lightwheel 에셋의 비상업 조건은 별도로 유지**됩니다. 외부 USD·텍스처와 모델 가중치는 환경에 맞게 별도로 준비합니다. 장면 에셋과 그리퍼 모델의 출처·준비 방법은 [에셋 안내](docs/ASSET_SOURCES.md), 영상·캡처의 출처는 [미디어 고지](docs/MEDIA_ATTRIBUTION.md), 제조사 Docker 구성과 수정분은 [시뮬레이터 안내](docs/simulator/README.md)를 참고하세요.

[주요 구성 요소별 라이선스와 배포 범위](docs/THIRD_PARTY_COMPONENTS.md)

## 문의 및 지원

**이메일·전화·개인 메시지 등 개별 연락을 통한 문의 및 기술 지원은 받지 않습니다.** 사용 방법과 시스템 구성은 이 README와 [사용자 매뉴얼](docs/manual/RBY1%20사용자%20매뉴얼.pdf)을 참고해 주세요.
