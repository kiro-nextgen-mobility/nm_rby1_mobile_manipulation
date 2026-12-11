# 프로젝트 디렉터리

실행 코드, 설치 구성과 사용자 문서의 위치를 설명합니다.

| 폴더 | 역할 |
| --- | --- |
| `ros2_ws/src/` | 언어·인식·공간 메모리·작업 관리·제어·내비게이션·시뮬레이터 IO의 ROS 2 패키지와 공통 인터페이스 |
| `tools/` | ROS 노드가 호출하는 인식·계획·SDK 제어 구현과 운영 도구 |
| `scripts/` | 시뮬레이터·시스템 실행, 환경 설정, 설치와 빌드 진입점 |
| `deploy/` | 3090 Ti/Humble와 Thor/Jazzy의 장비별 설치·빌드·환경 설정 |
| `assets/` | 로봇·그리퍼·카메라·장면 설정, 초기 목표, 지도와 RViz 설정 |
| `integrations/` | 기존 언어 파서·Semantic DB·C++ 전역 경로 계획기 연동 소스와 출처·라이선스 정보 |
| `vendor/` | 고정 버전의 제조사 시뮬레이터 Git submodule |
| `simulator_patches/` | 제조사 시뮬레이터에 적용하는 프로젝트 수정분 |
| `docs/` | 설치·시스템/API·장면·에셋 안내, 사용자 매뉴얼과 대표 시연 |

`runtime/`에는 실행 결과·상태·DB·로그·렌더 캐시와 설치 산출물이 생성됩니다. 로컬 가상환경, ROS 빌드 결과와 장비별 `scripts/rby1.local.env`는 Git에서 제외됩니다.

ROS launch는 패키지의 노드를 시작하고, 해당 노드는 `tools/`의 구현을 호출합니다. 따라서 `ros2_ws/src/`와 `tools/`를 함께 준비해야 합니다. `assets/goals/right_ee_goal.json`은 시뮬레이터 초기화에 사용하는 목표 템플릿입니다.

[간단 실행](../scripts/QUICK_START.md) · [최초 설치](INSTALLATION.md) · [시스템과 패키지](architecture/README.md)
