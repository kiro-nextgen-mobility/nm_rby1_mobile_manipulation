# C++ 전역 경로 계획기

기존 C++ 전역 경로 계획 코어를 `integrations/usv_global_planner/`에서 연동합니다. 점유지도에 대해 경로를 생성하고, 기존 베이스·몸통·팔 협응 실행기에 주행 참조를 제공합니다. 원본 출처와 수정 범위는 해당 폴더의 `PROVENANCE.json`에 있습니다.

## 구성

- `scripts/build_usv_global.sh`: 코어와 JSON 어댑터 빌드. 결과는 `runtime/usv_global/build/`에 생성됩니다.
- `tools.usv_global_path`: 지도 좌표 변환, 장애물·여유 거리와 시작·목표 검사, C++ 경로 생성·검사.
- `tools.follow_global_path`: 베이스 단독 경로 추종 도구. 실제 SDK 명령을 전송합니다.
- `tools.global_handoff`, `tools.run_frozen_blend`: 전역 경로 참조에서 기존 로컬 접근 제어로 인계.
- `rby1_navigation`: 연속 운반 중 사용하는 Nav2 참조 서버. 실제 SDK 스트림은 통합 실행기가 소유합니다.

## 빌드와 경로 생성

```bash
bash scripts/build_usv_global.sh
.venv_ros/bin/python -m tools.usv_global_path --start 4.846 -1.795 --goal 5.55 0.65
```

`--start`를 지정하면 시뮬레이터 상태 조회 없이 지도에서 경로를 계산합니다. 생략하면 현재 베이스 위치를 읽습니다. 경로 생성만으로 로봇이 움직이지 않습니다. 다음 명령은 베이스 주행을 실행하므로 준비된 시뮬레이터와 단일 SDK 제어권이 필요합니다.

```bash
.venv_ros/bin/python -m tools.follow_global_path --goal 5.55 0.65
# 주행 중 정지 요청
touch runtime/global_follow/stop
```

호환 코어의 위치를 바꾸려면 `RBY1_USV_SOURCE`를 지정합니다. 지도는 `assets/maps/pantry_20261023/`의 이미지·YAML을 사용하며, 경로와 주행 출력은 `runtime/`에서 확인합니다.

전역 주행 참조와 로컬 접근 참조의 전환은 같은 SDK 소유권 안에서 수행됩니다. 내비게이션과 조작 실행기를 동시에 SDK에 연결하지 않습니다. 정적 지도에 대한 경로 검사와 실제 물체 접촉·파지 판정은 별개의 검사입니다.

[시스템 구조](architecture/README.md) · [제어권 계약](architecture/INTERFACES.md) · [외부 소스와 라이선스](THIRD_PARTY_COMPONENTS.md)
