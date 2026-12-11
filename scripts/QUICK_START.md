# 간단 실행 방법

기존 3090 Ti·Thor 설치 환경을 사용하는 실행 wrapper입니다. 모델·가상환경·ROS 설치본을 새로 설치하는 스크립트는 아닙니다.

처음 설정하는 장비에서는 `scripts/rby1.local.env.example`을 `scripts/rby1.local.env`로 복사한 뒤 해당 장비의 값을 입력합니다. 이 로컬 파일은 Git에서 제외됩니다. 3090 Ti에는 `RBY1_THOR_SSH`와 `RBY1_THOR_ROOT`, Thor에는 `RBY1_THOR_DDS_PEER`와 `RBY1_SDK_ADDRESS` 등 실제 유선 설정이 필요합니다. `deploy/thor/environment.bash`를 쓰는 배포 환경은 기존 `RBY1_THOR_CONFIG`를 사용합니다. [공개용 설정과 기존 환경 유지](../docs/PUBLICATION_PRIVACY.md)

3090 Ti 데스크탑에서 터미널 4개를 열고, 각 터미널에서 프로젝트 루트로 이동합니다.

```bash
cd /path/to/nm_rby1_mobile_manipulation
```

1. 터미널 A — 시뮬레이터를 시작하고 `Simulator ready`를 기다립니다.
   ```bash
   bash scripts/rby1.sh sim
   ```
2. 터미널 B — 카메라·게이트웨이를 시작합니다.
   ```bash
   bash scripts/rby1.sh io
   ```
3. 터미널 C — SSH로 Thor 통합 시스템을 시작합니다. 비밀번호는 요청 시 입력합니다.
   ```bash
   bash scripts/thor.sh thor
   ```
4. 터미널 D — 준비 검사와 노드 시작 후 실제 작업을 요청합니다.
   ```bash
   bash scripts/thor.sh task "빨간 캔을 노란색 박스에 넣어줘"
   ```

`io`는 그리퍼·렌더 요청을, `thor`는 motion을 활성화합니다. Task 요청은 실제 시뮬레이터 동작을 수행합니다. 종료는 작업 완료 후 C → B → A 순서로 Ctrl+C를 누르고 기다립니다. 같은 시연을 초기 배치부터 반복하려면 새 baseline으로 시작합니다. 새 지시는 이전 작업 완료 후 같은 Task 클라이언트로 요청할 수 있지만, 이번 wrapper 검증은 단거리 한 작업 기준입니다.

## 경로와 준비 검사

- SSH 대상과 원격 체크아웃 경로는 `RBY1_THOR_SSH`, `RBY1_THOR_ROOT`로 지정합니다. 비밀번호·키는 저장하지 않습니다.
- `scripts/rby1.local.env.example`을 `scripts/rby1.local.env`로 복사해 장비별 경로를 지정할 수 있습니다. 로컬 설정은 Git에서 제외됩니다.
- 기본 ROS 설치본은 3090 Ti의 `runtime/ros2_modular_v020_20261110/install/setup.bash`, Thor의 `runtime/orchestration_20261111/environment.bash`입니다. 이 설치 산출물은 저장소 복제만으로 생성되지 않습니다.
- 3090 Ti의 유선 DDS 프로파일과 domain 1을 명시합니다. 인터페이스 `enp3s0`, Thor의 `enP2p1s0`·SDK 주소는 기존 장비 구성을 전제로 합니다.
- 기본 카메라는 table1, 480×360·1Hz입니다. 다른 작업은 `RBY1_CAMERAS`, 필요한 `RBY1_FULL_CAMERAS`를 지정해야 합니다.
- Thor 시작 전 저장된 Ollama·Gemma 모델, coherent RGB-D 3세트와 5초 연속 장면 갱신을 검사합니다. 모델이나 영상이 없으면 동작 서버를 시작하지 않습니다.
- 기본 Ollama 경로가 다르면 `RBY1_OLLAMA_BIN`, `RBY1_OLLAMA_MODELS`를 지정합니다. 다운로드를 자동으로 수행하지 않습니다.
- sim/io/thor 중복 실행은 잠금으로 거부합니다. 영구 그리퍼 요청 원장은 삭제하거나 새 파일로 대체하지 않습니다.

동작 없는 설치 점검은 해당 장비에서 `bash scripts/rby1.sh check io` 또는 `bash scripts/rby1.sh check thor`로 수행합니다. 이 점검만으로 네트워크·장면의 live 준비 상태가 검증되지는 않습니다. 실행 명령만 보려면 `bash scripts/rby1.sh --dry-run thor`를 사용합니다.

## 실행 시 확인

최종 결과는 캔의 상자 내부 배치, 준비 자세 복귀, SDK 정리와 센서 복구가 완료된 뒤 `SUCCEEDED`여야 합니다. 작업 중에는 카메라 렌더를 해제하고 종료 후 복구할 수 있습니다. 다른 작업 영역을 사용하려면 해당 카메라·목적지·충돌 형상을 함께 준비합니다.
