# Thor 배포

Thor는 자연어 해석, 인식, 공간 메모리, Nav2와 Task/Plan 실행을 담당합니다. 3090 Ti에서 Isaac Sim과 RGB-D·게이트웨이를 실행하고, Thor의 제어기가 유선 연결을 통해 SDK를 사용합니다. [두 장비의 역할과 토픽](../../docs/architecture/README.md)

## 준비

- **Thor ARM64의 Jazzy/Pixi 환경**을 준비합니다. ROS Python 3.14, ROS 2 launch·rclpy·rosidl, CycloneDDS, CMake·C/C++ 빌드 도구와 setuptools가 필요합니다. 기본 접근 경로 계산에는 OpenCV 및 nlohmann-json 개발 패키지가 필요합니다. Ubuntu에서는 `libopencv-dev`와 `nlohmann-json3-dev`를 설치합니다.
- **별도 Nav2 Pixi 환경**은 저장소의 manifest와 lock으로 설치합니다. Jazzy는 `deploy/thor/jazzy/`의 잠금 파일로 설치합니다. 두 ROS 환경과 SDK 가상환경은 각각 사용합니다.
- **SDK Python 3.12**에는 기존 Thor용 RBY1 SDK와 제어 백엔드 의존성이 필요합니다. 아래 잠금 버전으로 SDK 가상환경을 만들고 이 Python 실행 파일을 설정에 지정합니다. 플랫폼별 RBY1 SDK 휠이 필요한 경우 같은 버전의 ARM64 휠을 속한 배포처에서 준비합니다.
- **인식과 언어**에는 Thor ROS Python 3.14에서 사용할 YOLOE 의존성, 프로젝트의 YOLOE·MobileCLIP 모델 파일, Gemma 3 4B를 제공하는 Ollama가 필요합니다. 인식 의존성을 별도 경로에 설치했다면 `RBY1_PERCEPTION_DEPS`에 지정합니다. 검증에 사용한 ARM64 인식 패키지 버전은 [requirements-perception.txt](requirements-perception.txt)에 기록했습니다. 호환되는 Python 3.14 휠로 별도 대상 디렉터리에 설치한 후 이 디렉터리를 설정에 지정합니다. [모델·환경 준비](../../docs/INSTALLATION.md#3-thor--빌드-후-파이프라인-시작)
- **3090 Ti**에서는 Isaac Sim을 시작해 공통 준비 자세와 SDK Idle을 확인한 뒤 Humble의 sim IO로 카메라·게이트웨이를 연결합니다. 사용할 장면에서 내보낸 충돌 형상 파일과 그 SHA-256도 Thor에 전달합니다. [Isaac Sim 준비](../../docs/ASSET_SOURCES.md) · [3090 Ti sim IO](../3090/README.md)

## 설정과 빌드

저장소 루트에서 시작합니다. ROS 배포판이 활성화되지 않은 Bash에서 아래 명령을 실행합니다.

```bash
mkdir -p "$HOME/.config/rby1"
cp deploy/thor/config.example.bash "$HOME/.config/rby1/thor.bash"
cp deploy/thor/cyclonedds.example.xml "$HOME/.config/rby1/thor-cyclonedds.xml"
export RBY1_THOR_CONFIG="$HOME/.config/rby1/thor.bash"

pixi install --locked --manifest-path deploy/thor/jazzy/pixi.toml
python3.12 -m venv "$HOME/.local/share/rby1/sdk-venv"
"$HOME/.local/share/rby1/sdk-venv/bin/python" -m pip install -r deploy/thor/requirements-sdk.txt

(
    cd ros2_ws/src/rby1_navigation/environment
    pixi install --locked
)
```

복사한 설정 파일을 편집합니다.

| 설정 | 넣을 값 |
| --- | --- |
| `RBY1_THOR_ROS_PREFIX` | Jazzy/Pixi 환경의 절대 경로. 위 설치의 기본 경로는 `deploy/thor/jazzy/.pixi/envs/default`입니다. |
| `RBY1_THOR_NAV_PREFIX` | 위에서 설치한 별도 Nav2 `.pixi/envs/default`의 절대 경로 |
| `RBY1_SDK_PYTHON` | SDK가 설치된 Python 3.12 실행 파일의 절대 경로 |
| `RBY1_THOR_INTERFACE` | Thor에서 시뮬레이터와 직접 연결한 유선 인터페이스 이름 |
| `RBY1_THOR_DDS_PEER` | 3090 Ti 유선 링크의 IPv4 주소 |
| `RBY1_SDK_ADDRESS` | 3090 Ti SDK의 링크 로컬 주소를 `[IPv6%인터페이스]:50051` 형식으로 입력 |
| `RBY1_THOR_DDS_PROFILE` | 복사한 CycloneDDS XML의 절대 경로. XML의 네트워크 인터페이스 이름도 맞춥니다. |
| `RBY1_COLLISION_GEOMETRY_JSON`, `RBY1_COLLISION_GEOMETRY_SHA256` | 장면에서 내보낸 충돌 형상 파일의 절대 경로와 기록된 SHA-256 |
| `RBY1_OLLAMA_URL` | Ollama 채팅 URL. 기본값은 `http://127.0.0.1:11434/api/chat`입니다. |
| `RBY1_THOR_ROS_DOMAIN_ID` | 3090 Ti와 같은 ROS 도메인. 기본값은 1이며, 별도 검증에는 독립 도메인을 사용할 수 있습니다. |
| `RBY1_THOR_WORK_DIR` | 빌드와 설치에 쓸 절대 경로. 기본값은 저장소의 `runtime/thor_deploy`입니다. |

```bash
bash deploy/thor/build.bash
```

개발 패키지를 별도 경로에 풀어 쓴다면 그 설치 경로를 `CMAKE_PREFIX_PATH`에 포함합니다. 설치 스크립트는 전역 경로 플래너와 Jazzy IDL을 네이티브 빌드한 뒤 Task/Plan 관련 Python 패키지를 설치하고, 별도 Nav2 환경에 `rby1_navigation`을 설치합니다. 호스트 환경과 모델은 준비 단계에서 지정한 설치를 사용합니다.

## 실행

```bash
bash deploy/thor/run.bash /absolute/path/to/new-run-directory
```

기본 실행은 Task 및 제어권 요청의 동작 권한을 비활성화합니다. 다른 Bash에서 같은 `RBY1_THOR_CONFIG`를 export하고, `source deploy/thor/environment.bash` 후 `ros2 action list`로 인터페이스를 확인할 수 있습니다.

시뮬레이터 준비 자세, 센서·게이트웨이와 유선 경로, 단일 SDK 소유권을 확인한 실험에서는 위 명령에 `--enable-motion`을 붙여 동작을 허용할 수 있습니다. 요청 원장은 실행 디렉터리에 남습니다. 독립 시험마다 새 디렉터리를 쓰고 해당 실행의 결과를 보존합니다. [Task/Plan 사용법](../../docs/architecture/TASK_ORCHESTRATION_V030.md)


## 대표 시뮬레이션 확인

3090 Ti에서 카메라·게이트웨이와 공통 준비 자세를 확인한 뒤, 별도 Thor 터미널에서 본인의 설정을 적용해 Task를 제출합니다.

```bash
export RBY1_THOR_CONFIG="$HOME/.config/rby1/thor.bash"
source deploy/thor/environment.bash
output="$(mktemp -d)/red-can"
"$RBY1_ROS_PYTHON" -m rby1_task_orchestrator.client     '빨간 캔을 노란색 박스에 넣어줘' --output "$output"
```

클라이언트의 `result.json`에서 `success`를 확인합니다. 실행 디렉터리의 Skill 결과에는 배치, 준비 자세 복귀, SDK 정리, 센서 복구가 기록됩니다. 다음 실행을 시작하기 전에는 같은 ROS 도메인의 이전 파이프라인을 터미널에서 종료합니다.
