# 최초 설치와 두 장비 연결

자체 코드는 [AGPL-3.0-only](../LICENSE), 외부 모델·에셋은
[각 배포처의 조건](../THIRD_PARTY_NOTICES.md)을 따릅니다.
특히 MobileCLIP 모델은 비상업 연구용, Lightwheel 에셋은 CC BY-NC 4.0이므로
설치·다운로드 전에 적용 범위를 확인하세요. 가중치·원본 USD·텍스처 팩은 Git에 포함하지 않습니다.

Thor와 3090 Ti에서 소스를 준비하고 설치·연결하는 절차입니다. 장비별 최신 설정은 [3090 Ti 배포 안내](../deploy/3090/README.md)와 [Thor 배포 안내](../deploy/thor/README.md)를 함께 확인하세요.

이미 구축된 환경의 네 터미널 실행 방법은 [간단 실행 방법](../scripts/QUICK_START.md)에 있습니다. 해당 스크립트의 기본 경로를 새 설치 환경에 맞게 설정해야 합니다.

Thor에서 자연어 지시를 보내고, 3090 Ti의 Isaac Sim에서 RBY1이 빨간 캔을 노란 박스에 넣는지 확인합니다. 소스를 받은 뒤에는 각 명령을 해당 장비의 저장소 루트에서 Bash로 실행합니다.

## 1. 준비물과 소스 받기

| 준비물 | 필요한 환경 |
| --- | --- |
| 3090 Ti · x86-64 | ROS 2 Humble, Python 3.10, NVIDIA 드라이버와 Docker GPU 환경, 로컬 NVIDIA Isaac·Lightwheel 장면 에셋. [3090 Ti 설치](../deploy/3090/README.md#준비와-빌드) · [에셋 준비](ASSET_SOURCES.md#prepare-local-assets) |
| Thor · ARM64 | ROS 2 Jazzy와 별도 Nav2 Pixi 환경, RBY1 SDK Python 3.12, 인식 의존성과 YOLOE·MobileCLIP 가중치, Ollama `gemma3:4b`. [Thor 설치](../deploy/thor/README.md#준비) |
| 공통 | 소스 저장소 접근과 두 장비의 유선 연결. 양쪽에서 Cyclone DDS와 같은 ROS 도메인을 사용합니다. 아래 예시는 도메인 `1`입니다. |

두 장비에서 같은 `main` 커밋을 사용합니다. 아래 명령을 실행한 뒤 양쪽의 커밋 SHA가 같은지 확인하세요.

```bash
git clone --recurse-submodules --branch main https://github.com/kiro-nextgen-mobility/nm_rby1_mobile_manipulation.git
cd nm_rby1_mobile_manipulation
git rev-parse HEAD
```

## 2. 3090 Ti · 시뮬레이터와 센서 시작

`RBY1_ISAAC_ASSET_ROOT`를 로컬 에셋 팩의 `Isaac/Props` 경로로, `RBY1_LIGHTWHEEL_ROOT`를 Lightwheel 에셋을 받은 경로로 export합니다. Pantry 시작 시 싱크대 장면도 생성하므로 사과·오렌지·라임 에셋이 필요합니다. 아래 명령은 지정한 Isaac 에셋 팩에서 사과와 오렌지를 준비합니다. 라임은 기동 스크립트가 같은 팩에서 복사합니다. [에셋 경로와 다운로드 방법](ASSET_SOURCES.md#prepare-local-assets)

**터미널 A**에서 첫 빌드를 진행하고 Pantry 장면을 시작합니다.

```bash
bash scripts/setup_ros_python.sh
.venv_ros/bin/python -m pip install 'usd-core==26.8' 'requests>=2.25,<3'
bash scripts/setup_simulator.sh
bash deploy/3090/build.sh
```

Lightwheel 파일을 아직 받지 않았다면 이 시점에 [에셋 다운로드 절차](ASSET_SOURCES.md#prepare-local-assets)를 따릅니다. 같은 터미널에서 장면을 준비하고 시작합니다.

```bash
fruit_source="$RBY1_ISAAC_ASSET_ROOT/../../NVIDIA/Assets/ArchVis/Residential"
fruit_dir="assets/scenes/pantry/object_assets/Fruit"
mkdir -p "$fruit_dir/Apple/Textures" "$fruit_dir/Orange_01/Textures"
cp "$fruit_source/Food/Fruit/Apple.usd" "$fruit_dir/Apple/"
cp "$fruit_source/Food/Fruit/Textures/"apple_*.png "$fruit_dir/Apple/Textures/"
cp "$fruit_source/Decor/Tchotchkes/Orange_01.usd" "$fruit_dir/Orange_01/"
cp "$fruit_source/Decor/Tchotchkes/Textures/"orange_fruit_*.png \
    "$fruit_source/Decor/Tchotchkes/Textures/tree_bark_03_diff_2k.png" "$fruit_dir/Orange_01/Textures/"

bash scripts/setup_workcell_assets.sh
bash scripts/select_scene.sh pantry
source scripts/env.sh
"$RBY1_PYTHON" -m tools.configure_weekend_scene --mission baseline
bash scripts/run_contact_sim.sh --render-hz 15
```

터미널 A는 켜 둡니다. 이번 기동에서 `runtime/ready_pose_result.json`이 갱신되고 `finish_code`가 `FinishCode.Ok`인지 확인합니다. **터미널 B**에서 장면의 충돌 형상을 내보내고, JSON 파일을 Thor로 복사할 때 출력된 SHA-256도 함께 기록합니다. 이어서 같은 터미널에서 카메라와 게이트웨이를 시작합니다. 3090 Ti에 네트워크 인터페이스가 여러 개라면 유선 연결용 `CYCLONEDDS_URI`를 먼저 설정합니다. [연결 설정](../deploy/3090/README.md#연결과-읽기-전용-검증)

```bash
source scripts/env.sh
"$RBY1_PYTHON" deploy/3090/export-collision-geometry.py "$PWD/runtime/collision-geometry.json"

export ROS_DOMAIN_ID=1 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
bash deploy/3090/launch-io.sh enable_commands:=true \
    'cameras:=table1 table2 cart sink' camera_hz:=1.0 pixel_stride:=2 reliable_cameras:=true
```

## 3. Thor · 빌드 후 파이프라인 시작

첫 설치 시 Jazzy·Nav2 Pixi 환경과 SDK 가상환경을 만들고 예제 설정 파일을 복사합니다. YOLOE와 MobileCLIP 파일은 Thor 체크아웃의 `runtime/perception/yoloe11s/`에 둡니다. `~/.config/rby1/thor.bash`에는 설치 경로, 유선 인터페이스와 3090 Ti의 DDS·SDK 주소, 충돌 형상 JSON의 절대 경로와 SHA-256을 넣습니다. SDK 주소가 3090 Ti의 Isaac Sim을 가리키는지 확인하고 Cyclone DDS XML의 유선 인터페이스 이름과 도메인을 맞춥니다. [첫 설치 명령과 설정값](../deploy/thor/README.md#설정과-빌드)

**터미널 A**에서 빌드하고 두 테이블의 색상·깊이 영상과 시뮬레이터 SDK 상태를 확인합니다. 각 `echo`는 메시지가 수신되면 종료합니다.

```bash
export RBY1_THOR_CONFIG="$HOME/.config/rby1/thor.bash"
bash deploy/thor/build.bash
source deploy/thor/environment.bash
for camera in table1 table2; do
    for stream in color depth; do
        timeout 20s ros2 topic echo --once --no-arr --qos-reliability best_effort \
            "/rby1/cameras/$camera/$stream/image_raw" sensor_msgs/msg/Image
    done
done

"$RBY1_SDK_PYTHON" - <<'PY'
import os
import rby1_sdk as rby

robot = rby.create_robot(os.environ['RBY1_SDK_ADDRESS'], 'a')
if not robot.connect():
    raise SystemExit('Isaac Sim SDK connection failed')
state = robot.get_control_manager_state()
print(state.state, state.control_state)
PY
```

두 카메라의 색상·깊이 영상이 모두 수신되고, 준비 자세 확인과 SDK `Enabled / Idle` 확인이 끝나면 같은 터미널에서 파이프라인을 켭니다. 3090 Ti의 시뮬레이터와 게이트웨이는 계속 실행해 둡니다.

```bash
run_dir="$(mktemp -d)/red-can"
bash deploy/thor/run.bash "$run_dir" --enable-motion
```

## 4. Thor · 첫 지시와 성공 기준

**터미널 B**에서 `ros2 action list`를 실행해 `/rby1/tasks/execute`와 `/rby1/skills/execute_plan`이 표시되면 테스트 지시를 보냅니다.

```bash
export RBY1_THOR_CONFIG="$HOME/.config/rby1/thor.bash"
source deploy/thor/environment.bash
ros2 action list

output="$(mktemp -d)/red-can"
"$RBY1_ROS_PYTHON" -m rby1_task_orchestrator.client \
    '빨간 캔을 노란색 박스에 넣어줘' --output "$output"
cat "$output/result.json"
```

- `result.json`에서 Action의 `status`가 `4`(`SUCCEEDED`), `result.success`가 `true`입니다.
- Isaac Sim에서 빨간 캔이 노란 박스 안에 놓이고 RBY1이 준비 자세로 복귀합니다. Thor 실행 디렉터리의 Skill 결과에서 센서 복구와 SDK 정리도 확인할 수 있습니다.

