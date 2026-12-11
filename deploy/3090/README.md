# 3090 Ti 시뮬레이터 호스트

3090 Ti는 Isaac Sim, SDK 시뮬레이터, RGB-D 카메라 발행과 시뮬레이터 게이트웨이를 실행합니다. Thor는 자연어 요청·관측·계획과 SDK 동작 스트림을 담당합니다. 두 장비에서 같은 소스 버전의 `rby1_interfaces`를 각각 빌드합니다. [Task/Plan 계약](../../docs/architecture/TASK_ORCHESTRATION_V030.md)

## 준비와 빌드

- x86_64 Linux에 ROS 2 Humble, Python 3.10, colcon, CMake, Cyclone DDS RMW를 준비합니다. Ubuntu 22.04의 ROS Humble 환경에서는 `ros-humble-rmw-cyclonedds-cpp`와 `python3-colcon-common-extensions` 패키지를 사용할 수 있습니다.
- NVIDIA 드라이버와 Docker의 GPU 실행 환경을 준비합니다. 시뮬레이터 스크립트는 `rainbowroboticsofficial/rby1-sim-isaac:0.10.7-a_v1.2-isaac6.1.0-r1`을 사용합니다.
- 저장소 루트에서 아래 명령을 실행합니다. `setup_simulator.sh`는 저장소가 고정한 서브모듈에 Pantry·그리퍼 브리지 패치를 적용합니다. Humble이 다른 위치에 설치된 경우 `RBY1_HUMBLE_SETUP`을 지정할 수 있습니다.

```bash
git submodule update --init --recursive
bash scripts/setup_ros_python.sh
.venv_ros/bin/python -m pip install 'usd-core==26.8' 'requests>=2.25,<3'
bash scripts/setup_simulator.sh
bash deploy/3090/build.sh
```

USD 장면을 생성할 때는 위의 `usd-core`를 사용하고, Lightwheel 에셋을 받는 도구는 `requests`를 사용합니다.

기본 colcon 출력은 `runtime/deploy_3090/`입니다. 다른 경로를 쓸 때는 빌드와 기동 양쪽에서 같은 `RBY1_3090_BUILD_ROOT`를 지정합니다. 검증용 설치에서는 소스 폴더 밖에서도 인터페이스와 launch 인자가 표시되는지 확인합니다.

```bash
repo="$(pwd)"
build_root="${RBY1_3090_BUILD_ROOT:-$repo/runtime/deploy_3090}"
source "${RBY1_HUMBLE_SETUP:-/opt/ros/humble/setup.bash}"
source "$build_root/install/setup.bash"
(
    cd /tmp
    ros2 interface show rby1_interfaces/action/ExecuteTask
    ros2 interface show rby1_interfaces/action/ExecutePlan
    ros2 run rby1_bringup contract_check
    ros2 launch rby1_bringup sim_io.launch.py --show-args
)
```

## 장면과 시뮬레이터

NVIDIA 에셋 및 Lightwheel 입력은 각 호스트에서 라이선스 조건에 따라 준비합니다. `RBY1_ISAAC_ASSET_ROOT`에는 다운로드한 `Isaac/Props` 디렉터리를, `RBY1_LIGHTWHEEL_ROOT`에는 Lightwheel 입력 디렉터리를 지정합니다. 과일 시나리오는 로컬 과일 에셋도 사용합니다. [에셋 출처와 장면 준비 순서](../../docs/ASSET_SOURCES.md)

시뮬레이터 시작 전에 에셋 준비와 Pantry 장면 생성을 완료합니다. 다음 명령은 저장소 루트에서 실행합니다. `ISAAC_HOST_DIR`과 `DISPLAY`는 호스트에 맞게 지정할 수 있습니다. 전체 동작 검증에서는 게이트웨이 명령 전달 대상인 기본 컨테이너 이름 `rby1-research-isaac61`을 사용합니다. 내부 UDP 5005·5006 및 SDK TCP 50051은 시뮬레이터가 사용하는 포트입니다.

```bash
source scripts/env.sh
"$RBY1_PYTHON" -m tools.configure_weekend_scene --mission baseline
bash scripts/run_contact_sim.sh --render-hz 15
```

`run_contact_sim.sh`는 물리 그리퍼를 켜고 SDK가 준비되면 공통 준비 자세를 초기화합니다. SDK TCP 50051과 이번 기동에서 갱신된 `runtime/ready_pose_result.json`의 `FinishCode.Ok`를 확인합니다. 준비 자세 초기화 없이 센서만 점검하려면 **별도로 시작하는 시뮬레이터**의 기동 명령 앞에 `RBY1_APPLY_READY_POSE=0`을 지정합니다. [시작·종료 순서](../../scripts/QUICK_START.md)

## 연결과 읽기 전용 검증

실험용 유선 네트워크에서 두 호스트의 ROS 도메인과 RMW를 맞춥니다. 여러 네트워크 인터페이스가 있는 장비에서는 `CYCLONEDDS_URI`에 해당 호스트의 유선 설정을 지정합니다. Thor의 SDK 주소는 3090 Ti의 해당 실험망 주소와 TCP 50051로 설정합니다.

다음은 별도 도메인과 토픽 이름으로 실행하는 읽기 전용 점검입니다. 동일한 도메인과 RMW를 사용해 3090 Ti에서 먼저 조회하고, 이어서 Thor에서도 같은 토픽을 한 번씩 수신해 유선을 확인합니다.

```bash
export ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
probe_dir="$(mktemp -d)"
RBY1_3090_LEDGER_FILE="$probe_dir/gripper_ledger.json" \
    bash deploy/3090/launch-io.sh \
    topic_root:=/rby1_modular_probe node_namespace:=rby1_modular_probe \
    cameras:=table1 camera_hz:=1.0 pixel_stride:=2 enable_commands:=false
```

별도 터미널에서 해당 호스트의 ROS 환경과 같은 DDS 변수를 적용한 뒤 확인합니다.

```bash
export ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 topic list -t
timeout 20s ros2 topic echo --once --no-arr --qos-reliability best_effort \
    /rby1_modular_probe/cameras/table1/color/image_raw sensor_msgs/msg/Image
timeout 20s ros2 topic echo --once --qos-reliability best_effort \
    /rby1_modular_probe/sim/gateway_status std_msgs/msg/String
```

카메라 메시지에 새 시각이 들어오고 게이트웨이의 `commands_enabled`가 `false`인지 확인합니다. 같은 방식으로 깊이 영상, `camera_info`, `frame_metadata`, `scene_state`도 조회합니다. 읽기 전용 점검을 종료하고 운영용 기동 단계로 넘어갑니다.

## Thor + 3090 Ti 통합 실행

현재 장면을 기준으로 Thor의 충돌 검사에 쓸 형상을 내보냅니다. 시뮬레이터에 사용한 USD 장면과 로봇 모델을 준비한 체크아웃에서 실행합니다.

```bash
source scripts/env.sh
"$RBY1_PYTHON" deploy/3090/export-collision-geometry.py /absolute/path/to/collision-geometry.json
```

출력한 JSON과 함께 표시된 SHA-256을 Thor 실행 설정에 입력합니다. [Thor 설정](../thor/README.md)

Thor 환경과 일치하는 운영 도메인을 사용합니다. 기본값은 `1`입니다. 3090 Ti에서 새 시뮬레이터 장면과 준비 자세를 확인한 뒤 아래와 같이 게이트웨이 명령 전달을 명시적으로 활성화합니다.

```bash
export ROS_DOMAIN_ID=1 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
bash deploy/3090/launch-io.sh enable_commands:=true \
    'cameras:=table1 table2 cart sink' camera_hz:=1.0 pixel_stride:=2 \
    reliable_cameras:=true
```

`RBY1_3090_LEDGER_FILE` 기본 경로는 `runtime/thor_network/gripper_ledger.json`입니다. 장비 설정에 지정한 기존 원장은 기동 간 유지합니다. 출발 전에 Thor에서 카메라 수신과 SDK Idle을 확인한 뒤 [Task/Plan 실행 절차](../../docs/architecture/TASK_ORCHESTRATION_V030.md#실행)를 따릅니다. 여러 카메라의 해상도와 프레임률은 유선 대역폭과 수신 결과를 보고 조정합니다.
