# 제조사 시뮬레이터 구성

제조사 소스는 `vendor/rby1-sim-isaac/` Git submodule로 관리합니다. 고정 revision은 `e2415548e5d6db712ecbff2074741b70261d0cbf`입니다.

`bash scripts/setup_simulator.sh`는 submodule을 준비하고 `simulator_patches/pantry_demo.patch`를 적용합니다. 이미 같은 수정분이 적용된 경우에는 유지하고, 알 수 없는 로컬 수정이 있으면 중단합니다.

`bash scripts/setup_gripper_model.sh`는 프로젝트의 그리퍼·카메라·장면 hooks를 설치합니다. 시뮬레이터에 필요한 초기 목표 템플릿은 `assets/goals/right_ee_goal.json`에서 가져옵니다. 외부 장면 에셋과 Docker 이미지는 별도로 준비합니다.

[패치 구성](../../simulator_patches/README.md) · [최초 설치](../INSTALLATION.md) · [에셋 준비](../ASSET_SOURCES.md) · [외부 구성 요소의 라이선스](../THIRD_PARTY_COMPONENTS.md)
