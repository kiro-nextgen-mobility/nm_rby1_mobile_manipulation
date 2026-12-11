# 제조사 시뮬레이터 수정분

원본: [RainbowRobotics/rby1-sim-isaac](https://github.com/RainbowRobotics/rby1-sim-isaac)

고정 revision: `e2415548e5d6db712ecbff2074741b70261d0cbf`. `vendor/rby1-sim-isaac/`의 submodule 포인터도 이 버전을 사용합니다.

## 기본 적용

```bash
bash scripts/setup_simulator.sh
bash scripts/setup_gripper_model.sh
```

`setup_simulator.sh`는 누적 수정분 `pantry_demo.patch`를 적용합니다. 프레임·로봇 상태 스냅샷, 그리퍼 물리·접촉, 장면 쿼리, 탕비실 시작 구성과 공유 상태 전달을 포함합니다. 반복 실행 시 동일한 패치는 다시 적용하지 않으며, 다른 로컬 수정이 있으면 보존을 위해 중단합니다.

`setup_gripper_model.sh`는 `assets/grippers/`의 모델·설정·hooks를 제조사 작업 폴더에 설치합니다. 초기 목표 템플릿은 `assets/goals/right_ee_goal.json`에 있습니다. 런처는 제조사 Docker의 SDK 서버와 Isaac Sim을 시작합니다.

개별 `stage1.patch`, `gripper_visual.patch`, `gripper_physics.patch`, `gripper_compute_env.patch`, `occupancy_scene_query.patch`는 수정 내용을 확인하는 소스입니다. 기본 설치에서 누적 패치 위에 다시 중복 적용하지 않습니다.

제조사 원본의 저작권 고지를 유지합니다. Docker 이미지·실행파일·모델·장면 에셋을 이 프로젝트의 라이선스로 일괄 재배포하지 않습니다. [외부 구성 요소](../docs/THIRD_PARTY_COMPONENTS.md)와 [에셋 준비](../docs/ASSET_SOURCES.md)를 확인하세요.

원본 Apache-2.0 표시와 프로젝트 변경분의 범위는 [수정 고지](NOTICE.md),
라이선스 전문과 외부 권리 예외는 [전체 고지](../THIRD_PARTY_NOTICES.md)에 있습니다.
