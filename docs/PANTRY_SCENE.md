# 탕비실 시뮬레이션 장면

탕비실에는 두 작업 테이블, 청소 카트, 싱크대와 바구니, 캔·박스·과일 작업물이 배치됩니다. 고정 RGB-D 카메라 네 대는 `table1`, `table2`, `cart`, `sink` 작업 영역을 관측합니다. 실제 치수·물체 배치·카메라 설정은 소스 설정 파일을 기준으로 합니다.

| 구성 | 위치 |
| --- | --- |
| 공간·가구 배치와 에셋 경로 | `assets/scenes/pantry/layout.json` |
| 주행 장애물 | `assets/scenes/pantry/navigation_obstacles.json` |
| 캔·박스·카트·과일 작업 배치 | `assets/scenes/pantry/scenarios/` |
| 점유지도와 지도 좌표 설정 | `assets/maps/pantry_20261023/` |
| 카메라·그리퍼·물리 설정 | `assets/grippers/`, `assets/sensors/` |

## 장면 준비

로컬 에셋을 먼저 준비한 뒤 시뮬레이터가 정지된 상태에서 아래 명령을 사용합니다. 외부 USD·텍스처·모델은 저장소에 포함하지 않으며 [에셋 준비](ASSET_SOURCES.md)를 따릅니다.

```bash
bash scripts/setup_workcell_assets.sh
bash scripts/select_scene.sh pantry
source scripts/env.sh
"$RBY1_PYTHON" -m tools.configure_weekend_scene --mission baseline
```

준비된 환경에서는 `bash scripts/rby1.sh sim`으로 시작합니다. 생성된 장면과 에셋 캐시는 `vendor/rby1-sim-isaac/assets/research_environment/` 아래에 설치됩니다.

장면을 변경하면 지도·충돌 형상·카메라 관측과 목표를 다시 확인해야 합니다. 렌더링상의 외형과 제어에 사용하는 충돌 형상은 구분되며, 실로봇 환경의 측정·보정을 대신하지 않습니다.

[최초 설치](INSTALLATION.md) · [시뮬레이터 수정분](simulator/README.md) · [대표 시연](DEMOS.md)
