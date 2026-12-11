# 가구 에셋과 준비

탕비실의 냉장고·싱크대·전자레인지·전기주전자에는 Lightwheel SimReady 에셋을 사용합니다. 소스 USD의 관절 구조와 시뮬레이터에서 사용하는 충돌 형상·구동 설정은 구분해 관리합니다.

| 에셋 | 모델 |
| --- | --- |
| 냉장고 | `Refrigerator031` |
| 싱크대 | `Sink054` |
| 전자레인지 | `Microwave031` |
| 전기주전자 | `ElectricKettle001` |

[에셋 준비 안내](ASSET_SOURCES.md)에 따라 다운로드한 뒤 `RBY1_LIGHTWHEEL_ROOT`를 지정합니다. 원본 USD·텍스처는 Git에 포함하지 않습니다. 다운로드된 라이선스와 모델 출처를 함께 보존합니다.

```bash
.venv_ros/bin/python -m tools.download_lightwheel_assets   --asset Refrigerator031 --asset Sink054 --asset Microwave031 --asset ElectricKettle001   --dest "$RBY1_LIGHTWHEEL_ROOT"
bash scripts/setup_workcell_assets.sh
bash scripts/select_scene.sh pantry
```

가구에 관절이 있다는 사실만으로 로봇의 문 열기·내부 접근 동작이 구현된 것은 아닙니다. 현재 장면의 물리 설정과 작업 충돌 형상은 `assets/`의 설정과 생성 코드를 기준으로 합니다.

[장면 구성](PANTRY_SCENE.md) · [라이선스 확인 사항](THIRD_PARTY_COMPONENTS.md)
