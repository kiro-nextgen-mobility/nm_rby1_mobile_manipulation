# 에셋·영상·캡처 출처와 라이선스

이 문서는 비상업적 연구 결과 설명을 위한 `docs/media/`의 시연 영상, `docs/assets/demos/`의 추출 프레임,
그 장면을 사용한 문서·매뉴얼에 함께 적용하는 출처 고지입니다.
프로젝트 자체 코드의 AGPL은 화면에 등장하는 외부 3D 모델·텍스처·로고의
재사용 권한을 일괄 부여하지 않습니다.

## Lightwheel SimReady 에셋

**제작자:** Lightwheel AI / Lightwheel.
**원본:** [Lightwheel SimReady Assets](https://github.com/LightwheelAI/Lightwheel-simready-asset).
**조건:** [CC BY-NC 4.0](../LICENSES/Lightwheel-CC-BY-NC-4.0.txt).

| 원본 에셋 | 프로젝트 표시 | 장면 적용 변경 |
| --- | --- | --- |
| Refrigerator031 | `lightwheel_` 냉장고 | 위치·방향·스케일 및 장면용 충돌·문 동작 구성 |
| Sink054 | `lightwheel_` 싱크대 | 위치·방향·스케일 및 바구니·카메라·충돌 구성 |
| Microwave031 | `lightwheel_` 전자레인지 | 장면 배치·스케일·충돌 구성 |
| ElectricKettle001 | `lightwheel_` 전기주전자 | 장면 배치·스케일·충돌 구성 |

위 에셋이 보이는 시연 영상·스틸 프레임에는 이 출처 고지를 함께 유지합니다.
원본의 비상업 조건은 별도로 적용됩니다. 제작자의 후원·승인을 뜻하지 않습니다.
원본 모델을 독자 제작 모델로 표시하거나 상업 이용 가능하다고 재허가하지 않습니다.

## NVIDIA·로봇·그리퍼 에셋

| 구성 요소 | 출처·권리 범위 |
| --- | --- |
| 가구·테이블·카트·KLT 박스·YCB 캔·D455 등 | NVIDIA Isaac 에셋 팩에서 별도 취득. 구체적 상대 경로는 [에셋 안내](ASSET_SOURCES.md)에 있습니다. 취득한 팩의 적용 약관을 유지합니다. |
| RBY1 로봇과 제조사 시뮬레이터 구성 | [RainbowRobotics/rby1-sim-isaac](https://github.com/RainbowRobotics/rby1-sim-isaac). 소스·모델·Docker 구성의 조건을 각각 따릅니다. |
| DG3F-B 메시·URDF | Tesollo. [BSD-3-Clause 및 원본 고지](../assets/grippers/dg3f_b/source/LICENSE)를 유지합니다. |
| 사과·오렌지·라임 | 생성 코드는 NVIDIA ArchVis 과일 에셋으로 기록합니다. 구성의 모델 이름은 `Apple`, `Orange_01`, `Lime01`입니다. 라임은 `NVIDIA/Assets/ArchVis/Residential/Food/Fruit/`에서 복사하며 사과·오렌지는 준비된 로컬 에셋 캐시를 사용합니다. 원본·텍스처는 Git에 포함하지 않고 취득한 에셋 팩의 약관을 따릅니다. |

원본 에셋에 프로젝트 장면의 배치·스케일·재질·충돌·관절 동작 구성이 적용될 수 있습니다.
NVIDIA 소프트웨어의 Apache 허가가 에셋 팩·Kit·텍스처 전체에 자동 적용되지는 않습니다.
[Isaac Sim 공식 라이선스 FAQ](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/common/license-faq.html)와
실제 취득한 버전의 약관을 따릅니다.

위 FAQ의 결과물 제공 항목은 내부 실행으로 얻은 영상·보고서·데이터만 제공할 때
NVIDIA AI Enterprise 라이선스가 필요하지 않다고 안내합니다. 현재 저장소는 이러한
연구 결과물과 자체 소스를 제공하며 Kit·Docker 이미지·NVIDIA 원본 모델·텍스처를 배포하지 않습니다.
이 구분은 Lightwheel의 비상업·표시 조건이나 그 밖의 원본 권리를 해제하지 않습니다.

## 미디어 재사용 범위

영상 목록·해시·프레임 추출 시각은 [영상 목록](media/demo_manifest.json),
촬영 환경·표시 범위는 [시연 안내](DEMOS.md)에 있습니다.
이 고지는 외부 에셋의 표시 출처를 제공하며, 영상·이미지 전체를 별도의
CC 라이선스로 재허가하거나 미확인 에셋의 권리를 보증하는 선언이 아닙니다.
모델·에셋 원본을 포함한 묶음을 배포할 때는 원본의 허가문과 필요한 고지를 함께 제공해야 합니다.
영상 파일을 따로 전달할 때도 이 문서 또는 [영상 폴더의 출처 안내](media/README.md)를 함께 유지합니다.
매뉴얼 PDF에는 같은 폴더의 `LICENSE-NOTICE.txt`를 함께 제공합니다.
