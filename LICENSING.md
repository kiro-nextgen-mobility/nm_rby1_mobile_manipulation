# 라이선스 적용 범위

이 버전의 **프로젝트 자체 코드**는 **GNU Affero General Public License,
version 3 only (`AGPL-3.0-only`)**로 제공합니다. 라이선스 전문은 [LICENSE](LICENSE)입니다.
이 선언은 AGPL의 후속 버전을 자동으로 선택할 수 있도록 허용하는 선언이 아닙니다.

## 자체 코드

별도 출처·라이선스 표시가 없는 다음 프로젝트 작성 부분에 적용합니다.

- `ros2_ws/src/rby1_*/`: ROS 2 노드, 인터페이스, launch와 패키지 구성.
- `tools/`, `scripts/`, `deploy/`: 실행·설치·계획·제어·통신 코드와 구성.
- `assets/`: 프로젝트가 작성한 장면 구성, 물리 hooks, 지도·센서 구성.
- `integrations/usv_global_planner/`의 기존 자체 전역 경로 계획기, 어댑터와 빌드 wrapper.
- `simulator_patches/`의 프로젝트 작성 변경 부분. 원본 코드의 별도 조건은 아래 고지를 함께 따릅니다.
- 프로젝트가 직접 작성한 설명 문서와 편집 가능한 구조도 소스.

원래 저작자와 기여자의 권리는 유지됩니다. 배포 시 저작권·라이선스 고지를 보존하고
해당 실행본을 생성·설치·실행·수정하는 데 필요한 대응 소스와 스크립트를 제공해야 합니다.
수정 버전의 네트워크 이용자에게 대응 소스를 제공하는 요건은 AGPL 제13조를 따릅니다.
AGPL 자체에 비상업 전용 조건을 추가하지 않습니다.

## 별도 조건을 유지하는 부분

| 범위 | 적용 조건 |
| --- | --- |
| `integrations/legacy_ros2/`의 기존 parser·semantic-map 소스 | 원래 MIT 선언 유지. 자체 노드 안에 복사되는 backend에도 MIT 고지가 적용됩니다. |
| `integrations/usv_global_planner/upstream/`의 기존 자체 계획기 | 프로젝트 권리자의 공개·라이선스 권한 확인에 따라 이 배포본은 AGPL-3.0-only입니다. 예전 원본의 `Proprietary` 선언과 해시는 출처 기록에 남깁니다. |
| `assets/grippers/dg3f_b/source/` | Tesollo BSD-3-Clause. 원본 LICENSE와 URDF 저작권 표시 유지. |
| 제조사 시뮬레이터 submodule·패치의 원본 부분 | 해당 원본의 고지 유지. NVIDIA SPDX 헤더가 있는 소스는 Apache-2.0이며, Docker 이미지 전체의 라이선스 선언은 아닙니다. |
| 모델 가중치, NVIDIA·Lightwheel 등 외부 장면 에셋 | 각 배포처의 약관. Git 소스에는 가중치와 원본 USD·텍스처 팩을 포함하지 않습니다. |
| 시연 영상, 시뮬레이션 캡처, 이를 포함한 PDF·이미지 | 외부 에셋이 포함된 결과물입니다. 자체 코드의 AGPL 허가를 영상 속 모든 요소의 재사용 허가로 해석할 수 없습니다. |

원본 코드의 허용적인 라이선스 고지는 AGPL 통합 배포에서도 보존합니다.
모델·에셋의 비상업 조건을 AGPL 코드에 추가 조건으로 붙이거나,
해당 모델·에셋 자체를 AGPL로 재허가하지 않습니다.

상세 출처·원문은 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md),
[LICENSES/README.md](LICENSES/README.md),
[에셋·영상 고지](docs/MEDIA_ATTRIBUTION.md)에 있습니다.

## 적용 시점과 공개 상태

이 저장소의 정리된 배포본에 적용합니다. 전역 경로 계획기와 기존 parser·Semantic DB는
프로젝트 권리자가 공개와 라이선스 지정 권한을 확인했습니다. 기존 MIT 허가는 유지하며
두 패키지의 독립 LICENSE와 저작권 고지를 보완했습니다.

현재 저장소는 **Private**으로 유지합니다. 이전 연구 이력·태그·릴리스는 이 배포본의
공개 이력에 포함하지 않습니다. 외부 프로그램·모델·에셋의 고유 조건은 계속 유지하며,
배포 범위는 [구성 요소 안내](docs/THIRD_PARTY_COMPONENTS.md)를 따릅니다.
