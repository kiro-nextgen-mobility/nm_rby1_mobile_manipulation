# 구성 요소별 라이선스와 배포 범위

프로젝트 자체 코드에는 **[AGPL-3.0-only](../LICENSE)**를 적용했습니다.
[적용 범위](../LICENSING.md)와 [외부 라이선스 고지](../THIRD_PARTY_NOTICES.md)를 함께 따릅니다.
이 표는 주요 직접 구성 요소의 배포 범위를 설명하며 전체 전이 의존성의 SBOM은 아닙니다.

| 구성 요소 | 적용 조건 | 이 저장소에서의 처리 |
| --- | --- | --- |
| 자체 ROS 2 패키지 9개·tools·설치 및 실행 코드 | AGPL-3.0-only | 최상위 LICENSE와 패키지 선언 일치. 설치본에도 라이선스·외부 고지를 포함합니다. |
| 기존 자체 parser·Semantic DB | MIT | 공개 권한 확인을 바탕으로 독립 LICENSE와 저작권 고지를 보완했습니다. 설치되는 backend에도 MIT를 함께 명시합니다. |
| 기존 자체 C++ 전역 경로 계획기 | AGPL-3.0-only | 공개·라이선스 지정 권한을 확인하여 이 배포본의 코어·헤더·어댑터를 AGPL로 제공합니다. 원본 해시와 과거 선언은 출처 기록에 보존합니다. |
| Ultralytics 8.4.90·YOLOE | 원본 AGPL, 별도 Enterprise 계약 선택지 | 직접 import 경로를 사용하는 자체 코드를 AGPL로 제공합니다. 외부 설치 패키지와 모델 원본의 조건을 유지합니다. 별도 계약 보유를 가정하지 않습니다. |
| MobileCLIP 소프트웨어 / 모델 | MIT / Apple 연구 모델 약관 | 원문을 각각 분리해 제공합니다. mobileclip_blt.ts는 외부 준비하며 모델의 비상업 연구 제한을 명시합니다. |
| Ollama / Gemma 3 4B | MIT / Gemma Terms of Use | 프로그램과 모델 조건을 구분합니다. Gemma 가중치는 Git에 포함하지 않고 모델 배포 고지와 공식 약관을 연결합니다. |
| RBY1 SDK 0.10.0 | Apache-2.0, 원본 NOTICE | 외부 설치 의존성. 해당 버전의 LICENSE·NOTICE를 그대로 제공합니다. |
| 제조사 Isaac Sim 소스·Docker 구성 | 원본별 조건 | NVIDIA SPDX 헤더가 있는 Python 원본은 Apache-2.0. 원본 고지와 패치 변경 내역을 보존하며 Docker 전체에 같은 허가를 부여하지 않습니다. |
| Tesollo DG3F-B | BSD-3-Clause | 포함된 원본 메시·URDF·LICENSE와 저작권 표시를 그대로 보존합니다. |
| Lightwheel AI 장면 에셋 | CC BY-NC 4.0 | 에셋 이름·제작자·출처·장면 변경 범위와 원문을 제공합니다. 원본 USD는 외부 준비합니다. |
| NVIDIA Isaac 및 그 밖의 로컬 에셋 | 취득한 배포본의 적용 약관 | 원본 USD·텍스처 팩은 외부 준비합니다. 소프트웨어 라이선스와 에셋 재배포 조건을 구분합니다. |
| 영상·캡처·PDF 속 외부 에셋 | 외부 원본의 권리 유지 | [에셋·영상 고지](MEDIA_ATTRIBUTION.md)를 연결합니다. 미디어 전체에 일괄 AGPL·CC 재사용 허가를 선언하지 않습니다. |

## 배포 범위

프로젝트 권리자가 전역 경로 계획기, parser와 Semantic DB의 공개·라이선스 지정 권한을 확인했습니다.
계획기의 독립 LICENSE·NOTICE와 두 MIT 패키지의 독립 LICENSE를 제공합니다.
원본의 과거 선언과 파일별 해시는 기존 출처 기록에 보존합니다.

이 저장소는 자체 소스·설치 설정·문서와 기존의 비상업 연구 시연 결과를 제공합니다.
NVIDIA Kit·시뮬레이터 이미지·원본 USD 및 텍스처 팩·모델 가중치는 별도 취득하며 Git에 포함하지 않습니다.
영상·캡처에는 [에셋·영상 고지](MEDIA_ATTRIBUTION.md)를 함께 유지합니다.

[Isaac Sim 공식 FAQ](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/common/license-faq.html)는
내부 실행의 영상·보고서 등 결과물 제공과 시뮬레이터·Kit 자체의 재배포·서비스 제공을 구분합니다.
현재 공개 준비 범위는 자체 코드와 결과물이며, 외부 실행 환경 전체를 재배포하는 묶음이 아닙니다.
MobileCLIP·Lightwheel의 비상업 조건과 Gemma 등 모델 고유 조건은 계속 적용됩니다.

현재 저장소는 **Private**으로 유지합니다. 이전 연구 커밋·태그·릴리스는 정리된 배포본의
공개 이력에 포함하지 않습니다. 이후 코드·모델·에셋을 추가하면 그 구성 요소의 조건을 함께 보존해야 합니다.
