# Scene asset sources and local preparation

The public repository contains project code, scene configuration, collision
construction and maps. NVIDIA source USD files/textures and generated flattened
scenes are local asset caches, not project-owned source assets. Obtain the
appropriate NVIDIA Isaac asset pack under its applicable terms before building
the pantry. The demo was recorded with locally installed Isaac assets; this
document does not grant redistribution rights to that asset pack.

| Asset | Local source relative to `RBY1_ISAAC_ASSET_ROOT` (the `Isaac/Props` directory) | Preparation |
|---|---|---|
| Tables, sofa, TV, plant, blinds and other Office furnishings | `../Environments/Office/Props/` | Selected USD files copied by `setup_workcell_assets.sh` |
| KLT place boxes | `KLT_Bin/` | Copied with its relative resources |
| YCB can visual/collision source | `YCB/Axis_Aligned/` | Copied to the local scene cache |
| Hospital cleaning cart | `../Environments/Hospital/Props/SM_SupplyCart_03a.usd` | Its three textures and `MI_Door_01a.mdl` are copied with the existing recipe |
| Wood floor texture | `../Environments/Hospital/Materials/Textures/Tex_Wood_Floor_basecolor.png` | Local pantry material input |
| Native RealSense D455 visual | `../Sensors/Intel/RealSense/rsd455.usd` | Installed into ignored `assets/sensors/realsense_d455/` |
| Optional fruit: Apple, Orange_01, Lime01 | Local `assets/scenes/pantry/object_assets/Fruit/`; the sink generator records NVIDIA ArchVis fruit, with Lime01 copied from `../../NVIDIA/Assets/ArchVis/Residential/Food/Fruit/` relative to the Props root | Original licensed fruit files and textures are prepared separately; the selected two-can demo does not require them |

Lightwheel fixtures (Refrigerator031, Sink054, Microwave031 and ElectricKettle001)
come from Lightwheel AI / Lightwheel's [Lightwheel SimReady asset repository](https://github.com/LightwheelAI/Lightwheel-simready-asset).
The downloaded `LICENSE` identifies **CC BY-NC 4.0**. The downloader and copy
recipe retain that license and the scene's `lightwheel_` attribution naming.
See [interactive asset details](INTERACTIVE_PANTRY_ASSETS.md). These terms apply
to those assets, not automatically to the rest of this project. Tesollo source
meshes/URDF retain their [BSD 3-Clause license](../assets/grippers/dg3f_b/source/LICENSE).

The [asset and media attribution](MEDIA_ATTRIBUTION.md) records the creators,
scene adaptations and conditions for videos and extracted frames. License text
copies and the software/model distinction are in [third-party notices](../THIRD_PARTY_NOTICES.md).

## Prepare local assets

Run these preparation commands with the simulator stopped. They copy/build
files for the next launch; they do not command robot motion.

```bash
# Default is the current user's home, not a particular developer's account.
export RBY1_ISAAC_ASSET_ROOT="$HOME/isaacsim_assets/Assets/Isaac/4.5/Isaac/Props"
export RBY1_LIGHTWHEEL_ROOT="$HOME/isaacsim_assets/External/Lightwheel"

.venv_ros/bin/python -m tools.download_lightwheel_assets \
  --asset Refrigerator031 --asset Sink054 --asset Microwave031 --asset ElectricKettle001 \
  --dest "$RBY1_LIGHTWHEEL_ROOT"
bash scripts/setup_workcell_assets.sh
bash scripts/select_scene.sh pantry
.venv_ros/bin/python -m tools.build_two_table_objects
```

The asset preparation script uses `RBY1_ISAAC_ASSET_ROOT` consistently for the
Hospital cart and D455. `python -m tools.pantry_navigation_obstacles` also honors
that variable when preparing cart resources separately. It additionally rebuilds
the pantry scene, so use it only when intentionally rebuilding the scene.

The native D455 file is a visual/sensor asset input, not evidence of real camera
calibration. The demo uses two fixed simulated table RGB-D cameras and does not
use the head camera for perception.

## 로컬 설치 범위

장면 생성 결과, 라이선스가 있는 원본 에셋 팩과 모델 가중치는 로컬에 준비합니다. Git에는 설치 코드·구성·지도·필수 그리퍼 원본과 라이선스를 포함합니다. 생성 캐시는 Git에서 제외됩니다. [설치 절차](INSTALLATION.md)를 따라 각 장비에서 필요한 파일과 모델을 준비하세요.
