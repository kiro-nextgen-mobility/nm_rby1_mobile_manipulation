#!/usr/bin/env bash
# Use locally installed NVIDIA Isaac assets; no downloads or robot motion.
set -euo pipefail
RBY1_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RBY1_ASSET_ROOT="${RBY1_ISAAC_ASSET_ROOT:-${HOME}/isaacsim_assets/Assets/Isaac/4.5/Isaac/Props}"
RBY1_DEST="${RBY1_ROOT}/vendor/rby1-sim-isaac/assets/research_environment"
mkdir -p "${RBY1_DEST}/Office"
for RBY1_PROP in SM_TableC SM_Sofa SM_Chair SM_WaterCooler SM_BookcaseA SM_TV_for_wall SM_Cupboard SM_DoorB_Door SM_Cup_empty SM_TableA SM_Plant02 SM_Lamp02 SM_BlindsHorizontal_1m SM_Clock_A SM_TableCoffee; do
    cp "${RBY1_ASSET_ROOT}/../Environments/Office/Props/${RBY1_PROP}.usd" "${RBY1_DEST}/Office/"
done
cp -a "${RBY1_ASSET_ROOT}/KLT_Bin" "${RBY1_DEST}/"
mkdir -p "${RBY1_DEST}/YCB"
cp -a "${RBY1_ASSET_ROOT}/YCB/Axis_Aligned/." "${RBY1_DEST}/YCB/"
mkdir -p "${RBY1_DEST}/pantry/textures"
cp "${RBY1_ASSET_ROOT}/../Environments/Hospital/Materials/Textures/Tex_Wood_Floor_basecolor.png" "${RBY1_DEST}/pantry/textures/photo_parquet.png"
mkdir -p "${RBY1_DEST}/Hospital/Props" "${RBY1_DEST}/Hospital/Materials/Textures"
cp "${RBY1_ASSET_ROOT}/../Environments/Hospital/Props/SM_SupplyCart_03a.usd" "${RBY1_DEST}/Hospital/Props/"
for RBY1_TEXTURE in TX_SupplyCart_03a_ALB.png TX_SupplyCart_03a_NRM.png TX_SupplyCart_03a_RMA.png; do
    cp "${RBY1_ASSET_ROOT}/../Environments/Hospital/Materials/Textures/${RBY1_TEXTURE}" "${RBY1_DEST}/Hospital/Materials/Textures/"
done
cp "${RBY1_ASSET_ROOT}/../Environments/Hospital/Materials/MI_Door_01a.mdl" "${RBY1_DEST}/Hospital/Materials/"
mkdir -p "${RBY1_ROOT}/assets/sensors/realsense_d455"
cp "${RBY1_ASSET_ROOT}/../Sensors/Intel/RealSense/rsd455.usd" "${RBY1_ROOT}/assets/sensors/realsense_d455/"
RBY1_LIGHTWHEEL_SOURCE="${RBY1_LIGHTWHEEL_ROOT:-${HOME}/isaacsim_assets/External/Lightwheel}"
for RBY1_FIXTURE in Refrigerator031 Sink054 Microwave031 ElectricKettle001; do
    if [[ -d "${RBY1_LIGHTWHEEL_SOURCE}/${RBY1_FIXTURE}" ]]; then
        mkdir -p "${RBY1_DEST}/Lightwheel"
        cp -a "${RBY1_LIGHTWHEEL_SOURCE}/${RBY1_FIXTURE}" "${RBY1_DEST}/Lightwheel/"
    fi
done
if [[ -f "${RBY1_LIGHTWHEEL_SOURCE}/LICENSE" ]]; then
    cp "${RBY1_LIGHTWHEEL_SOURCE}/LICENSE" "${RBY1_DEST}/Lightwheel/LICENSE"
fi
cd "${RBY1_ROOT}"
"${RBY1_ROOT}/.venv_ros/bin/python" -m tools.build_workcell_assets
chmod -R a+rX "${RBY1_DEST}"
printf '%s\n' '{"enabled":true}' > "${RBY1_DEST}/enabled.json"
echo 'Workcell assets enabled. Restart simulator to load scene; no SDK motion is issued.'
