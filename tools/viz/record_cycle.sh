#!/bin/bash
# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Records one OMTS cycle of a deployed simulation to an MP4, headless.
#
# Starts a virtual X display, the marker relay and RViz (ROS 2 Jazzy with
# rmw_zenoh_cpp, connected to the solution's Zenoh router), then records the
# RViz view with ffmpeg while tools/benchmark/capture_run.sh runs the cycle.
#
# Usage: [TIMELAPSE=5] record_cycle.sh [output.mp4] [cycles] [config]
# Needs: ros-jazzy-rviz2, ros-jazzy-rmw-zenoh-cpp, xvfb, ffmpeg, and the
# resource_retriever_interfaces package built for Jazzy (see README.md);
# point RRI_PREFIX at its install prefix.

set -u
readonly DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly OUT="${1:-${PWD}/omts_cycle.mp4}"
readonly CYCLES="${2:-1}"
readonly CONFIG="${3:-configs/omts/app_config_grid.yaml}"
readonly RRI_PREFIX="${RRI_PREFIX:-/mnt/models/opt/viz/ws/install}"
readonly WORK="${OMTS_VIZ_WORK:-/tmp/omts_viz}"
mkdir -p "${WORK}"

# The ROS setup files read variables that are not set, which `set -u` refuses.
set +u
source /opt/ros/jazzy/setup.bash
set -u
export PYTHONPATH="${RRI_PREFIX}/lib/python3.12/site-packages:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="${RRI_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
export AMENT_PREFIX_PATH="${RRI_PREFIX}:${AMENT_PREFIX_PATH:-}"
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/127.0.0.1:17447"]'
export OMTS_VIZ_MESH_DIR="${WORK}/meshes"
export DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1

pgrep -x Xvfb >/dev/null || (Xvfb :99 -screen 0 1280x800x24 -nolisten tcp >"${WORK}/xvfb.log" 2>&1 &)
python3 "${DIR}/marker_relay.py" >"${WORK}/relay.log" 2>&1 &
relay=$!
# The bridge only publishes the workcell on change; restarting it makes it
# publish the full marker set while the relay is listening.
kubectl delete pod -n app-resources rs-flowstate-ros-bridge-0 --wait=false >/dev/null 2>&1
until python3 -c "import re,sys; sys.exit(0 if re.search(r'published [1-9]\d+ of', open('${WORK}/relay.log').read()) else 1)"; do
  sleep 3
done
choom -n 1000 -- rviz2 -d "${DIR}/omts.rviz" >"${WORK}/rviz.log" 2>&1 &
rviz=$!
sleep 60  # software rendering needs a while to load every mesh

ffmpeg -loglevel error -y -f x11grab -draw_mouse 0 -framerate 15 -video_size 1280x800 -i :99 \
  -vf "crop=1248:706:16:62" -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p "${OUT}" &
ff=$!
"${DIR}/../benchmark/capture_run.sh" "${CYCLES}" "${CONFIG}" 2>&1 | grep -E "result|wall time"
sleep 3
kill -INT "${ff}"; wait "${ff}" 2>/dev/null
kill "${rviz}" "${relay}" 2>/dev/null
ls -la "${OUT}"
# Optional time-lapse next to the real-time recording (docs/omts.gif is one).
if [[ "${TIMELAPSE:-0}" -gt 1 ]]; then
  ffmpeg -loglevel error -y -i "${OUT}" -vf "setpts=PTS/${TIMELAPSE},fps=30" -an \
    -c:v libx264 -crf 22 -pix_fmt yuv420p "${OUT%.mp4}_${TIMELAPSE}x.mp4"
  ls -la "${OUT%.mp4}_${TIMELAPSE}x.mp4"
fi
