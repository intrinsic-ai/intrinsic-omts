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

# Benchmark capture for a deployed OMTS solution in simulation.
#
# Resets the scene and Gazebo, runs omts_app for N cycles, and samples at 1 Hz:
# GPU activity, power and VRAM (amd-smi), host CPU and memory (/proc), and
# per-pod CPU and memory (kubectl top). Writes samples.jsonl, pods.jsonl,
# app.log, reset.log and summary.md into a new directory under RUNS_DIR.
#
# Usage: capture_run.sh [cycles] [config]
# Environment: RUNS_DIR, OMTS_DIR, CORE_OVERRIDE (path for
# --override_module=intrinsic-core= and intrinsic_apis=<path>/intrinsic_apis,
# empty to use the pinned modules).

set -u
CYCLES=${1:-3}; CONFIG=${2:-configs/omts/app_config_grid.yaml}
RUNS_DIR=${RUNS_DIR:-/mnt/models/opt/runs}; OMTS_DIR=${OMTS_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}
CORE_OVERRIDE=${CORE_OVERRIDE-$HOME/GitHub/intrinsic-core}
OVERRIDE=${CORE_OVERRIDE:+--override_module=intrinsic-core=$CORE_OVERRIDE --override_module=intrinsic_apis=$CORE_OVERRIDE/intrinsic_apis}
RUN=$RUNS_DIR/$(date +%Y%m%d-%H%M%S)_$(basename "$CONFIG" .yaml)_${CYCLES}c; mkdir -p "$RUN"
export KUBECONFIG=${KUBECONFIG:-$HOME/.kube/config} PATH=$HOME/.local/bin:$PATH
sample() {
  while true; do
    ts=$(date +%s.%N)
    gpu=$(amd-smi metric --usage --power --mem-usage --json 2>/dev/null | python3 -c 'import sys,json
try:
  d=json.load(sys.stdin); d=d.get("gpu_data", d) if isinstance(d,dict) else d; g=d[0] if isinstance(d,list) else d
  u=g.get("usage",{}); p=g.get("power",{}); m=g.get("mem_usage",{})
  v=lambda x: (x.get("value") if isinstance(x,dict) else x)
  print(json.dumps({"gfx_busy":v(u.get("gfx_activity")),"power_w":v(p.get("socket_power")),"vram_used_mb":v(m.get("used_vram"))}))
except Exception as e: print("{}")')
    cpu=$(head -1 /proc/stat | awk '{print "{\"user\":"$2",\"nice\":"$3",\"system\":"$4",\"idle\":"$5",\"iowait\":"$6"}"}')
    mem=$(awk '/MemAvailable/{print $2}' /proc/meminfo)
    echo "{\"ts\":$ts,\"gpu\":$gpu,\"cpu_jiffies\":$cpu,\"mem_avail_kb\":$mem}" >> "$RUN/samples.jsonl"
    kubectl top pods -A --no-headers 2>/dev/null | awk -v ts="$ts" '{print "{\"ts\":"ts",\"ns\":\""$1"\",\"pod\":\""$2"\",\"cpu\":\""$3"\",\"mem\":\""$4"\"}"}' >> "$RUN/pods.jsonl"
    sleep 1
  done
}
sample & SP=$!
cd "$OMTS_DIR"
# Grid mode trusts the belief world; start every run from the deployed scene
# with Gazebo synced to it.
bazel run //tools/world:apply_scene_updates -c opt $OVERRIDE -- --address=localhost:17080 --setup omts --reset_sim > "$RUN/reset.log" 2>&1 || echo "reset failed (see reset.log)"
sleep 3
START=$(date +%s.%N)
bazel run //src:omts_app -c opt $OVERRIDE -- --address=localhost:17080 --config="$CONFIG" --num_cycles="$CYCLES" > "$RUN/app.log" 2>&1
RC=$?; END=$(date +%s.%N); kill $SP 2>/dev/null
python3 - "$RUN" "$CYCLES" "$START" "$END" "$RC" <<'PY'
import sys, json, statistics as st
run, cycles, start, end, rc = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), int(sys.argv[5])
S=[json.loads(l) for l in open(f"{run}/samples.jsonl") if l.strip()]
def cpu_util(a,b):
    da={k:b["cpu_jiffies"][k]-a["cpu_jiffies"][k] for k in a["cpu_jiffies"]}; tot=sum(da.values()); return 100*(1-(da["idle"]+da["iowait"])/tot) if tot else 0
cpu=[cpu_util(S[i],S[i+1]) for i in range(len(S)-1)]
gpu=[s["gpu"].get("gfx_busy") for s in S if s["gpu"].get("gfx_busy") is not None]
pw=[s["gpu"].get("power_w") for s in S if s["gpu"].get("power_w") is not None]
mem=[s["mem_avail_kb"]/1e6 for s in S]
wall=end-start
lines=[f"# OMTS run: {cycles} cycle(s), blind grid, sim", "", f"- result: {'success' if rc==0 else 'FAILED rc='+str(rc)}", f"- wall time: {wall:.1f} s ({wall/cycles:.1f} s per cycle, includes app start)", f"- samples: {len(S)}", "", "| metric | mean | p95 | max |", "|---|---|---|---|"]
def row(n,v,fmt="{:.1f}"):
    if v: lines.append(f"| {n} | {fmt.format(st.mean(v))} | {fmt.format(sorted(v)[int(0.95*(len(v)-1))])} | {fmt.format(max(v))} |")
row("host CPU busy %", cpu); row("GPU busy % (amd-smi gfx_activity)", gpu); row("GPU socket power W", pw); row("host mem available GB (min as max col)", [-m for m in mem], "{:.1f}")
open(f"{run}/summary.md","w").write("\n".join(lines)+"\n"); print("\n".join(lines))
PY
echo "run dir: $RUN"
