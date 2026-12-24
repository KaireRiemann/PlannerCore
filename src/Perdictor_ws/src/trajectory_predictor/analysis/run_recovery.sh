#!/usr/bin/env bash
# 容器中使用独立 master。同一批随机轨迹分组重放，可分端口并行。
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH="$PWD/src:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
port="${RECOVERY_PORT:-12501}"
export ROS_MASTER_URI="http://localhost:$port"
if rosnode list >/dev/null 2>&1; then
    echo "Choose an unused RECOVERY_PORT" >&2
    exit 1
fi
root="$1"
mkdir -p "$root"
for seed in ${SEEDS:-2301 92173}; do
    for env in ${SCENES:-forest arena}; do
        variants=(previous full)
        if [[ "$seed" == 2301 ]]; then
            variants+=(patch range search previous-empty full-empty)
        fi
        for variant in ${VARIANTS:-${variants[*]}}; do
            file="$root/$seed-$env-$variant"
            echo "$file"
            options=()
            case "$variant" in
                previous*) options=(learned:=false) ;;
                patch) options=(learned:=true adaptive_range:=false search:=false occlusion:=false) ;;
                range) options=(learned:=true search:=false occlusion:=false) ;;
                search) options=(learned:=true occlusion:=false) ;;
                full*) options=(learned:=true) ;;
                *) exit 2 ;;
            esac
            if [[ "$variant" == *-empty ]]; then
                options+=(empty:=true episodes:=1)
            fi
            roslaunch -p "$port" trajectory_predictor random_scene.launch flight:=true seed:="$seed" \
                environment:="$env" frontend:=cloud mobile:=true "${options[@]}" device:=cuda \
                python:=/root/yopo_train/bin/python report:="$file.json.gz" >"$file.log" 2>&1
            grep -q "Complete paired ROS traces" "$file.log"
            test -s "$file.json.gz"
        done
    done
done
