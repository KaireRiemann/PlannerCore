#!/usr/bin/env bash
# 容器内已加载工作空间，使用空闲 master 逐条回放。
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH="$PWD/src:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
port="${FLIGHT_TEST_PORT:-12474}"
export ROS_MASTER_URI="http://localhost:$port"
if rosnode list >/dev/null 2>&1; then
    echo "Choose a free FLIGHT_TEST_PORT" >&2
    exit 1
fi
root="$(mktemp -d)"
echo "$root"
for seed in 2301 92173; do
    variants=(mapping mobile)
    if [[ "$seed" == 2301 ]]; then
        variants+=(depth cv direct residual mapping-empty mobile-empty depth-empty)
    fi
    for env in arena forest; do
        for variant in "${variants[@]}"; do
            file="$root/$seed-$env-$variant"
            echo "$file"
            options=(frontend:=cloud mobile:=true)
            case "$variant" in
                mapping*) options=(frontend:=mapping) ;;
                depth*) options+=(consistency:=false) ;;
                cv|direct|residual) options+=(mode:="$variant") ;;
            esac
            if [[ "$variant" == *-empty ]]; then
                options+=(empty:=true episodes:=1)
            fi
            roslaunch -p "$port" trajectory_predictor random_scene.launch flight:=true seed:="$seed" \
                environment:="$env" "${options[@]}" device:=cuda python:=/root/yopo_train/bin/python \
                report:="$file.json.gz" >"$file.log" 2>&1
            test -s "$file.json.gz"
        done
    done
done
python3 analysis/flight_metrics.py "$root"
python3 analysis/flight_stress.py "$root/scans.npz" --prepare
/root/yopo_train/bin/python analysis/flight_stress.py "$root/scans.npz"
