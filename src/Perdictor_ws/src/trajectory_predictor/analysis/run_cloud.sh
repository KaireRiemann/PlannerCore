#!/usr/bin/env bash
# 在已构建并加载 devel/setup.bash 的 Noetic 容器中运行，使用单独的 ROS master。
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH="$PWD/src:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
port="${CLOUD_TEST_PORT:-12251}"
export ROS_MASTER_URI="http://localhost:$port"
out="$(mktemp -d)"
printf 'ROS traces and logs in %s\n' "$out"
if rosnode list >/dev/null 2>&1; then
    echo 'Use an unused CLOUD_TEST_PORT to avoid interfering with an existing master.' >&2
    exit 1
fi

# 对所有算法使用同一场地和种子，每次单独建图或标定，不继承旧轨迹。
for seed in 2301 92173; do
    variants=(baseline raw)
    if [[ "$seed" == 2301 ]]; then
        variants+=(centroid geometry cv direct residual)
    fi
    for env in arena forest; do
        for variant in "${variants[@]}"; do
            mode=adaptive
            options=(frontend:=cloud)
            case "$variant" in
                baseline) options=(frontend:=mapping) ;;
                centroid) options+=(geometry:=false fusion:=false) ;;
                geometry) options+=(fusion:=false) ;;
                raw) ;;
                *) mode="$variant" ;;
            esac
            file="$out/f$seed-$variant-$env-$mode"
            echo "$file"
            roslaunch -p "$port" trajectory_predictor random_scene.launch \
                environment:="$env" seed:="$seed" mode:="$mode" "${options[@]}" \
                python:=/root/yopo_train/bin/python device:=cuda report:="$file.json.gz" \
                >"$file.log" 2>&1
            test -s "$file.json.gz"
        done
    done
done

# 所有输入一致性校验通过后，才更新报告和用于重绘的两组轨迹。
python3 analysis/cloud_metrics.py "$out"
for env in arena forest; do
    cp "$out/f2301-raw-$env-adaptive.json.gz" "results/cloud/${env}_adaptive.json.gz"
done
python3 analysis/cloud_viewpoint.py
python3 analysis/cloud_stress.py "$out/background.npz" --prepare
/root/yopo_train/bin/python analysis/cloud_stress.py "$out/background.npz"
