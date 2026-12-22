#!/usr/bin/env python3
"""使用 Noetic 容器独立构建、生成输入、回放并验证。宿主只写入新建结果目录。"""
from pathlib import Path
import argparse
import datetime
import gzip
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
BUILD = """
set -eo pipefail
source /opt/ros/noetic/setup.bash
cd "$HOME"
cd ws
catkin_make -j3 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
(cd build && ctest --output-on-failure)
cmake -S src/boundary_mapping/simulation -B "$HOME/simulator" \
    -DCMAKE_BUILD_TYPE=Release -DMARSIM_ROOT="$1"
cmake --build "$HOME/simulator" -j3
for mode in 2 3; do
    dir="$HOME/results/lidar$mode"
    mkdir -p "$dir"
    xvfb-run -a -s '-screen 0 1280x900x24' "$HOME/simulator/marsim_forest" "$mode" "$dir/input"
    devel/lib/boundary_mapping/mapping_replay "$dir/input/forest.bag" "$dir/maps" \
        /cloud_registered /Odometry 0 0 0 2.0 --forest
    mv "$dir"/input/* "$dir"/maps/* "$dir/"
    rmdir "$dir/input" "$dir/maps"
done
"""


def run():
    """@brief 在独立容器目录编译消息、建图与回放工具，保留指定的主机结果。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--container', default='ros1_noetic')
    parser.add_argument('--renderer', default='/root/ws/ripneon_ws/vendor/marsim_render')
    parser.add_argument('--out', type=Path)
    parser.add_argument('--no-bags', action='store_true')
    args = parser.parse_args()
    folder = args.out or ROOT/'runs'/datetime.datetime.now().strftime('forest-%Y%m%d-%H%M%S')
    folder = folder.resolve()
    folder.mkdir(exist_ok=False, parents=True)
    docker = ['docker', 'exec', args.container]
    tmp = subprocess.check_output(docker+['mktemp','-d','/tmp/boundary-test.XXXXXXXX'], text=True).strip()
    if not tmp.startswith('/tmp/boundary-test.') or '/' in tmp[5:]:
        raise RuntimeError('unexpected temporary path')
    try:
        subprocess.run(docker+['mkdir',tmp+'/ws',tmp+'/ws/src'],check=True)
        # 独立工作区必须同时生成球坐标消息，避免偶然使用其他工作区的头文件。
        driver = ROOT.parent / 'Localization_ws/src/livox_ros_driver2'
        for package in (driver, ROOT / 'src/boundary_mapping'):
            subprocess.run(['docker', 'cp', str(package), args.container + ':' + tmp + '/ws/src/'],
                           check=True)
        with (folder/'build.log').open('w') as log:
            cmd=['docker','exec','-e','HOME='+tmp,args.container,'bash','-c',BUILD,'forest',args.renderer]
            print('Building and testing, log:',log.name,flush=True)
            subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(['docker','cp',args.container+':'+tmp+'/results/.',str(folder)],check=True)
    finally:
        subprocess.run(docker+['rm','-rf','--',tmp],check=True)
    for m in (2,3):
        d=folder/f'lidar{m}'
        if args.no_bags:
            (d/'forest.bag').unlink()
        source=d/'slice.bin'
        with source.open('rb') as f, gzip.open(d/'slice.bin.gz','wb') as g:
            shutil.copyfileobj(f,g)
        source.unlink()
    subprocess.run([sys.executable,str(ROOT/'analysis/forest_report.py'),str(folder)],check=True)
    print('PASS',folder)


if __name__=='__main__':
    run()
