#!/usr/bin/env python3
"""在已编译的 Noetic 容器内回放两组森林扫描，比较三个模式并输出原始数据。"""
import argparse
import csv
import gzip
import json
import sqlite3
import statistics
import subprocess
import tempfile
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[1]
BIN = WORKSPACE.parents[1]/'devel/lib/boundary_mapping/mapping_replay'
MODES = {'off': ['--no-observations'], 'observation': [], 'fine': ['--fine']}


def blocks(dir_):
    with sqlite3.connect((dir_/'history.sqlite').as_uri()+'?immutable=1', uri=True) as db:
        return db.execute('select * from blocks order by x,y,z').fetchall()


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def summarize(rows):
    summary = {}
    for lidar in (2, 3):
        for mode in MODES:
            data = [r for r in rows if r['lidar']==lidar and r['mode']==mode]
            entry = {'frames': len(data)}
            for key in ['local_ms','ray_ms','fine_ms','history_ms','ms']:
                t = sorted(float(row[key]) for row in data)
                entry[key+'_median'] = round(statistics.median(t), 4)
                entry[key+'_p95'] = round(t[(95*len(t)+99)//100-1], 4)
            for key in ['bytes','fine_bytes']:
                entry[key+'_peak'] = max(int(r[key]) for r in data)
            summary[f'lidar{lidar}_{mode}'] = entry
    return summary


def check(folder, lidar, rep, mode):
    baseline = WORKSPACE/f'results/forest/lidar{lidar}'
    if blocks(folder)!=blocks(baseline) or (folder/'slice.bin').read_bytes()!=gzip.open(baseline/'slice.bin.gz','rb').read():
        raise RuntimeError('baseline mismatch')
    frames, evidence = read(folder/'frames.csv'), read(folder/'observations.csv')
    if len(frames)!=61 or len(evidence)!=61:
        raise RuntimeError('incomplete replay')
    for f, e in zip(frames, evidence):
        if (f['frame'],f['stamp_ns'])!=(e['frame'],e['stamp_ns']):
            raise RuntimeError('frame mismatch')
        local = sum(float(f[k]) for k in ['slide_ms','ray_ms','fusion_ms'])
        yield dict(lidar=lidar,rep=rep,mode=mode,local_ms=round(local,6),**{**f,**e})


def run():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('output', type=Path)
    p.add_argument('--bags',type=Path,default=WORKSPACE/'runs/forest')
    p.add_argument('--repeats',type=int,default=3)
    p.add_argument('--tmp',type=Path,default=Path('/dev/shm'))
    args=p.parse_args()
    if args.repeats<1:
        p.error('need at least one repeat')
    args.output.mkdir(parents=True,exist_ok=False)
    rows=[]
    order=list(MODES)
    for rep in range(1,args.repeats+1):
        for lidar in (3,2):
            for mode in order:
                with tempfile.TemporaryDirectory(dir=args.tmp) as tmp:
                    target=Path(tmp).resolve()/'run'
                    cmd=[str(BIN),str(args.bags/f'lidar{lidar}/forest.bag'),str(target),
                         '/cloud_registered','/Odometry','0','0','0','2','--forest',*MODES[mode]]
                    subprocess.run(cmd,check=True)
                    rows.extend(check(target,lidar,rep,mode))
        order=order[-1:]+order[:-1]
    with (args.output/'frames.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    summary=summarize(rows)
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    run()
