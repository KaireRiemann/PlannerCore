#!/usr/bin/env python3
"""交替运行独立双层与分层遍历，检查逐帧一致性，统计两层合计耗时。"""
import argparse
import csv
import json
import statistics
import subprocess
import tempfile
from pathlib import Path

from observation_bench import BIN, WORKSPACE, check

MODES = {'independent': '--fine', 'hierarchical': '--hierarchical'}


def compare(a, b):
    for old, new in zip(a, b):
        for k in old:
            if k in ('mode', 'near_parent_passes', 'handoffs', 'ms') or k.endswith('_ms'):
                continue
            if old[k] != new[k]:
                raise ValueError(f"frame {old['frame']} {k} {old[k]} != {new[k]}")
        if not (0 < int(new['near_parent_passes']) <= int(new['visits']) - int(new['hits'])
                and 0 < int(new['handoffs']) <= int(new['fine_rays'])):
            raise ValueError('forest replay did not exercise both levels')


def summarize(rows):
    summary = {}
    for lidar in (2, 3):
        result = {}
        for mode in MODES:
            data = [r for r in rows if r['lidar'] == lidar and r['mode'] == mode]
            item = {'frames': len(data)}
            for k in ('both_rays_ms', 'both_local_ms', 'ms'):
                t = sorted(float(row[k]) for row in data)
                item[k+'_p50'] = round(statistics.median(t), 4)
                item[k+'_p95'] = round(t[(95*len(t)+99)//100-1], 4)
            for k in ('bytes', 'fine_bytes'):
                item[k+'_peak'] = max(int(r[k]) for r in data)
            result[mode] = item
        # 同一录包只统计一次，计数不含 hit。
        def total(k):
            return sum(int(r[k]) for r in data if r['rep'] == 1)
        result['near_parent_passes'] = total('near_parent_passes')
        result['coarse_passes'] = total('visits')-total('hits')
        result['handoffs'] = total('handoffs')
        result['fine_shifts'] = total('fine_shift')
        result['coarse_shifts'] = total('shift')
        for k in ('both_rays_ms_p50', 'both_local_ms_p50', 'ms_p50', 'ms_p95'):
            result[k+'_reduction_pct'] = round(100*(1-result['hierarchical'][k] /
                                                    result['independent'][k]), 2)
        summary[f'lidar{lidar}'] = result
    return summary


def run():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('output', type=Path)
    p.add_argument('--bags', type=Path, default=WORKSPACE/'runs/forest')
    p.add_argument('--repeats', type=int, default=3)
    p.add_argument('--tmp', type=Path, default=Path('/dev/shm'))
    args = p.parse_args()
    if args.repeats < 1:
        p.error('need at least one repeat')
    args.output.mkdir(parents=True, exist_ok=False)
    rows = []
    order = list(MODES)
    for rep in range(1, args.repeats+1):
        for lidar in (3, 2):
            pair = {}
            for mode in order:
                with tempfile.TemporaryDirectory(dir=args.tmp) as tmp:
                    target = Path(tmp).resolve()/'run'
                    cmd = [str(BIN), str(args.bags/f'lidar{lidar}/forest.bag'), str(target),
                           '/cloud_registered', '/Odometry', '0', '0', '0', '2', '--forest', MODES[mode]]
                    subprocess.run(cmd, check=True)
                    pair[mode] = list(check(target, lidar, rep, mode))
                    for r in pair[mode]:
                        r['both_rays_ms'] = round(float(r['ray_ms']) + float(r['fine_ray_ms']), 6)
                        r['both_local_ms'] = round(r.pop('local_ms') + float(r['fine_ms']), 6)
                    rows.extend(pair[mode])
            compare(pair['independent'], pair['hierarchical'])
        order.reverse()
    with (args.output/'frames.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    report = json.dumps(summarize(rows), indent=2)
    (args.output/'summary.json').write_text(report+'\n')
    print(report)


if __name__ == '__main__':
    run()
