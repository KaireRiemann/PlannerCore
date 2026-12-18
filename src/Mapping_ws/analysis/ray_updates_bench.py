#!/usr/bin/env python3
"""在相同森林录包上比较分层射线更新方式（--simd 对比 block 与 SIMD），每次都运行独立逐格审计。"""
import argparse
import csv
import json
import statistics
import subprocess
import tempfile
from pathlib import Path

from observation_bench import BIN, WORKSPACE, check

MODES = ('direct', 'block', 'saturated', 'sorted')
INSTRUMENTATION = {'mode', 'rep', 'pass_cells', 'fine_pass_cells', 'fast_skips',
                   'fine_fast_skips', 'sorted_rays', 'scratch_bytes', 'ms',
                   'simd_rays', 'simd_packets', 'simd_active', 'simd_slots', 'block_runs'}


def verify(r, ref):
    for key, value in ref.items():
        if key not in INSTRUMENTATION and not key.endswith('_ms') and r[key] != value:
            raise ValueError(f"{r['mode']} frame {r['frame']} {key} {r[key]} != {value}")
    if r['mode'] != 'direct':
        for prefix in ('', 'fine_'):
            visits = int(r[prefix+'visits']) - int(r[prefix+'hits'])
            if not 0 < int(r[prefix+'pass_cells']) <= visits:
                raise ValueError('invalid number of pass cells')
    if r['mode'] == 'simd':
        if int(r['simd_packets']) != (int(r['points'])+7)//8 or r['simd_rays'] != r['rays']:
            raise ValueError('SIMD unavailable or fallback executed, cannot benchmark SIMD')
        if not 0 < int(r['simd_active']) <= int(r['simd_slots']) or not int(r['block_runs']):
            raise ValueError('invalid SIMD counters')
    if r['mode'] == 'sorted' and r['sorted_rays'] != r['points']:
        raise ValueError('incomplete sort')


def summarize(rows, modes=MODES):
    summary = {}
    for lidar in (3, 2):
        result = {}
        for mode in modes:
            data = [r for r in rows if r['lidar'] == lidar and r['mode'] == mode]
            item = {'frames': len(data)}
            for k in ('ray_ms', 'sort_ms', 'flush_ms', 'local_ms', 'ms'):
                times = sorted(float(row[k]) for row in data)
                item[k+'_p50'] = round(statistics.median(times), 4)
                item[k+'_p95'] = round(times[(95*len(times)+99)//100-1], 4)
            for k in ('bytes', 'fine_bytes', 'scratch_bytes'):
                item[k+'_peak'] = max(int(r[k]) for r in data)
            for k in ('passes', 'unique_pass_cells', 'qualified_skips'):
                item[k] = sum(r[k] for r in data if r['rep'] == 1)
            if mode == 'simd':
                for k in ('simd_packets', 'simd_active', 'simd_slots', 'block_runs'):
                    item[k] = sum(int(r[k]) for r in data if r['rep'] == 1)
                item['active_lane_pct'] = round(100*item['simd_active']/item['simd_slots'], 2)
                item['passes_per_run'] = round(item['passes']/item['block_runs'], 2)
            if mode != modes[0]:
                for k in ('ray_ms_p50', 'local_ms_p50', 'ms_p50', 'ms_p95'):
                    item[k+'_reduction_pct'] = round(100*(1-item[k]/result[modes[0]][k]), 2)
            result[mode] = item
        summary[f'lidar{lidar}'] = result
    return summary


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--bags', type=Path, default=WORKSPACE/'runs/forest')
    parser.add_argument('--repeats', type=int, default=3)
    parser.add_argument('--tmp', type=Path, default=Path('/dev/shm'))
    parser.add_argument('--simd', action='store_true', help='compare block and AVX-512 only')
    args = parser.parse_args()
    modes = ('block', 'simd') if args.simd else MODES
    if args.repeats < 1:
        parser.error('need at least one repeat')
    args.output.mkdir(parents=True, exist_ok=False)
    rows = []
    for rep in range(1, args.repeats+1):
        order = modes if rep % 2 else modes[::-1]
        offset = ((rep-1)//2) % len(order)
        for lidar in (3, 2):
            runs = {}
            for mode in order[offset:]+order[:offset]:
                with tempfile.TemporaryDirectory(dir=args.tmp) as tmp:
                    target = Path(tmp).resolve()/'run'
                    cmd = [str(BIN), str(args.bags/f'lidar{lidar}/forest.bag'), str(target),
                           '/cloud_registered', '/Odometry', '0', '0', '0', '2',
                           '--forest', '--hierarchical', '--ray-updates='+mode]
                    print(rep, lidar, mode, flush=True)
                    subprocess.run(cmd, check=True)
                    runs[mode] = list(check(target, lidar, rep, mode))
            for data in runs.values():
                for r, ref in zip(data, runs[modes[0]]):
                    verify(r, ref)
            for mode, data in runs.items():
                for i, r in enumerate(data):
                    flush = float(r['fusion_ms']) + float(r['fine_ms'])
                    r['flush_ms'] = round(flush, 6)
                    r['local_ms'] = round(r['local_ms'] + float(r['fine_ms']), 6)
                    def both(key):
                        return int(r[key])+int(r['fine_'+key])
                    r['passes'] = both('visits')-both('hits')
                    r['qualified_skips'] = both('fast_skips')
                    r['unique_pass_cells'] = both('pass_cells')
                    if mode != 'direct':
                        for key in ('pass_cells', 'fine_pass_cells'):
                            if r[key] != runs['block'][i][key]:
                                raise ValueError('different pass coverage')
                rows.extend(data)
    with (args.output/'frames.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    report = json.dumps(summarize(rows, modes), indent=2)
    (args.output/'summary.json').write_text(report+'\n')
    print(report)


if __name__ == '__main__':
    run()
