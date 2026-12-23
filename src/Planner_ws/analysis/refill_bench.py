#!/usr/bin/env python3
"""固定 SIMD 和动态补位同机对照。在 Noetic 容器内执行，需启用 AVX-512。"""
import argparse
import csv
import json
import statistics
import subprocess
import tempfile
from pathlib import Path

from observation_bench import BIN, WORKSPACE, check, read

FIXED = 'simd'
DYNAMIC = 'simd_refill'
MODES = (FIXED, DYNAMIC)
SCHEDULING = {'mode', 'simd_slots', 'simd_refills', 'scratch_bytes', 'ms'}
REPEATS = 4


def replay(folder, lidar, repeat, mode):
    """@brief 审计完整轨迹，复用逐格参考、历史块及切片校验。
    @param folder 独占的临时目录。
    @param lidar 雷达编号。
    @param repeat 当前轮次，从 1 开始。
    @param mode 显式调度策略名。
    @return 时间戳对齐的逐帧数据。发生回退或审计差异时终止。
    """
    bag = WORKSPACE / 'runs/forest' / f'lidar{lidar}' / 'forest.bag'
    command = [str(BIN), str(bag), str(folder), '/cloud_registered', '/Odometry',
               '0', '0', '0', '2', '--forest', '--hierarchical', '--ray-updates=' + mode]
    subprocess.run(command, check=True)
    rows = list(check(folder, lidar, repeat, mode))

    # 旧脚本只累加了粗层局部耗时。联合射线已包含细层几何，另加细层帧末融合。
    for row in rows:
        row['local_ms'] = round(row['local_ms'] + float(row['fine_ms']), 6)
        if row['simd_rays'] != row['rays'] or not int(row['simd_packets']):
            raise ValueError('SIMD path not active')
        if not 0 < int(row['simd_active']) <= int(row['simd_slots']):
            raise ValueError('invalid SIMD occupancy')
    if mode == DYNAMIC and not any(int(row['simd_refills']) for row in rows):
        raise ValueError('refill path not exercised')
    return rows


def verify(fixed, dynamic):
    """@brief 逐帧核验原序工作量不变量与业务计数，出现差异直接报错。
    @param fixed 固定八路记录。
    @param dynamic 同帧补位记录。
    """
    for key, expected in fixed.items():
        if key in SCHEDULING or key.endswith('_ms'):
            continue
        if dynamic[key] != expected:
            raise ValueError(f"frame {fixed['frame']} mismatch in {key}")


def summarize(rows):
    """@brief 分别汇总同一工作负载的两条路径，正降幅表示更快。
    @param rows 同一雷达或相同合成长短比例的记录。
    @return 各模式 P50、P95、向量利用率和主要缓冲容量，时间为毫秒。
    """
    summary = {}
    for mode in MODES:
        data = [row for row in rows if row['mode'] == mode]
        active = sum(int(row['simd_active']) for row in data)
        slots = sum(int(row['simd_slots']) for row in data)
        metrics = {
            'frames': len(data),
            'active_pct': round(100 * active / slots, 2),
            'refills_per_frame': round(statistics.mean(int(row['simd_refills']) for row in data), 2),
            'scratch_bytes_peak': max(int(row['scratch_bytes']) for row in data),
        }

        # 各列独立取分位数，P95 使用向上取整的秩。
        for field in ('ray_ms', 'local_ms', 'ms'):
            if field not in data[0]:
                continue
            times = sorted(float(row[field]) for row in data)
            metrics[field + '_p50'] = round(statistics.median(times), 4)
            metrics[field + '_p95'] = round(times[(95 * len(times) + 99) // 100 - 1], 4)
        summary[mode] = metrics

    for field in ('ray_ms_p50', 'ms_p50', 'ms_p95'):
        ratio = summary[DYNAMIC][field] / summary[FIXED][field]
        summary[field + '_reduction_pct'] = round(100 * (1 - ratio), 2)
    return summary


def run():
    """@brief 单进程交替运行两策略，向新目录写入森林、合成逐帧记录及汇总。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)

    # 无共享数据库，每次从空地图开始，按轮次交换先后顺序。
    rows = []
    for repeat in range(1, REPEATS + 1):
        for lidar in (3, 2):
            pair = {}
            for mode in MODES if repeat % 2 else reversed(MODES):
                print(repeat, lidar, mode, flush=True)
                with tempfile.TemporaryDirectory(dir='/dev/shm') as folder:
                    pair[mode] = replay(Path(folder) / 'run', lidar, repeat, mode)
                rows.extend(pair[mode])
            for fixed, dynamic in zip(pair[FIXED], pair[DYNAMIC]):
                verify(fixed, dynamic)

    with (args.output / 'forest.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    results = {f'lidar{lidar}': summarize([row for row in rows if row['lidar'] == lidar])
               for lidar in (3, 2)}

    # 压力测试建图使用内存库，检查与输出不计入 integrate。
    stress = args.output / 'stress.csv'
    with stress.open('w') as stream:
        subprocess.run([str(BIN.with_name('refill_check')), '--bench'], stdout=stream, check=True)
    synthetic = read(stress)
    for count in ('1', '4', '8'):
        group = [row for row in synthetic if row['long_per_eight'] == count]
        results[f'long_{count}_of_8'] = summarize(group)
    (args.output / 'summary.json').write_text(json.dumps(results, indent=2) + '\n')


if __name__ == '__main__':
    run()
