"""Independent small-replay verifier and preview. The online mapper does not use NumPy."""
import argparse
import gzip
import sqlite3
from pathlib import Path
import numpy as np


def unpack(data):
    tile = np.full((256, 16), data[0] & 127, dtype=np.uint8)
    if data[0] & 128:
        k, first = 1, 0
        while k < len(data):
            end, n = data[k:k+2]
            k += 2
            for event in data[k:k+n]:
                tile[first:end+1, event >> 4:] = (event >> 2) & 3
            k += n
            first = end + 1
        assert k == len(data) and first == 256
    else:
        for event, col in zip(data[1::2], data[2::2]):
            tile[col, event >> 4:] = (event >> 2) & 3
    return tile.reshape(16, 16, 16).transpose(1, 0, 2)


def read(folder):
    a = np.atleast_1d(np.genfromtxt(folder/'frames.csv', delimiter=',', names=True))
    nx, ny = int(a[0]['nx']), int(a[0]['ny'])
    path = folder/'slice.bin'
    raw = path.read_bytes() if path.exists() else gzip.decompress((folder/'slice.bin.gz').read_bytes())
    planes = np.frombuffer(raw, np.uint8).reshape(len(a), 2, nx, ny)
    left = a['lo_x'].astype(int)
    down = a['lo_y'].astype(int)
    x0, y0 = left.min(), down.min()
    shape = (left.max()-x0+nx, down.max()-y0+ny)
    if np.prod(shape, dtype=float)*len(a) > 1e8:
        raise ValueError('Crop the replay for offline verification')
    history = np.zeros((len(a), *shape), np.uint8)
    for i, (flag, prob) in enumerate(planes):
        if i:
            history[i] = history[i-1]
        x, y = left[i]-x0, down[i]-y0
        view = history[i, x:x+nx, y:y+ny]
        if np.any(prob != 255):
            view[:] = flag & 3
            check = outline(history[i])[x:x+nx, y:y+ny]
            assert np.array_equal(check, (flag & 8) != 0), i
    return a, planes, history, x0, y0


def outline(grid):
    u = np.pad(grid == 0, 1, constant_values=True)
    return (grid == 1) & (u[:-2, 1:-1] | u[2:, 1:-1] | u[1:-1, :-2] | u[1:-1, 2:])


def verify(folder, a, planes, history, x0, y0):
    db = sqlite3.connect((folder/'history.sqlite').resolve().as_uri()+'?mode=ro', uri=True)
    rows = db.execute('SELECT x,y,z,data,nf FROM blocks').fetchall()
    db.close()
    grid = {}
    for bx, by, bz, data, _ in rows:
        tile = unpack(data)
        for i, j, k in zip(*np.nonzero(tile)):
            grid[bx*16+i, by*16+j, bz*16+k] = tile[i, j, k]
    counts = {}
    layer = np.zeros_like(history[-1])
    for g, state in grid.items():
        if g[2] == int(a[-1]['slice_z']):
            layer[g[0]-x0, g[1]-y0] = state
        if state != 1:
            continue
        b = tuple(i//16 for i in g)
        for axis in range(3):
            for sign in (-1, 1):
                neighbor = list(g)
                neighbor[axis] += sign
                if tuple(neighbor) not in grid:
                    counts[b] = counts.get(b, 0)+1
    assert np.array_equal(layer, history[-1])
    assert all(counts.get((x,y,z), 0) == n for x,y,z,_,n in rows)
    assert sum(counts.values()) == a[-1]['faces']
    print('PASS', len(a), 'frames,', len(rows), 'blocks,', sum(counts.values()), 'directed faces')
    print('free / occupied', np.bincount(list(grid.values()), minlength=3)[1:].tolist())
    print('slice free / occupied', np.bincount(layer.ravel(), minlength=3)[1:].tolist())
    print('integration median / p95 ms', np.percentile(a['ms'], [50,95]).round(2).tolist())


def preview(dest, a, planes, history, x0, y0):
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Rectangle, Patch
    plt.rcParams['font.sans-serif'] = ['Noto Sans CJK SC','Noto Sans CJK JP','DejaVu Sans']
    palette = ['#e6ebef','#9cdad3','#173d55','#db7629']
    fig, axes = plt.subplots(3, 1, figsize=(10, 8.8), layout='constrained')
    res = a[0]['res']
    for ax, i in zip(axes, [0, min(49, len(a)-1), len(a)-1]):
        r = a[i]
        grid = history[i].copy()
        grid[outline(grid)] = 3
        ax.imshow(grid, cmap=ListedColormap(palette), vmin=0, vmax=3, interpolation='nearest',
                  extent=(y0*res,(y0+grid.shape[1])*res,(x0+grid.shape[0])*res,x0*res))
        ax.add_patch(Rectangle((r['lo_y']*res,r['lo_x']*res),r['ny']*res,r['nx']*res,
                               color='#3866c3', linestyle='--', linewidth=1.4, fill=False))
        ax.plot(a['y'][:i+1],a['x'][:i+1],color='#3866c3',linewidth=1.5)
        ax.plot(r['y'],r['x'],'o',color='#3866c3',markersize=6, markeredgecolor='white')
        ax.set_title(f"第 {i+1} 帧    ·    已知 {np.count_nonzero(grid):,} 格    ·    全图 {int(r['faces']):,} 个前沿面",
                     loc='left', fontsize=11)
        ax.set_ylabel('X (m)')
        ax.spines[:].set_visible(False)
    axes[-1].set_xlabel('Y (m)')
    axes[0].legend(handles=[Patch(color=c,label=t) for c,t in zip(palette+['#3866c3'],
                   ['未知','空闲','占用','水平前沿','窗口与轨迹'])], ncol=5, frameon=False,
                   loc='lower right',fontsize=9)
    z = a[0]['slice_z']*res
    fig.suptitle(f'全局历史地图    /    高度 {z:g} 至 {z+res:g} m    /    每格 {res:g} m')
    fig.savefig(dest, dpi=150)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folder', type=Path)
    parser.add_argument('--png', type=Path)
    args = parser.parse_args()
    data = read(args.folder)
    verify(args.folder, *data)
    if args.png:
        preview(args.png, *data)
