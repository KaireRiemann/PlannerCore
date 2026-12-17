"""Verify the recorded MARSIM frames, independently decode history and render local vs global slices."""
import argparse
import csv
import json
import sqlite3
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Patch
from matplotlib.colors import ListedColormap, LinearSegmentedColormap
import numpy as np
from scipy.spatial import cKDTree

from inspect_replay import read, verify, outline, unpack

SCENE = Path(__file__).resolve().parents[1]/'src/boundary_mapping/simulation'


def signatures(path):
    with path.open() as f:
        return [(int(r['frame']), int(r['points']), int(r['cloud_hash'])) for r in csv.DictReader(f)]


def geometry(folder):
    raw=(SCENE/'pcd/forest.pcd').read_bytes().split(b'DATA binary\n',1)[1]
    points=np.frombuffer(raw,dtype='<f4').reshape(-1,4)[:,:3]
    tree=cKDTree(points)
    with sqlite3.connect((folder/'history.sqlite').as_uri()+'?mode=ro',uri=True) as db:
        rows=db.execute('SELECT x,y,z,data FROM blocks').fetchall()
    cells=np.concatenate([np.argwhere(unpack(blob)==2)+np.array([x,y,z])*16 for x,y,z,blob in rows])
    centers=(cells+0.5)*0.25
    distances=tree.query(centers)[0]
    # 可直接用 PCL 或 CloudCompare 打开。最后一列为距最近场景采样点的米数。
    with (folder/'occupied.pcd').open('wb') as stream:
        stream.write(('VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
                      f'WIDTH {len(cells)}\nHEIGHT 1\nPOINTS {len(cells)}\nDATA binary\n').encode())
        stream.write(np.column_stack([centers, distances]).astype('<f4').tobytes())
    return dict(blocks=len(rows),payload=sum(len(r[3]) for r in rows),
                db_bytes=(folder/'history.sqlite').stat().st_size,
                surface_distance_m_p50_p95=np.percentile(distances,[50,95]).round(4).tolist())


def inspect(folder,mode):
    expected=signatures(SCENE/f'lidar{mode}_reference.csv')
    observed=signatures(folder/'scans.csv')
    if observed!=expected:
        print('WARNING: renderer differs from reference, see cloud_match in report')
    data=read(folder)
    verify(folder,*data)
    a=data[0]
    b=np.genfromtxt(folder/'audit.csv',delimiter=',',names=True)
    assert len(a)==len(observed)==len(expected)==len(b)==61
    assert np.array_equal(a['points'],[row[1] for row in observed])
    assert np.array_equal(a['faces'],b['faces'])
    assert not any(b[k].any() for k in ('odds_errors','history_errors','frontier_errors'))
    assert b['evictions'][-1]>0 and max(b['outside'])>0 and a['restored'].sum()>0
    assert np.array_equal(a['frame'][a['shift']>0],[27,42])
    info=geometry(folder)
    info.update(cloud_match=sum(x==y for x,y in zip(observed,expected)),frames=len(a),
                renderer=(folder/'renderer.txt').read_text().strip(),
                p50_p95_max_ms={k:np.percentile(a[k],[50,95,100]).round(3).tolist()
                               for k in ('ms','slide_ms','ray_ms','fusion_ms','history_ms','audit_ms')},
                over_100_ms=int((a['ms']>100).sum()),restored=int(a['restored'].sum()),
                total_points=int(a['points'].sum()),peak_outside=int(max(b['outside'])),
                last={k:int(b[k][-1]) for k in b.dtype.names if k!='frame'})
    print('lidar',mode,info)
    return info,data


def plot(location,runs):
    plt.rcParams.update({'font.sans-serif':['Noto Sans CJK SC','Noto Sans CJK JP','DejaVu Sans'],
                         'font.size':10, 'axes.titleweight':'medium'})
    fg,free,occ,edge,path,bg='#1a3445','#8ad3c1','#173751','#dd7929','#8b3fa6','#edf1f4'
    hist_map=ListedColormap([bg,free,occ,edge])
    prob_map=LinearSegmentedColormap.from_list('odds',[(0,free),(.12,free),(.5,bg),(.95,occ),(1,occ)])
    fig,axes=plt.subplots(2,3,figsize=(13.6,8.5),facecolor='white')
    fig.subplots_adjust(left=.05,right=.985,bottom=.09,top=.83,wspace=.11,hspace=.24)
    fig.text(.05,.942,'森林往返建图    /    局部概率与全局历史',fontsize=17,color=fg,weight='medium')
    fig.text(.05,.897,'MARSIM   ·   水平切片 z ∈ [2.00, 2.25) m   ·   每格 0.25 m   ·   横轴 X，纵轴 Y',color=fg)
    fig.legend(handles=[Patch(color=c,label=t) for c,t in zip((free,bg,occ,edge,path),
               ('空闲','未知','占用','水平前沿','窗口与轨迹'))],ncol=5,loc='upper right',
               bbox_to_anchor=(.99,.962),frameon=False,columnspacing=1.0,handlelength=1.3)
    for ax,title in zip(axes[0],['第 34 帧  ·  局部概率','第 34 帧  ·  历史分类','第 61 帧  ·  返回后的历史分类']):
        ax.set_title(title,loc='left',color=fg,pad=10,fontsize=12)
    for row,(a,planes,h,x0,y0) in enumerate(runs):
        for col,i in enumerate([33,33,60]):
            ax=axes[row,col]
            r=a[i]; res=r['res']
            x,y=r['lo_x']*res,r['lo_y']*res
            grid=h[i].copy()
            grid[outline(grid)]=3
            extent=(x0*res,(x0+grid.shape[0])*res,y0*res,(y0+grid.shape[1])*res)
            if col==0:
                image=planes[i,1].T/254
                ax.imshow(image,cmap=prob_map,vmin=0,vmax=1,extent=(x,x+20,y,y+20),
                          origin='lower',interpolation='nearest')
                ax.set_ylabel(('通用 360°' if row==0 else 'MID-360')+'    /    Y (m)',color=fg)
            else:
                ax.imshow(grid.T,origin='lower',cmap=hist_map,extent=extent,
                          vmin=0,vmax=3,interpolation='nearest')
            ax.add_patch(Rectangle((x,y),20,20,fill=False,edgecolor=path,linestyle='--',linewidth=1.3))
            ax.plot(a['x'][:i+1],a['y'][:i+1],color=path,lw=1.4)
            ax.scatter(r['x'],r['y'],s=32,color=path,edgecolors='white',zorder=4)
            ax.set_xlim(extent[0]-.4,extent[1]+.4)
            ax.set_ylim(extent[2]-.4,extent[3]+.4)
            ax.set_xticks(np.arange(-8,17,4))
            ax.set_yticks(np.arange(-8,13,4))
            if col: ax.set_yticklabels([])
            ax.tick_params(length=0,labelsize=9,colors=fg)
            ax.spines[:].set_visible(False)
    fig.text(.05,.033,'左图按概率深浅着色，空白部分位于局部窗口外。中图与右图按最后确认的分类着色，虚线框外仍保留历史。',color=fg)
    fig.savefig(location/'forest.png',dpi=155)
    plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('directory',type=Path)
    root=parser.parse_args().directory.resolve()
    outputs={}
    runs=[]
    for mode in (2,3):
        summary,data=inspect(root/f'lidar{mode}',mode)
        outputs[f'lidar{mode}']=summary
        runs.append(data)
    plot(root,runs)
    (root/'summary.json').write_text(json.dumps(outputs,indent=2)+'\n')
