#!/usr/bin/env python3
"""Generate a conservative, closed-loop map-frame centerline with detailed diagnostics from a saved ROS occupancy map.

Dependencies: python3-numpy, python3-scipy, python3-yaml.
This is a centerline generator, NOT minimum-time raceline optimization.
It deliberately fails closed when no clear closed loop can be found.
"""
import argparse
import hashlib
import json
import csv
from collections import deque
from pathlib import Path
import math
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter1d, label, binary_fill_holes
import yaml


def read_pgm(path):
    """Binary P5 or ASCII P2 grayscale PGM, supporting comments and 8/16-bit pixels."""
    with open(path, 'rb') as f:
        def token():
            tok = bytearray()
            while True:
                c = f.read(1)
                if not c:
                    if tok:
                        return bytes(tok)
                    raise ValueError('Unexpected end of PGM header')
                if c == b'#' and not tok:
                    f.readline()
                    continue
                if c in b' \t\r\n':
                    if tok:
                        return bytes(tok)
                    continue
                if c == b'#':
                    f.readline()
                    return bytes(tok)
                tok.extend(c)
        magic = token()
        if magic not in (b'P5', b'P2'):
            raise ValueError('Only P5/P2 PGM supported: ' + repr(magic))
        w, h, maxval = int(token()), int(token()), int(token())
        if not (0 < w < 20000 and 0 < h < 20000 and 1 <= maxval <= 65535):
            raise ValueError('Invalid PGM geometry')
        if magic == b'P5':
            raw = f.read(w * h * (2 if maxval > 255 else 1))
            if len(raw) < w * h * (2 if maxval > 255 else 1):
                raise ValueError('PGM pixel data truncated')
            arr = np.frombuffer(raw, dtype='>u2' if maxval > 255 else np.uint8).reshape(h, w)
        else:
            arr = np.array([int(token()) for _ in range(w*h)]).reshape(h, w)
        return arr.astype(float) * (255.0 / maxval)


def thin_zhang_suen(mask):
    """Binary skeletonization without skimage/OpenCV dependencies."""
    p = np.pad(mask.astype(bool), 1)
    for _ in range(max(mask.shape) * 2):
        removed = 0
        for phase in (0, 1):
            a = p[1:-1, 1:-1]
            p2 = p[:-2, 1:-1]
            p3 = p[:-2, 2:]
            p4 = p[1:-1, 2:]
            p5 = p[2:, 2:]
            p6 = p[2:, 1:-1]
            p7 = p[2:, :-2]
            p8 = p[1:-1, :-2]
            p9 = p[:-2, :-2]
            ns = [p2,p3,p4,p5,p6,p7,p8,p9]
            b = sum(z.astype(np.uint8) for z in ns)
            tr = sum((~ns[i] & ns[(i+1) % 8]).astype(np.uint8) for i in range(8))
            if phase == 0:
                mask_del = a & (b >= 2) & (b <= 6) & (tr == 1) & ~(p2 & p4 & p6) & ~(p4 & p6 & p8)
            else:
                mask_del = a & (b >= 2) & (b <= 6) & (tr == 1) & ~(p2 & p4 & p8) & ~(p2 & p6 & p8)
            removed += int(mask_del.sum())
            a[mask_del] = False
        if removed == 0:
            break
    return p[1:-1, 1:-1]


def skeleton_graph(skel):
    pts = [tuple(map(int, p)) for p in np.argwhere(skel)]
    coords = set(pts)
    g = {p: set() for p in pts}
    steps = [(dr,dc) for dr in (-1,0,1) for dc in (-1,0,1) if (dr,dc)!=(0,0)]
    for r,c in pts:
        for dr,dc in steps:
            q = (r+dr,c+dc)
            if q not in coords:
                continue
            # Prevent redundant triangular connections at a right-angle corner.
            if dr and dc and ((r+dr,c) in coords or (r,c+dc) in coords):
                continue
            g[(r,c)].add(q)
    # Iteratively prune dead-end branches, leaving only the cyclic backbone.
    leaves = deque(x for x, neigh in g.items() if len(neigh) <= 1)
    while leaves:
        x = leaves.popleft()
        if x not in g or len(g[x]) > 1:
            continue
        for y in list(g[x]):
            g[y].discard(x)
            if len(g[y]) <= 1:
                leaves.append(y)
        del g[x]
    return g


def choose_long_cycle(g, resolution, min_length=5.0, min_area=1.0):
    # Find fundamental cycles. Pick the longest closed loop enclosing track area.
    sys.setrecursionlimit(max(sys.getrecursionlimit(), len(g)*2 + 100))
    state = {}
    parents = {}
    best, best_length = None, 0.0

    def evaluate(cyc):
        nonlocal best, best_length
        if len(cyc) < 20:
            return
        arr = np.asarray(cyc, dtype=float)
        diffs = np.diff(np.vstack((arr,arr[0])), axis=0)
        length = float(np.linalg.norm(diffs,axis=1).sum() * resolution)
        # Pixel-space enclosed area (rotation/mirroring preserves magnitude).
        area = abs(float(np.dot(arr[:,1],np.roll(arr[:,0],-1)) -
                         np.dot(arr[:,0],np.roll(arr[:,1],-1))) / 2.0) * resolution**2
        if length >= min_length and area >= min_area and length > best_length:
            best, best_length = cyc, length

    def visit(u):
        state[u] = 1
        for v in g[u]:
            if v == parents.get(u):
                continue
            if v not in state:
                parents[v] = u
                visit(v)
            elif state[v] == 1:
                cyc = [u]
                x = u
                while x != v:
                    x = parents.get(x)
                    if x is None or len(cyc) > len(g):
                        break
                    cyc.append(x)
                if cyc[-1] == v:
                    evaluate(cyc)
        state[u] = 2

    for u in g:
        if u not in state:
            visit(u)
    if best is None:
        raise RuntimeError('No valid closed track loop detected. Mapping may be incomplete, '
                           'or free space does not form a closed corridor. Do NOT drive.')
    return best, best_length


def world_coords(cycle, h, res, origin):
    a = np.asarray(cycle, dtype=float)
    lx = (a[:,1] + .5)*res
    ly = (h - a[:,0] - .5)*res
    theta = float(origin[2] if len(origin) > 2 else 0)
    co,si = math.cos(theta),math.sin(theta)
    return np.column_stack((origin[0]+co*lx-si*ly, origin[1]+si*lx+co*ly))


def resample_closed(coords, spacing):
    closed = np.vstack((coords,coords[0]))
    d = np.linalg.norm(np.diff(closed,axis=0),axis=1)
    valid = d > 1e-9
    # Drop duplicate neighbors to avoid np.interp zero-intervals.
    nodes = np.vstack((closed[:-1][valid],closed[-1]))
    seg = np.linalg.norm(np.diff(nodes,axis=0),axis=1)
    s = np.r_[0, np.cumsum(seg)]
    n = max(40, int(np.ceil(s[-1]/spacing)))
    t = np.linspace(0,s[-1],n,endpoint=False)
    return np.column_stack((np.interp(t,s,nodes[:,0]),np.interp(t,s,nodes[:,1])))


def world_to_rowcol(points, shape, res, origin):
    x, y = points[:,0]-origin[0], points[:,1]-origin[1]
    theta=float(origin[2] if len(origin)>2 else 0)
    co,si=math.cos(theta),math.sin(theta)
    lx=co*x+si*y
    ly=-si*x+co*y
    col=np.floor(lx/res).astype(int)
    row=shape[0]-1-np.floor(ly/res).astype(int)
    return row,col


def check_clearance(points, dist_m, res, origin, min_clear):
    # Densely test every segment. Pixel-center EDT minus half diagonal of a pixel.
    d=np.linalg.norm(np.diff(np.vstack((points,points[0])),axis=0),axis=1)
    segments=[]
    for i in range(len(points)):
        j=(i+1)%len(points)
        steps=max(2,int(np.ceil(d[i]/(res*.4))))
        t=np.linspace(0,1,steps,endpoint=False)
        segments.append(points[i][None,:]*(1-t[:,None])+points[j][None,:]*t[:,None])
    samples=np.concatenate(segments,axis=0)
    rows,cols=world_to_rowcol(samples,dist_m.shape,res,origin)
    valid=(rows>=0)&(rows<dist_m.shape[0])&(cols>=0)&(cols<dist_m.shape[1])
    values=np.full(len(samples),-1.,dtype=float)
    values[valid]=dist_m[rows[valid],cols[valid]] - res*math.sqrt(2)/2
    return bool(np.all(values>=min_clear)),float(np.min(values))


def generate(args):
    map_yaml = Path(args.map).resolve()
    with map_yaml.open(encoding='utf-8') as f:
        cfg=yaml.safe_load(f)
    img_path=Path(cfg['image'])
    if not img_path.is_absolute():
        img_path=map_yaml.parent/img_path
    vals=read_pgm(img_path)
    res=float(cfg['resolution']); origin=list(map(float,cfg['origin']))
    if res<=0 or int(cfg.get('negate',0))!=0:
        raise RuntimeError('This version requires a standard negate: 0 ROS map and positive resolution.')
    # ROS map_saver trinary PGM: 254=free, 205=unknown, 0=occupied.
    # Treat unknown as blocked. Avoid accidentally treating 205 as free!
    free=(vals>=250)
    if free.sum()<50:
        raise RuntimeError('Very few known-free pixels. Check saved map and format.')
    # Retain the largest 8-connected free component, normally the track corridor.
    structure=np.ones((3,3),dtype=np.uint8)
    comp,n=label(free,structure)
    counts=np.bincount(comp.ravel());counts[0]=0
    free=comp==int(counts.argmax())
    # A complete race track should be an annular free corridor with a sizeable
    # enclosed interior island. If the loop is open, do not invent a raceline.
    holes=binary_fill_holes(free) & (~free)
    hole_labels,hole_count=label(holes,np.ones((3,3),dtype=np.uint8))
    if hole_count==0:
        raise RuntimeError('Track interior is not enclosed by known-free track pixels. '
                           'Finish a complete mapping lap before generating a path.')
    hole_sizes=np.bincount(hole_labels.ravel())
    hole_sizes[0]=0
    hole_id=int(hole_sizes.argmax())
    if hole_sizes[hole_id]*res**2 < args.min_area:
        raise RuntimeError('No sufficiently large enclosed track interior detected; mapping may be incomplete.')
    # Isolate the medial curve of the observed drivable corridor.
    skel=thin_zhang_suen(free)
    graph=skeleton_graph(skel)
    if len(graph)<20:
        raise RuntimeError('No usable skeleton in the map. Do NOT drive.')
    cycle,length=choose_long_cycle(graph,res,args.min_length,args.min_area)
    raw=world_coords(cycle,vals.shape[0],res,origin)
    # Reject accidental cycles which do not surround the track's inner island.
    interior=np.argwhere(hole_labels==hole_id)
    island_xy=world_coords([interior[len(interior)//2]],vals.shape[0],res,origin)[0]
    def contains_point(poly,point):
        x,y=point
        inside=False
        for a,b in zip(poly,np.roll(poly,-1,axis=0)):
            if ((a[1]>y)!=(b[1]>y)) and (x < (b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]):
                inside=not inside
        return inside
    if not contains_point(raw,island_xy):
        raise RuntimeError('Extracted loop does not surround the track interior. Do NOT drive.')
    path=resample_closed(raw,args.spacing)
    dist=distance_transform_edt(free)*res
    chosen=None
    # Preserve the original candidates first; then explore more smoothing values.
    # Every candidate is still required to pass BOTH unchanged safety thresholds.
    baselines = [args.smooth, args.smooth*1.5, args.smooth*.7, args.smooth*.4, 0.0]
    extra = [0.03, 0.05, 0.08, 0.10, 0.14, 0.20, 0.24, 0.30, 0.36, 0.42, 0.50, 0.65, 0.80]
    candidates = list(dict.fromkeys(round(x, 5) for x in baselines + extra if x >= 0))
    evaluations = []
    print(f'MAP: size={vals.shape[1]}x{vals.shape[0]}, res={res:.3f}m, '
          f'free_cells={int(free.sum())}, loop_length={length:.2f}m, '
          f'points={len(path)}', flush=True)
    print(f'LIMITS: clearance >= {args.clearance:.3f}m, '
          f'abs(curvature) <= {args.max_curvature:.3f}/m', flush=True)
    for sigma_m in candidates:
        cand=path.copy()
        if sigma_m>0:
            sigma=sigma_m/(float(length)/len(cand))
            cand[:,0]=gaussian_filter1d(cand[:,0],sigma,mode='wrap')
            cand[:,1]=gaussian_filter1d(cand[:,1],sigma,mode='wrap')
        ok,actual=check_clearance(cand,dist,res,origin,args.clearance)
        before=np.roll(cand,1,axis=0)
        after=np.roll(cand,-1,axis=0)
        ang_before=np.arctan2(cand[:,1]-before[:,1],cand[:,0]-before[:,0])
        ang_after=np.arctan2(after[:,1]-cand[:,1],after[:,0]-cand[:,0])
        turn=np.arctan2(np.sin(ang_after-ang_before),np.cos(ang_after-ang_before))
        ds=(np.linalg.norm(cand-before,axis=1)+np.linalg.norm(after-cand,axis=1))/2
        max_kappa=float(np.max(np.abs(turn)/np.maximum(ds,1e-8)))
        curv_ok = max_kappa <= args.max_curvature
        evaluations.append((sigma_m,actual,max_kappa,ok,curv_ok))
        result='PASS' if (ok and curv_ok) else (
            ('CLEARANCE ' if not ok else '') + ('CURVATURE' if not curv_ok else ''))
        print(f'  smoothing={sigma_m:.3f}m  min_clear={actual:.3f}m  '
              f'max_abs_curvature={max_kappa:.3f}/m  {result}',flush=True)
        if ok and curv_ok:
            chosen=(cand,sigma_m,actual,max_kappa)
            break
    if chosen is None:
        enough_clear=[e for e in evaluations if e[3]]
        enough_curv=[e for e in evaluations if e[4]]
        print('DIAGNOSTIC: clearance_pass=%d/%d, curvature_pass=%d/%d' % (
            len(enough_clear),len(evaluations),len(enough_curv),len(evaluations)),flush=True)
        best_clear=max(evaluations,key=lambda e:e[1])
        best_turn=min(evaluations,key=lambda e:e[2])
        print(f'  highest_clearance: smoothing={best_clear[0]:.3f}m, '
              f'clear={best_clear[1]:.3f}m, curve={best_clear[2]:.3f}/m',flush=True)
        print(f'  lowest_curvature: smoothing={best_turn[0]:.3f}m, '
              f'clear={best_turn[1]:.3f}m, curve={best_turn[2]:.3f}/m',flush=True)
        raise RuntimeError('No candidate passes BOTH existing safety checks. '
                           'Do not lower safety thresholds without inspecting the map. Do NOT drive.')
    path,sigma_m,min_clear,max_kappa=chosen
    # Winding and start point will be set after AMCL TF by the ROS publisher.
    nxt=np.roll(path,-1,axis=0)
    prev=np.roll(path,1,axis=0)
    yaw=np.arctan2(nxt[:,1]-prev[:,1],nxt[:,0]-prev[:,0])
    s=np.r_[0.0,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]
    outfile=Path(args.output)
    outfile.parent.mkdir(parents=True,exist_ok=True)
    # Atomic swap prevents publisher reading a half-written CSV.
    tmp=outfile.with_name(outfile.name+'.tmp')
    with tmp.open('w',newline='',encoding='utf-8') as f:
        w=csv.writer(f,delimiter=';')
        w.writerow(['s_m','x_m','y_m','psi_rad'])
        for i,p in enumerate(path):
            w.writerow([f'{s[i]:.6f}',f'{p[0]:.6f}',f'{p[1]:.6f}',f'{yaw[i]:.6f}'])
    tmp.replace(outfile)
    # Bind the CSV to the exact PGM used to generate it (fail closed on stale maps).
    meta = {
        'map_sha256': hashlib.sha256(img_path.read_bytes()).hexdigest(),
        'yaml_sha256': hashlib.sha256(map_yaml.read_bytes()).hexdigest(),
        'path_sha256': hashlib.sha256(outfile.read_bytes()).hexdigest(),
        'map_yaml': str(map_yaml),
        'min_clearance_m': round(float(min_clear), 5),
        'requested_clearance_m': args.clearance,
        'max_curvature_rad_per_m': round(max_kappa,5),
        'resolution_m': res,
        'points': len(path),
    }
    meta_path=Path(str(outfile)+'.meta.json')
    meta_tmp=Path(str(meta_path)+'.tmp')
    meta_tmp.write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
    meta_tmp.replace(meta_path)
    total=float(np.linalg.norm(np.diff(np.vstack((path,path[0])),axis=0),axis=1).sum())
    print(f'OK: {outfile}  points={len(path)}  lap_length={total:.2f}m')
    print(f'Minimum validated map clearance={min_clear:.3f}m  required={args.clearance:.3f}m  smoothing={sigma_m:.3f}m  max_curvature={max_kappa:.3f}/m')
    print('CAUTION: map-based geometric centerline only (NOT an optimized raceline).')
    print('Inspect RViz path and obstacles before enabling Mode Manager.')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--map',default='/root/maps/limo_map.yaml',help='Saved nav2_map_server YAML')
    ap.add_argument('--output',default='/root/maps/global_path_generated.csv')
    ap.add_argument('--clearance',type=float,default=.21,help='Required vehicle footprint center-to-obstacle clearance (m)')
    ap.add_argument('--spacing',type=float,default=.08,help='Path sample spacing (m)')
    ap.add_argument('--smooth',type=float,default=.18,help='Smoothing scale (m)')
    ap.add_argument('--min-length',type=float,default=5.)
    ap.add_argument('--min-area',type=float,default=1.)
    ap.add_argument('--max-curvature',type=float,default=2.5,help='Maximum centerline curvature (rad/m)')
    args=ap.parse_args()
    if args.clearance<.195 or args.spacing<=0 or args.smooth<0 or args.max_curvature<=0:
        ap.error('clearance must be >= 0.195m, spacing >0, smooth >=0')
    try:
        generate(args)
    except (RuntimeError,ValueError,FileNotFoundError,KeyError) as e:
        sys.exit('ERROR: '+str(e))
if __name__=='__main__':
    main()
