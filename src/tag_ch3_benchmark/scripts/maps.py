"""Read CH2 originals, write only CH3 candidates. Offline XY screening, not Nav2 admission."""
from plan import ROOT, sha, tasks, check, transform
import json
import math
from pathlib import Path
import cv2
import numpy as np
import yaml
from scipy.spatial import cKDTree

from geometry import WORLD_ROOT, FROZEN, obstacles, start_transform, load_snapshot, map_origin

OUT = ROOT/'maps'
STEP = .005
R = math.hypot(.23,.20)
cv2.setNumThreads(1)


def historical(scene):
    number = '649005' if scene=='corridor' else '649002'
    ep = Path.home()/'TAG_CH2_V649/runs'/number/'episode'
    m = ep/'metrics/full_map_artifacts'
    def read(p):
        return json.loads(p.read_bytes())
    g = read(ep/'gazebo_initial_entity_pose.json')
    check(g['world_sha256']==FROZEN[scene]['world'], 'HISTORY_WORLD')
    _, t, d = start_transform(g, read(m/'numeric_tf_samples.json'))
    entry, = [v for v in read(m/'artifact_manifest.json')['files'] if v['name']=='exploration_end']
    meta, grid, a, b = load_snapshot(m,entry)
    check(a==meta['data_sha256'] and b==meta['compressed_sha256'] and meta['status']=='VALID'
          and meta['run_id']==g['episode_id'] and meta['frame_id']=='map', 'HISTORY_MAP')
    angle, origin = map_origin(meta)
    check(abs(angle)<1e-6 and abs(meta['resolution_m']-.05)<1e-6, 'GRID')
    check(set(np.unique(grid)) <= {-1,0,100}, 'NON_TRINARY')
    return grid, origin, [*t.tolist(),d['world_to_map_yaw_rad']], dict(run=number,raw_sha=a,gz_sha=b)


def reference(polygons):
    # Rasterize projected collision hulls on a 5 mm subgrid. Occupied if touched.
    pts=np.concatenate(polygons).reshape(-1,2)
    origin=np.floor(pts.min(0))-1
    size=np.ceil((pts.max(0)+1-origin)/.05).astype(int)
    check(max(size)<1000,'RASTER_SIZE')
    sub=np.zeros(tuple(size[::-1]*10),np.uint8)
    for hull in polygons:
        cv2.fillConvexPoly(sub,np.rint((hull-origin)/.005).astype('int32'),100)
    grid=sub.reshape(size[1],10,size[0],10).max(axis=(1,3)).astype('int8')
    # Outside is unknown, not a shortcut around perimeter walls.
    outside=grid.copy()
    cv2.floodFill(outside.view(np.uint8),None,(0,0),255)
    return outside,origin,[0.,0.,0.],dict(method='projected collision hulls, 5mm subgrid')


def indices(xy, origin, tf):
    c,s=math.cos(tf[2]),math.sin(tf[2])
    return np.floor((xy@np.array([[c,s],[-s,c]])+tf[:2]-origin)/.05).astype(int).T


def door(grid,origin,tf,x):
    xs=x+np.arange(-800,801)*.001
    widths=[]
    for y in np.arange(1.94,2.061,.005):
        ix,iy=indices(np.column_stack((xs,np.full_like(xs,y))),origin,tf)
        blocked=np.flatnonzero(grid[iy,ix]!=0)
        if 800 in blocked:
            widths.append(0.)
            continue
        left,right=blocked[blocked<800],blocked[blocked>800]
        if len(left) and len(right):
            widths.append((right.min()-left.max()-1)*.001)
    check(widths,'DOOR_NOT_BOUNDED')
    return round(float(min(widths)),3)


def witness(spec,polys):
    points=[spec['start'][:2],*spec['via'],spec['goal'][:2]]
    xy=np.vstack([np.linspace(p,q,1+math.ceil(math.dist(p,q)/STEP))
                  for p,q in zip(points,points[1:])])
    low=xy.min(0)-2.5
    high=xy.max(0)+2.5
    near=[v for v in polys if (v.max((0,1))>=low).all() and (v.min((0,1))<=high).all()]
    gap=min(-cv2.pointPolygonTest(v,tuple(p),True) for v in near for p in xy)
    bound=gap-R-STEP/2
    check(bound>0,'COLLISION')
    return xy,round(bound,5)


def assess(xy,spec,grid,origin,tf):
    ix,iy=indices(xy,origin,tf)
    check(min(ix)>=0 and min(iy)>=0 and max(ix)<grid.shape[1] and max(iy)<grid.shape[0],'BOUNDS')
    dt=cv2.distanceTransform((grid==0).astype('uint8'),cv2.DIST_L2,0)*.05
    minimum=float(dt[iy,ix].min())
    width=door(grid,origin,tf,spec['door_x']) if 'door_x' in spec else None
    mapped=np.array([transform([x,y,0],tf)[:2] for x,y in xy])
    cells=origin+.05*(np.argwhere(grid!=0)[:,::-1]+.5)
    lower=float(cKDTree(cells).query(mapped)[0].min()-R-STEP/2-.05/math.sqrt(2))
    return {"pass":bool(lower>0 and (width is None or width>.40)),
            "grid_disk_clearance_bound_m":round(lower,5),
            'min_cell_center_m':round(minimum,4),'door_m':width,
            'start_goal':[int(grid[iy[j],ix[j]]) for j in (0,-1)]}


def export(name,grid,origin,tf,source,scene):
    base=OUT/name
    pgm=base.with_suffix('.pgm')
    pixels=np.flipud(np.where(grid<0,128,np.where(grid==0,254,0))).astype('uint8')
    check(cv2.imwrite(str(pgm),pixels),'PGM')
    check(np.array_equal(pixels,cv2.imread(str(pgm),0)),'PGM_ROUNDTRIP')
    meta=base.with_suffix('.yaml')
    meta.write_text(yaml.safe_dump(dict(image=pgm.name,mode='trinary',resolution=.05,
        origin=[*origin.tolist(),0.],negate=0,occupied_thresh=.65,free_thresh=.25)))
    from plan import expected_grid
    expected_grid(pixels.tobytes(), yaml.safe_load(meta.read_text()))
    return dict(yaml=meta.name,tf=tf,source=source,world_sha=FROZEN[scene]['world'],
                files={f.name:sha(f) for f in (meta,pgm)})


def build():
    report=dict(tasks_sha=sha(ROOT/'config/tasks.yaml'),selected={},tasks={},maps={})
    for scene in ['corridor','bookstore']:
        w=WORLD_ROOT/scene/(scene+'.world')
        check(sha(w)==FROZEN[scene]['world'],'WORLD')
        polys=[cv2.convexHull(v.astype('float32')) for _,v in obstacles(scene,w)]
        candidates={'slam':historical(scene),'world':reference(polys)}
        for kind,data in candidates.items():
            name=scene+'_'+kind
            report['maps'][name]=export(name,*data,scene)
        for key,spec in tasks().items():
            if spec['scene']!=scene:
                continue
            xy,gap=witness(spec,polys)
            result={k:assess(xy,spec,*v[:3]) for k,v in candidates.items()}
            result['continuous_clearance_lower_m']=gap
            report['tasks'][key]=result
            print(key,result)
        selected='world'
        report['selected'][scene]=dict(kind=selected,**report['maps'][scene+'_'+selected])
    (OUT/'audit.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    build()
