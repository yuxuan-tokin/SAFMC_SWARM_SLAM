import numpy as np
SIDE=360
RES=.05
def reference(WALLS,PILLARS):
    from scipy.ndimage import binary_erosion, distance_transform_edt
    east = -9 + (np.arange(SIDE)+.5)*RES
    north = -east
    n,e=np.meshgrid(north,east,indexing="ij")
    occupied=np.zeros(n.shape,bool)
    for a,b,c,d,_ in WALLS:
        occupied |= (n>=a)&(n<b)&(e>=c)&(e<d)
    for a,b in PILLARS:
        occupied |= (n-a)**2+(e-b)**2<=.15**2
    surface=occupied & ~binary_erosion(occupied,border_value=1)
    return occupied,surface,distance_transform_edt(~surface)*RES

def score(grid, truth):
    occupied,surface,distance=truth
    pred=grid==2
    free=grid==1
    error=distance[pred]
    from scipy.ndimage import distance_transform_edt
    return dict(known_pct=float(100*np.mean(grid!=0)),
                occupied_surface_rmse_m=float(np.sqrt(np.mean(error**2))) if error.size else None,
                occupied_within_15cm_pct=float(100*np.mean(error<=.15)) if error.size else None,
                wall_coverage_15cm_pct=float(100*np.mean(distance_transform_edt(~pred)[surface]*RES<=.15)) if pred.any() else 0.,
                false_free_pct=float(100*np.count_nonzero(free&occupied)/free.sum()) if free.any() else None)
