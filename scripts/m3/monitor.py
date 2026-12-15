"""Detect new returns inside the remaining swept corridor without spawn metadata."""
import numpy as np
from scipy.spatial import cKDTree


def obstruction(points, path, radius):
    if len(path)<2:
        return None
    # Bound spatial search; ignore distant returns until they enter the local volume.
    start=np.asarray(path[0])
    nearby=points[np.linalg.norm(points-start,axis=1)<2.4]
    if len(nearby)<3:
        return None
    samples=[]
    for a,b in zip(path,path[1:]):
        samples.extend(np.linspace(a,b,1+max(1,int(np.ceil(np.linalg.norm(np.subtract(a,b))/.05)))))
    hits=nearby[cKDTree(samples).query(nearby,distance_upper_bound=radius+.03)[0]<radius+.03]
    if len(hits)<3:
        return None
    pivot=hits[np.linalg.norm(hits-start,axis=1).argmin()]
    cluster=hits[np.linalg.norm(hits-pivot,axis=1)<.6]
    if len(cluster)<3:
        return None
    return np.median(cluster,axis=0)
