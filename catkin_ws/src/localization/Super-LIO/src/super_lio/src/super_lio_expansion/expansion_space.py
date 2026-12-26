"""Conservative free-space reconstruction in the parent's unchanged map frame."""

import cv2
import numpy as np

from .expansion_record import load_sealed, transform, require
from . import expansion_backend as backend
from .expansion_replay import scan


def observations(roots, reports):
    for root, report in zip(roots, reports):
        session = load_sealed(root, report["session"])
        for i, frame in enumerate(session["frames"]):
            pose = np.asarray(report["frames"][i]["map_from_imu"])
            sensor = transform(frame["meta"]["imu_from_lidar"])[:, 3]
            yield pose[:, :3] @ sensor + pose[:, 3], backend.world(scan(root, i, frame), pose)


def reconstruct(path, old_shape, spec, grid, samples):
    # Work in bottom-up grid indices. Retain all original cells including unknown.
    image = cv2.imread(str(path), 0)[::-1].copy()
    height, width = image.shape
    x, y = grid["offset"]
    h, w = old_shape
    res = float(spec["resolution"])
    origin = np.asarray(spec["origin"][:2])
    require(.02 <= res <= .15 and image.size <= 12000000, "free_grid_budget")
    require(abs(float(spec["origin"][2])) <= 1e-8, "unsupported_free_grid_yaw")
    if backend.native:
        space = backend.native.Space(image, x, y, w, h, origin, res)
        for sensor, world in samples:
            if not space.observe(sensor, world):
                break
        result, count = space.finish()
        require(result.shape == image.shape and np.array_equal(
            result[y:y+h,x:x+w], image[y:y+h,x:x+w]), "parent_grid_changed")
        require(cv2.imwrite(str(path), result[::-1]), "free_grid_write")
        return count
    new = np.ones_like(image, bool)
    new[y:y+h,x:x+w] = False
    free_votes = np.zeros_like(image)
    directions = np.zeros_like(image, np.uint16)
    hits = np.zeros_like(image)
    floor = np.zeros_like(image)
    # Infer the ground height only from returns inside the parent's known free area.
    ground = []
    ground_z = None
    for sensor, world in samples:
        in_grid = np.floor((world[:,:2]-origin)/res).astype(np.int64)
        a, b = in_grid.T
        valid = (a>=0)&(a<width)&(b>=0)&(b<height)
        world, a, b = world[valid], a[valid], b[valid]
        z = world[:,2]
        if ground_z is None:
            old = (~new[b,a]) & (image[b,a] >= 250) & (z < -.1) & (z > -2)
            ground.extend(z[old][:100].tolist())
            if len(ground) >= 90:
                center = float(np.median(ground))
                if np.mean(np.abs(np.asarray(ground)-center) < .04) >= .8:
                    ground_z = center
                elif len(ground) > 500:
                    break
        if ground_z is not None:
            mask = abs(z-ground_z) <= .035
            where = np.unique(b[mask]*width+a[mask])
            floor.flat[where] = np.minimum(250, floor.flat[where]+1)
            # A low object or a change of level must also veto clearing.
            uneven = (abs(z-ground_z) > .065) & (z < -.08)
            hits[b[uneven],a[uneven]] = 1
        obstacles = (z >= -.08) & (z <= .6)
        # A transient return can veto clearing, but cannot create a permanent wall.
        hits[b[obstacles], a[obstacles]] = 1
        delta = world[obstacles,:2]-sensor[:2]
        lengths = np.linalg.norm(delta, axis=1)
        az = np.arctan2(delta[:,1], delta[:,0])
        order = np.argsort(lengths)
        _, keep = np.unique(np.floor(az[order]*360/np.pi), return_index=True)
        nearest = order[keep]
        nearest = nearest[(lengths[nearest] >= .5) & (lengths[nearest] <= 12)]
        if not len(nearest):
            continue
        # Truncate each ray at the first occupied cell or visible endpoint.
        distances = np.arange(0, lengths[nearest].max(), res*.5)
        unit = delta[nearest]/lengths[nearest,None]
        cells = np.floor((sensor[:2]-origin + unit[:,None,:]*distances[None,:,None])/res).astype(int)
        col, row = cells[:,:,0], cells[:,:,1]
        inside = (col>=0)&(row>=0)&(col<width)&(row<height)
        col, row = col.clip(0,width-1), row.clip(0,height-1)
        clear = inside & (image[row,col] > 100) & (hits[row,col] == 0)
        clear = np.logical_and.accumulate(clear,axis=1)
        clear &= (distances >= .5) & (distances < lengths[nearest,None]-2*res)
        index = np.unique((row[clear]*width+col[clear]))
        if not len(index):
            continue
        # One vote per cell per frame, regardless of the number of rays.
        free_votes.flat[index] = np.minimum(250, free_votes.flat[index]+1)
        cy, cx = np.divmod(index,width)
        angle = np.arctan2(sensor[1]-origin[1]-(cy+.5)*res, sensor[0]-origin[0]-(cx+.5)*res)
        directions.flat[index] |= np.left_shift(1, np.floor((angle+np.pi)*8/np.pi).astype(int)%16).astype(np.uint16)
    if ground_z is None:
        return 0
    separated = np.zeros_like(new)
    for k in range(2, 9):
        separated |= (directions & ((directions >> k) | (directions << (16-k)))) != 0
    candidate = new & (image == 205) & separated & (free_votes >= 4)
    candidate &= (cv2.dilate(hits, np.ones((3,3),np.uint8)) == 0)
    candidate &= floor >= 2
    # A traversable component must have a clearance corridor into known free space.
    known = (~new) & (image >= 250)
    mask = (known | candidate).astype(np.uint8)
    radius = int(np.ceil(.6/res))
    core = cv2.distanceTransform(np.pad(mask,1), cv2.DIST_L2, 5)[1:-1,1:-1] > radius
    _, labels = cv2.connectedComponents(core.astype(np.uint8), connectivity=8)
    anchors = np.unique(labels[known & core])
    if not len(anchors):
        return 0
    connected = np.isin(labels,anchors).astype(np.uint8)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(2*radius+1,2*radius+1))
    accepted = candidate & (cv2.dilate(connected,kernel) != 0)
    image[accepted] = 254
    require(cv2.imwrite(str(path),image[::-1]), "free_grid_write")
    return int(accepted.sum())
