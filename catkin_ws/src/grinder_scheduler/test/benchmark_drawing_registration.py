"""Offline S3 parity and median times. Run from the repository root with scheduler on PYTHONPATH."""
import math
from statistics import median
from time import perf_counter

import numpy as np

from grinder_scheduler.drawing_obstacles import _crossing, _intersects, foundation_mask


def exhaustive(points):
    n = len(points)
    for i in range(n):
        for j in range(i+1,n):
            if j == i+1 or i == 0 and j == n-1:
                continue
            if _intersects(points[i],points[(i+1)%n],points[j],points[(j+1)%n]):
                return True
    return False


def compare(label, count, old, new):
    np.testing.assert_array_equal(old(), new())
    def measure(fn):
        samples = []
        for _ in range(count):
            start = perf_counter()
            fn()
            samples.append((perf_counter()-start)*1000)
        return median(samples)
    print("%s: %.3f -> %.3f ms" % (label,measure(old),measure(new)))


if __name__ == "__main__":
    for n in (128,512,1024,2048):
        points = [(math.cos(i*math.tau/n),math.sin(i*math.tau/n)) for i in range(n)]
        compare("circle %d" % n,7 if n<=512 else 3,lambda:exhaustive(points),lambda:_crossing(points))
    info = dict(resolution=.05,origin_x=-1.,origin_y=-1.)
    regions = [dict(inflation_m=(i%2+1)*.1,points=[dict(x=i+x,y=y)
               for x,y in [(0,0),(.6,0),(.6,.6),(0,.6)]]) for i in range(20)]
    def individual():
        mask = np.zeros((512,512),np.uint8)
        for r in regions:
            np.maximum(mask,foundation_mask(mask.shape,info,[r]),out=mask)
        return mask
    compare("512x512 masks 20 -> 2",7,individual,lambda:foundation_mask((512,512),info,regions))
