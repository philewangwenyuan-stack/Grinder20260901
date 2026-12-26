"""Offline solver-only comparison. Run with one BLAS thread for repeatability."""
import time
import numpy as np

from expansion_reference.expansion_replay import solve


def dense(anchors, edges):
    ids = [i for i, value in enumerate(anchors) if value is not None]
    identity = np.eye(len(anchors))
    matrix = np.vstack((3 * identity[ids], np.diff(identity, axis=0)))
    rhs = np.vstack((3 * np.asarray([anchors[i] for i in ids]), edges))
    return np.linalg.lstsq(matrix, rhs, rcond=None)[0]


def measure(fn, anchors, edges):
    durations = []
    for _ in range(5):
        start = time.perf_counter()
        result = fn(anchors, edges)
        durations.append(1000 * (time.perf_counter() - start))
    return result, np.median(durations)


if __name__ == "__main__":
    rng = np.random.RandomState(41)
    for count in (64, 256, 512):
        anchors = [rng.randn(3)*.02 if i%4==0 or i==count-1 else None for i in range(count)]
        edges = rng.randn(count-1, 3)*.01
        old, baseline = measure(dense, anchors, edges)
        new, current = measure(solve, anchors, edges)
        np.testing.assert_allclose(old, new, rtol=1e-10, atol=1e-12)
        print("frames=%d dense_ms=%.3f band_ms=%.3f max_error=%.3g" %
              (count, baseline, current, np.max(np.abs(old-new))))
