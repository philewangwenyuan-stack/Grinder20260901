"""Offline numerical reference for differential tests."""
import numpy as np
name = "python"


def world(points, pose):
    return points @ pose[:, :3].T + pose[:, 3]


def merge(parts):
    points = np.concatenate(parts)
    _, indices = np.unique(np.floor(points/.08), axis=0, return_index=True)
    return points[np.sort(indices)]
