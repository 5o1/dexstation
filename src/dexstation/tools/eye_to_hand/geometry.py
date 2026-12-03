"""Transform and reprojection conventions shared by the planner and estimator."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ARMS = ("left", "right")
# IPPE_SQUARE and ArUco use top left, top right, bottom right, bottom left.
def corners(size_m):
    return (size_m / 2) * np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]])


def read_json(path):
    return json.loads(Path(path).read_text())


def rows(path):
    with Path(path).open() as file:
        for line in file:
            yield json.loads(line)


def write_json(path, value):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def transform(vector):
    result = np.eye(4)
    result[:3, 3] = vector[:3]
    result[:3, :3] = Rotation.from_rotvec(vector[3:]).as_matrix()
    return result


def vector(matrix):
    return np.r_[matrix[:3, 3], Rotation.from_matrix(matrix[:3, :3]).as_rotvec()]


def apply(matrix, points):
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def intrinsics(meta):
    if meta.get("distortion_model", "plumb_bob") != "plumb_bob":
        raise ValueError("Expected plumb_bob intrinsics")
    d = np.asarray(meta["D"], dtype=float)
    if d.size not in (0, 4, 5):
        raise ValueError("Expected up to five Brown–Conrady coefficients")
    return dict(K=np.reshape(meta["K"], (3, 3)).tolist(),
                D=np.pad(d, (0, 5-d.size)).tolist(),
                width=meta["width"], height=meta["height"])


def project(points, intr):
    x, y = (points[..., :2] / points[..., 2:]).T
    k1, k2, p1, p2, k3 = intr["D"]
    r2 = x*x + y*y
    radial = 1 + r2 * (k1 + r2 * (k2 + r2*k3))
    distorted = np.column_stack((x*radial + 2*p1*x*y + p2*(r2+2*x*x),
                                 y*radial + p1*(r2+2*y*y) + 2*p2*x*y))
    K = np.asarray(intr["K"])
    return distorted @ K[:2, :2].T + K[:2, 2]
