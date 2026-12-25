"""Trajectory errors and reading of the map files."""
import os

import numpy as np

PCD_KIND = {("F", 4): "<f4", ("F", 8): "<f8", ("U", 1): "u1", ("U", 2): "<u2", ("U", 4): "<u4",
            ("I", 1): "i1", ("I", 2): "<i2", ("I", 4): "<i4"}


def align(source, target):
    """Rigid transform (no scale) of source onto target."""
    ms, mt = source.mean(0), target.mean(0)
    u, _, vt = np.linalg.svd((target - mt).T @ (source - ms))
    flip = np.diag([1, 1, np.sign(np.linalg.det(u @ vt))])
    rotation = u @ flip @ vt
    return rotation, mt - rotation @ ms


def ate(estimate, truth):
    rotation, shift = align(estimate[:, :3, 3], truth[:, :3, 3])
    moved = estimate[:, :3, 3] @ rotation.T + shift
    return float(np.sqrt(np.mean(np.sum((moved - truth[:, :3, 3]) ** 2, axis=1))))


def kitti_error(estimate, truth):
    """KITTI odometry metric: mean relative error over segments of 100..800 m, every 10th scan; [%], [deg/100 m]."""
    travelled = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(truth[:, :3, 3], axis=0), axis=1))])
    trans, rot = [], []
    for first in range(0, len(truth), 10):
        for length in range(100, 900, 100):
            last = int(np.searchsorted(travelled, travelled[first] + length, side="right"))
            if last >= len(truth):
                break
            want = np.linalg.inv(truth[first]) @ truth[last]
            got = np.linalg.inv(estimate[first]) @ estimate[last]
            error = np.linalg.inv(got) @ want
            trans.append(np.linalg.norm(error[:3, 3]) / length)
            angle = np.arccos(np.clip((np.trace(error[:3, :3]) - 1) / 2, -1, 1))
            rot.append(np.degrees(angle) / length)
    if not trans:
        return float("nan"), float("nan")
    return 100 * float(np.mean(trans)), 100 * float(np.mean(rot))


def read_pcd(path):
    """xyz (float32) of a binary PCD file."""
    with open(path, "rb") as stream:
        raw = stream.read()
    end = raw.index(b"DATA binary\n") + len(b"DATA binary\n")
    header = dict(line.split(" ", 1) for line in raw[:end].decode("ascii").splitlines() if " " in line)
    offsets, formats, names, position = [], [], [], 0
    fields = zip(header["FIELDS"].split(), header["SIZE"].split(), header["TYPE"].split(), header["COUNT"].split())
    for name, size, kind, count in fields:
        if name in ("x", "y", "z"):
            names.append(name)
            formats.append(PCD_KIND[(kind, int(size))])
            offsets.append(position)
        position += int(size) * int(count)
    layout = np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": position})
    points = np.frombuffer(raw, layout, count=int(header["POINTS"]), offset=end)
    return np.stack([points["x"], points["y"], points["z"]], axis=1)


def map_files(folder):
    chunks = os.path.join(folder, "dense_chunks")
    return {entry.name: entry.path for entry in os.scandir(chunks) if entry.name.endswith(".pcd")}


def map_summary(folder):
    files = map_files(folder)
    size = sum(os.path.getsize(path) for path in files.values())
    points = 0
    for path in files.values():
        with open(path, "rb") as stream:
            head = stream.read(1500)
        points += int(head.split(b"POINTS ", 1)[1].split(b"\n", 1)[0])
    return {"chunks": len(files), "points": points, "bytes": size}


def compare_maps(first, second):
    a, b = map_files(first), map_files(second)
    common = a.keys() & b.keys()
    different = 0
    for name in common:
        x, y = read_pcd(a[name]), read_pcd(b[name])
        if x.shape != y.shape or not np.array_equal(x[np.lexsort(x.T)], y[np.lexsort(y.T)]):
            different += 1
    return {"only_first": len(a.keys() - common), "only_second": len(b.keys() - common),
            "common": len(common), "different": different}
