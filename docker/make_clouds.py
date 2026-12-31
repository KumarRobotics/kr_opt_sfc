"""Turn the maze images and point clouds bundled with kr_param_map into flat files for cover_bench.

File: 6 float64 (origin, size), then float32 xyz. Maze pixels follow read_img() of read_grid_map.cpp.
"""
import glob
import os
import sys

import numpy as np
import rosbag
from PIL import Image


def write(path, origin, size, pts):
    with open(path, "wb") as f:
        f.write(np.asarray([*origin, *size], dtype=np.float64).tobytes())
        f.write(np.asarray(pts, dtype=np.float32).tobytes())


def maze(path):
    img = np.asarray(Image.open(path).convert("RGB"), dtype=float).mean(axis=2)
    j, i = np.nonzero((255 - img) / 255 > 0.6)
    ny, nz = img.shape[0], 50
    xy = np.stack([(i + 0.5) * 0.1 - 5.0, (ny - j - 1 + 0.5) * 0.1 - 10.0], axis=1)
    z = (np.arange(nz) + 0.5) * 0.1
    return np.column_stack([np.repeat(xy, nz, axis=0), np.tile(z, len(xy))])


def bag_points(path):
    with rosbag.Bag(path) as bag:
        for _, msg, _ in bag.read_messages():
            if msg._type == "sensor_msgs/PointCloud":
                return np.array([[p.x, p.y, p.z] for p in msg.points])
            if msg._type == "sensor_msgs/PointCloud2":
                off = {f.name: f.offset for f in msg.fields}
                raw = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)
                return np.column_stack([raw[:, off[a]:off[a] + 4].copy().view(np.float32) for a in "xyz"])
    raise ValueError("no point cloud in " + path)


def pcd_points(path):
    raw = open(path, "rb").read()
    end = raw.index(b"\n", raw.index(b"\nDATA")+1) + 1
    head = dict(ln.split(None, 1) for ln in raw[:end].decode().splitlines() if " " in ln and ln[0] != "#")
    names, sizes = head["FIELDS"].split(), [int(s) for s in head["SIZE"].split()]
    n = int(head["POINTS"])
    if head["DATA"].strip() == "ascii":
        cols = np.array([ln.split() for ln in raw[end:].decode().splitlines()], dtype=float)
        return cols[:, [names.index(a) for a in "xyz"]]
    if head["DATA"].strip() != "binary":
        raise ValueError("compressed pcd not supported: " + path)
    step = sum(sizes)
    rows = np.frombuffer(raw[end:end + n * step], np.uint8).reshape(n, step)
    return np.column_stack([rows[:, sum(sizes[:names.index(a)]):][:, :4].copy().view(np.float32) for a in "xyz"])


def main(data, out):
    os.makedirs(out, exist_ok=True)
    for f in sorted(glob.glob(data + "/img/maze/*.png")):
        write(os.path.join(out, os.path.basename(f)[:-4] + ".bin"), (-5, -10, 0), (20, 10, 5), maze(f))
    for f in sorted(glob.glob(data + "/pc*/**/*.bag", recursive=True) + glob.glob(data + "/pcd/*.pcd")):
        try:
            pts = bag_points(f) if f.endswith("bag") else pcd_points(f)
        except (ValueError, KeyError) as err:
            print("[clouds] skipped", f, err)
            continue
        pts = pts[np.isfinite(pts).all(axis=1)]
        lo = np.floor(pts.min(axis=0) * 10) / 10
        size = np.ceil((pts.max(axis=0) - lo) * 10 + 1e-6) / 10
        write(os.path.join(out, "real_" + os.path.basename(f)[:-4] + ".bin"), lo, size, pts)
        print("[clouds]", os.path.basename(f), len(pts), "points, origin", lo, "size", size)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
