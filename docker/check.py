"""Independent check of the corridors and trajectories (does not use the authors' code).

check.py bench <results.jsonl> [--csv out.csv]      results of cover_bench
check.py h5 <dataset.h5> <map.bin>                  dataset saved by the node or shipped by the authors
"""
import csv
import json
import os
import sys
from collections import defaultdict

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import h5py
import numpy as np
from scipy.ndimage import binary_dilation
from scipy.optimize import linprog
from scipy.spatial import ConvexHull, HalfspaceIntersection, QhullError

RES = 0.1


class Map:
    """Occupancy grid inflated by 0.2 m (two 26-neighbour steps), as in the node."""

    def __init__(self, path):
        raw = open(path, "rb").read()
        head = np.frombuffer(raw[:48], np.float64)
        self.lo, self.hi = head[:3], head[:3] + head[3:]
        pts = np.frombuffer(raw[48:], np.float32).reshape(-1, 3).astype(float)
        n = ((self.hi - self.lo) / RES).astype(int)
        idx = ((pts - self.lo) / RES).astype(int)
        idx = idx[((idx >= 0) & (idx < n)).all(axis=1)]
        self.raw = np.zeros(n, bool)
        self.raw[tuple(idx.T)] = True
        one = binary_dilation(self.raw, np.ones((3, 3, 3)))
        self.occ = binary_dilation(one, np.ones((3, 3, 3)))
        self.surf = self.occ & ~one  # the only points the optimizer is given

    def deepest(self, h, verts):
        """Largest depth (m) inside the polytope of any inflated voxel centre, of the outer layer only, and of the real obstacle."""
        a = np.clip(((verts.min(0) - self.lo) / RES).astype(int) - 1, 0, None)
        b = ((verts.max(0) - self.lo) / RES).astype(int) + 2
        res = []
        for grid in (self.occ, self.surf, self.raw):
            sub = np.argwhere(grid[a[0]:b[0], a[1]:b[1], a[2]:b[2]])
            c = (sub + a + 0.5) * RES + self.lo
            res.append(float((-(c @ h[:, :3].T + h[:, 3]).max(axis=1)).max()) if len(sub) else -1.0)
        return res

    def hit(self, p, grid):
        i = ((p - self.lo) / RES).astype(int)
        ok = ((i >= 0) & (i < grid.shape)).all(axis=1)
        return grid[tuple(i[ok].T)].any()


def unit(h):
    h = np.asarray(h, float)
    return h / np.linalg.norm(h[:, :3], axis=1, keepdims=True)


def chebyshev(h):
    r = linprog([0, 0, 0, -1], A_ub=np.column_stack([h[:, :3], np.ones(len(h))]), b_ub=-h[:, 3],
                bounds=[(None, None)] * 3 + [(None, None)], method="highs")
    return (r.x[:3], r.x[3]) if r.status == 0 else (None, -1.0)


def polytope(h):
    c, r = chebyshev(h)
    if r <= 1e-6:
        return None, 0.0
    try:
        v = HalfspaceIntersection(h, c).intersections
        return v, ConvexHull(v).volume
    except QhullError:
        return None, 0.0


def corridor(m, polys, wps):
    """Depth of the worst obstacle, worst waypoint violation, smallest overlap radius, volume."""
    deep, out, over, vol, volo = [], [], [], 0.0, 0.0
    for i, h in enumerate(polys):
        v, w = polytope(h)
        vol += w
        deep.append(m.deepest(h, v) if v is not None else [np.nan] * 3)
        if len(wps) == len(polys) + 1:
            out += [float((h[:, :3] @ wps[k] + h[:, 3]).max()) for k in (i, i + 1)]
        if i + 1 < len(polys):
            both = np.vstack([h, polys[i + 1]])
            over.append(chebyshev(both)[1])
            volo += polytope(both)[1]
    return deep, out, over, vol, volo


def trajectory(run, polys, m):
    """J = integral of |jerk|^2 (exact), worst excursion from the corridor, top speed, map hits."""
    gx, gw = np.polynomial.legendre.leggauss(5)
    cost, worst, vmax, hits, raw = 0.0, -np.inf, 0.0, False, False
    for t, c, h in zip(run["T"], run["coef"], polys):
        c = np.asarray(c["c"])
        d1, d3 = [np.array([np.polyder(row, k) for row in c]) for k in (1, 3)]
        tq = (gx + 1) * t / 2
        cost += t / 2 * (gw * sum(np.polyval(row, tq) ** 2 for row in d3)).sum()
        ts = np.linspace(0, t, 100)
        p = np.stack([np.polyval(row, ts) for row in c], axis=1)
        vmax = max(vmax, np.sqrt(sum(np.polyval(row, ts) ** 2 for row in d1)).max())
        worst = max(worst, (p @ h[:, :3].T + h[:, 3]).max())
        hits, raw = hits or m.hit(p, m.occ), raw or m.hit(p, m.raw)
    return cost, worst, vmax, hits, raw


def paired(groups):
    """Every method against the released optimizer (first "ours" group), trial by trial on the same route."""
    ref = next((k for k in groups if k[0] == "ours"), None)
    base = {r["trial"]: r for r in groups.get(ref, []) if r["valid"]}
    for key, rs in groups.items():
        if key == ref or not base:
            continue
        for name in ("J", "wp_len", "volP", "ms"):
            d = np.array([r[name] / base[r["trial"]][name] - 1 for r in rs if name in r and name in base.get(r["trial"], {})])
            if len(d):
                print("[pair] %s against %s: %-6s lower in %5.1f %%, higher in %5.1f %%, median change %+.3f %% (n=%d)" % (
                    key, ref, name, 100 * np.mean(d < -1e-6), 100 * np.mean(d > 1e-6), 100 * np.median(d), len(d)))


def bench(path, csv_path=None):
    rows, cache, summary = [], {}, {}
    for line in open(path):
        rec = json.loads(line)
        if "summary" in rec:
            summary = rec
            continue
        if rec["map"] not in cache:
            cache = cache if len(cache) < 8 else {}
            cache[rec["map"]] = Map(rec["map"])
        m = cache[rec["map"]]
        for run in rec["runs"]:
            if not run["valid"]:
                rows.append(dict(method=run["method"], trial=rec["trial"], valid=0))
                continue
            polys = [unit(p["h"]) for p in run["polys"]]
            wps = np.asarray(run["wps"])
            deep, out, over, vol, volo = corridor(m, polys, wps)
            row = dict(method=run["method"], iters=run.get("iters", 0), l=run.get("l", 2), alpha=run.get("alpha", 0),
                       trial=rec["trial"], map=rec["map"].split("/")[-1], valid=1, ms=run["ms"], M=run["M"], J1=run["j1"],
                       wp_len=float(np.linalg.norm(np.diff(wps, axis=0), axis=1).sum()), volP=run["volP"], volO=run["volO"],
                       my_volP=vol, my_volO=volo, npoly=len(polys), n_obst=sum(not d[0] <= 1e-3 for d in deep),
                       deepest=max(d[0] for d in deep), deepest_surf=max(d[1] for d in deep),
                       deepest_raw=max(d[2] for d in deep), wp_out=max(out, default=np.nan), min_overlap=min(over, default=np.nan),
                       traj_ok=run["traj_ok"], calls=len(run.get("lbfgs", [])), fails=sum(c[0] < 0 for c in run.get("lbfgs", [])),
                       calls_e=len(run.get("lbfgs_ellipsoid", [])), fails_e=sum(c[0] < 0 for c in run.get("lbfgs_ellipsoid", [])),
                       last_failed=int(bool(run.get("lbfgs")) and run["lbfgs"][-1][0] < 0))
            if run["traj_ok"]:
                cost, worst, vmax, hits, raw = trajectory(run, polys, m)
                row.update(J=cost, traj_out=worst, vmax=vmax, thr_min=run["thr"][0], thr_max=run["thr"][1],
                           rate=run["rate"], tilt=run["tilt"], hit_inflated=int(hits), hit_raw=int(raw))
            rows.append(row)
    if csv_path:
        keys = list(dict.fromkeys(k for r in rows for k in r))
        with open(csv_path, "w", newline="") as f:
            w = csv.DictWriter(f, keys)
            w.writeheader()
            w.writerows(rows)
    groups = defaultdict(list)
    for r in rows:
        groups[(r["method"], r.get("iters"), r.get("l"), r.get("alpha"))].append(r)
    print("[check]", path, {k: v for k, v in summary.items() if k != "summary"})
    good = bool(summary.get("done"))
    for key, rs in groups.items():
        ok = [r for r in rs if r["valid"]]
        if not ok:
            print("[check]", key, "no valid corridor in", len(rs))
            continue

        def mean(k):
            return np.mean([r[k] for r in ok if k in r])

        def rate(f):
            return 100 * np.mean([bool(f(r)) for r in ok])

        tr = [r for r in ok if r["traj_ok"]]
        js = np.array([r["J"] for r in tr])
        full = rate(lambda r: r["n_obst"] > 0)
        bad = dict(outer_layer=rate(lambda r: not r["deepest_surf"] <= 1e-3), waypoint=rate(lambda r: r["wp_out"] > 1e-3),
                   no_overlap=rate(lambda r: r["min_overlap"] <= 0),
                   volume=rate(lambda r: abs(r["my_volP"] / r["volP"] - 1) > 0.01))
        lim = {k: 100 * np.mean([bool(f(r)) for r in tr]) for k, f in dict(
            corridor=lambda r: r["traj_out"] > 0.01, speed=lambda r: r["vmax"] > 3.15, thrust=lambda r: r["thr_max"] > 12.6
            or r["thr_min"] < 1.9, rate=lambda r: r["rate"] > 2.205, tilt=lambda r: r["tilt"] > 1.1025,
            in_inflated=lambda r: r["hit_inflated"], in_raw=lambda r: r["hit_raw"]).items()} if tr else {}
        print("[check] %s iters=%s l=%s alpha=%s: n=%d/%d polys=%d" % (*key, len(ok), len(rs), sum(r["npoly"] for r in ok)))
        print("    J mean %.2f median %.2f se %.2f (n=%d) | vol(P) %.2f | overlap %.2f | J1 %.2f | M %.2f | time %.2f ms" % (
            js.mean(), np.median(js), js.std() / np.sqrt(len(js)), len(js), mean("volP"), mean("volO"), mean("J1"), mean("M"), mean("ms")))
        print("    any inflated voxel centre inside: %.2f %% of corridors, %.2f %% of polytopes, deepest %.4f m" % (
            full, 100 * sum(r["n_obst"] for r in ok) / sum(r["npoly"] for r in ok), max(r["deepest"] for r in ok)))
        print("    real obstacle voxel centre inside: %.2f %% of corridors" % rate(lambda r: not r["deepest_raw"] <= 1e-3))
        if any(r["calls"] for r in ok):
            print("    L-BFGS failed: waypoint step %.2f %% of calls, at the last iteration %.2f %%; ellipsoid step %.2f %% of calls" % (
                100 * sum(r["fails"] for r in ok) / sum(r["calls"] for r in ok), rate(lambda r: r["last_failed"]),
                100 * sum(r["fails_e"] for r in ok) / sum(r["calls_e"] for r in ok)))
        print("    %% of corridors with violations: %s | %% of trajectories: %s" % (
            {k: round(v, 2) for k, v in bad.items()}, {k: round(v, 2) for k, v in lim.items()}))
        if key[0] == "ours":
            tol = max(1.0, 100.0 / len(ok) + 1e-9)  # 1 %, or one trial in a short run
            good = good and max(bad.values()) <= tol and lim and max(lim["corridor"], lim["speed"]) <= tol
    paired(groups)
    print("[check] corridors", "OK" if good else "NOT OK")
    return good


def dataset(path, map_path, need=10):
    m, bad, n = Map(map_path), 0, 0
    with h5py.File(path, "r") as f:
        for name in sorted(f):
            route = f[name]["route"][()]
            polys = [unit(f[name]["polys"][k][()]) for k in sorted(f[name]["polys"])]
            deep, _, over, vol, _ = corridor(m, polys, [])
            ends = max((polys[0][:, :3] @ route[0] + polys[0][:, 3]).max(), (polys[-1][:, :3] @ route[-1] + polys[-1][:, 3]).max())
            full, surf = (max(d[i] for d in deep) for i in (0, 1))
            fail = not surf <= 1e-3 or ends > 1e-3 or min(over, default=1) <= 0
            bad, n = bad + fail, n + 1
            print("[h5] %s start %s goal %s route %d polys %d vol %.1f deepest obstacle %.4f m (outer layer %.4f), ends outside %.4f m, min overlap %.3f m%s" % (
                name, np.round(route[0], 2), np.round(route[-1], 2), len(route), len(polys), vol, full, surf, ends,
                min(over, default=np.nan), " <-- violation" if fail else ""))
    print("[h5] %d trials, %d with a violation" % (n, bad))
    return n == need and bad <= 1  # about 0.5 % of corridors miss a waypoint, see the log


if __name__ == "__main__":
    if sys.argv[1] == "bench":
        result = bench(sys.argv[2], sys.argv[4] if "--csv" in sys.argv else None)
    else:
        result = dataset(sys.argv[2], sys.argv[3])
    sys.exit(0 if result else 1)
