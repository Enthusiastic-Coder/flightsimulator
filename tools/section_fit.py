"""Second neutral section estimator. Usage: python tools/section_fit.py Models outDir."""
from pathlib import Path
import csv
import re
import sys
import numpy as np
from measure_sections import assets


def read_obj(path, y, z):
    nodes, bins = [], [[] for _ in range(5)]
    key = ''
    for line in path.open(errors='replace'):
        t = line.split()
        if not t:
            continue
        if t[0] == 'v':
            nodes.append(list(map(float, t[1:4])))
        elif t[0] in ('g', 'o'):
            key = t[1].lower()
        elif t[0] == 'f':
            groups = ('fuselage', '(left|right)wing($|_)|wing(_[lr]h|[lr])$',
                      '.*ailero|flap(_(in|out)_|[lr]$)|slat_|leflap_',
                      '(left|right)stabilizer(?!_elev)|stabilizer_|stab[il]+[lr]$',
                      '.*elev')
            for j, pattern in enumerate(groups):
                if re.match(pattern, key):
                    ids = [int(e.split('/')[0]) for e in t[1:]]
                    ids = [i-1 if i > 0 else len(nodes)+i for i in ids]
                    bins[j].extend([ids[0], a, b] for a, b in zip(ids[1:], ids[2:]))
                    break
    v = np.array(nodes)+[0, y, z]
    return [v[np.asarray(g, dtype=int).reshape(-1, 3)] for g in bins]


def slice_at(t, x, axis):
    # Intersect edges then interpolate the two traces of each triangle.
    d = t[:, :, axis]
    t = t[(d.min(1) <= x) & (d.max(1) > x)]
    if not len(t):
        return np.empty((0, 2, 3))
    a, b = t[:, [0, 1, 2]], t[:, [1, 2, 0]]
    mask = (a[:, :, axis] > x) != (b[:, :, axis] > x)
    a, b = a[mask], b[mask]
    return (a+(b-a)*((x-a[:, axis])/(b-a)[:, axis])[:, None]).reshape(-1, 2, 3)


def fit(t, x):
    seg = slice_at(t, x, 0)
    if not len(seg):
        return
    lo, hi = seg[:, :, 2].min(), seg[:, :, 2].max()
    if hi-lo < .05:
        return
    coords = []
    for u in np.linspace(.005, .995, 101):
        z = lo+u*(hi-lo)
        a, b = seg[:, 0], seg[:, 1]
        keep = (a[:, 2] > z) != (b[:, 2] > z)
        if not keep.any():
            continue
        a, b = a[keep], b[keep]
        y = a[:, 1]+(b-a)[:, 1]*(z-a[:, 2])/(b-a)[:, 2]
        coords.append([u, z, y.min(), y.max()])
    if len(coords) < 40:
        return
    u, z, low, high = np.array(coords).T
    mid = (low+high)/2
    centre = (u > .12) & (u < .88)
    slope = np.polyfit(z[centre], mid[centre], 1)[0]
    # Robust end bands avoid identifying a single vertex as the nose.
    i, j = u < .08, u > .92
    if not i.any() or not j.any():
        return
    ends = (np.median(mid[j])-np.median(mid[i]))/(np.median(z[j])-np.median(z[i]))
    return [lo, hi, np.degrees(-np.arctan(slope)), np.degrees(-np.arctan(ends)),
            max(high-low), len(coords), int(sum(high==low))], coords


if __name__ == '__main__':
    src, dst = map(Path, sys.argv[1:])
    with (dst/'Fit.csv').open('x', newline='') as f, (dst/'Contours.csv').open('x', newline='') as c:
        out, trace = csv.writer(f), csv.writer(c)
        out.writerow('model tail devices x datum z0 z1 centre bands thickness samples singleTrace'.split())
        trace.writerow('model tail devices x u z lower upper'.split())
        for m, (name, y, z) in enumerate(assets):
            fus, *parts = read_obj(src/(name+'.obj'), y, z)
            zs = np.linspace(*np.quantile(np.array([fus[:, :, 2].min(), fus[:, :, 2].max()]), [.32, .58]), 21)
            centres = []
            for station in zs:
                section = slice_at(fus, station, 2)[:, :, 1]
                centres.append((section.min()+section.max())/2)
            datum = np.degrees(-np.arctan(np.polyfit(zs, centres, 1)[0]))
            for tail in range(2):
                fixed, devices = parts[tail*2:tail*2+2]
                for full in (0, 1):
                    tri = np.concatenate((fixed, devices)) if full else fixed
                    for x in np.linspace(-.95, .95, 39)*abs(fixed[:, :, 0]).max():
                        result = fit(tri, x)
                        if result:
                            out.writerow([m, tail, full, x, datum, *result[0]])
                            trace.writerows([m, tail, full, x, *r] for r in result[1])
