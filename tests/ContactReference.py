from pathlib import Path
import csv
import math
import sys


def rows(file):
    with file.open(encoding="utf-8-sig") as stream:
        yield from csv.DictReader(stream)


def vector(r, key):
    return tuple(float(r[key + "_" + d]) for d in "xyz")


def cross(a, b):
    return tuple(a[i-2]*b[i-1]-a[i-1]*b[i-2] for i in range(3))


def rotate(r, a, sign):
    q = tuple(sign*float(r["q"+d]) for d in "xyz")
    t = cross(q, a)
    return tuple(x+2*(float(r["qw"])*y+z) for x,y,z in zip(a,t,cross(q,t)))


def interval(file):
    leaves = list(rows(file))
    peak = max(leaves,key=lambda r: float(r["stop"]))
    branch = {int(r["leaf"]): r for r in leaves if r["t"] == peak["t"]}
    out = dict(tag=file.parents[1].name, parent=peak["t"], leaves=len(branch),
               site=peak["name"], vn=peak["vn"], effective=peak["meff"])
    for name in ("netWorld","rawWorld","limited","dL"):
        values = [tuple(x*(float(r["dt"]) if name!="dL" else 1)
                        for x in vector(r,name)) for r in branch.values()]
        out[name] = math.hypot(*map(sum,zip(*values)))
        if name in ("limited","dL"):
            world = [rotate(r,x,1) for r,x in zip(branch.values(),values)]
            out[name+"Rotated"] = math.hypot(*map(sum,zip(*world)))
    out["bodyFy"] = vector(peak,"F")[1]
    out["ideal"] = -float(peak["vn"])*float(peak["meff"])
    return out


def check(job):
    # Raw probe includes four rows even in flight. Evaluate the first airborne
    # interval before any contact, with gravity integrated before position.
    fall = [r for r in rows(job/"Rig.log") if r["case"]=="Drop" and float(r["time"])<.02]
    assert fall
    for r in fall:
        h = 1/float(r["hz"])
        t = float(r["time"])+h
        assert float(r["active"])==0
        assert abs(float(r["speed"])-2-9.80665*t)<1e-7
        assert abs(float(r["y"])-(.15-2*t-9.80665*t*(t+h)/2))<1e-7
    for r in rows(job/"RigSummary.csv"):
        assert float(r["P"])<1e-6 and float(r["H"])<1e-6
        assert float(r["balance"])<1e-6 and float(r["grip"])<=1.001
        if r["case"]=="Translate":
            assert abs(float(r["finalSpeed"])-6)<1e-5
    cases = {r["id"]:r for r in rows(job/"RoadSummary.csv")}
    assert cases["11Original"]["continuous"]=="1"
    assert float(cases["6F2_100"]["residual"])>400000
    assert float(cases["11F2_100"]["bottom"])<.1
    print("Independent checks passed, including",len(fall),"free-fall samples")


if __name__ == "__main__":
    root = Path(sys.argv[1])
    for tag in ("BeforeA","BeforeC","BeforeH","BeforeD","FinalJ","FinalS"):
        print(interval(root/tag/"Telemetry/A380_350000_Bounce2Hz60P0_On_Leaves.csv"))
    check(root)
