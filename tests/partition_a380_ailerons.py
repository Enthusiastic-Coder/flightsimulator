"""Partition the existing A380 OBJ aileron triangles at two unequal span stations."""
import argparse
from collections import defaultdict
import csv
import math
from pathlib import Path
import subprocess

STATIONS = (26.554, 35.913)
CUTS = tuple(STATIONS[0]+(STATIONS[1]-STATIONS[0])*fraction for fraction in (2/9, 5/9))
SEGMENTS = ("inboard", "middle", "outboard")


def area(a,b,c):
    left = [b[i]-a[i] for i in range(3)]
    right = [c[i]-a[i] for i in range(3)]
    return math.hypot(*(left[i]*right[j]-left[j]*right[i] for i,j in ((1,2),(2,0),(0,1))))/2


def partition(source):
    values = [None]+[[()] for _ in range(3)]
    original, appended, faces = [], [], defaultdict(list)
    group, material, smoothing = "", "", "off"
    original_area=0.
    original_faces=0
    attribute_keys = ("v", "vt", "vn")

    for line in source.splitlines():
        tokens=line.split()
        if not tokens:
            original.append(line)
            continue
        command,args=tokens[0],tokens[1:]
        if command in attribute_keys:
            values[attribute_keys.index(command)+1].append(tuple(map(float,args)))
        if command in ("o","g"):
            group=args[0]
        if command=="usemtl":
            material=args[0]
        if command=="s":
            smoothing=args[0]
        if command=="f" and group in ("aileron_lh","aileron_rh"):
            corners=tuple(tuple(int(x) if x else 0 for x in corner.split("/")) for corner in args)
            if len(corners)!=3 or any(len(c)!=3 or c[0]<=0 or min(c)<0 for c in corners):
                raise ValueError("Expected positive existing aileron triangle indices")
            original_area+=area(*(values[1][c[0]] for c in corners))
            original_faces+=1
            faces[group].append((corners,material,smoothing))
        else:
            original.append(line)

    cache={}
    new_faces=defaultdict(list)
    def x_at(corner):
        return abs(values[1][corner[0]][0])
    def split(a,b,station):
        if math.isclose(x_at(a),station,abs_tol=1e-12):
            return a
        if math.isclose(x_at(b),station,abs_tol=1e-12):
            return b
        a,b=sorted((a,b))
        key=(a,b,station)
        if key not in cache:
            t=(station-x_at(a))/(x_at(b)-x_at(a))
            result=[]
            for channel,(left,right) in enumerate(zip(a,b),1):
                if not left or not right:
                    if left!=right:
                        raise ValueError("Incomplete aileron UV or normal pairing")
                    result.append(0)
                    continue
                entry=tuple(x+(y-x)*t for x,y in zip(values[channel][left],values[channel][right]))
                result.append(len(values[channel]))
                values[channel].append(entry)
                appended.append(attribute_keys[channel-1]+" "+" ".join(f"{x:.12g}" for x in entry))
            cache[key]=tuple(result)
        return cache[key]
    def clip(polygon,station,retain):
        next_polygon=[]
        for a,b in zip(polygon,polygon[1:]+polygon[:1]):
            if retain(x_at(a),station):
                next_polygon.append(a)
            if retain(x_at(a),station)!=retain(x_at(b),station):
                next_polygon.append(split(a,b,station))
        return next_polygon
    for group,records in faces.items():
        for corners,material,smoothing in records:
            for i,segment in enumerate(SEGMENTS):
                polygon=list(corners)
                if i:
                    polygon=clip(polygon,CUTS[i-1],lambda x,c:x>=c)
                if i<2:
                    polygon=clip(polygon,CUTS[i],lambda x,c:x<=c)
                for j in range(1,len(polygon)-1):
                    triangle=(polygon[0],polygon[j],polygon[j+1])
                    result_area=area(*(values[1][c[0]] for c in triangle))
                    if result_area>1.e-11:
                        new_faces[(group+"_"+segment,material,smoothing)].append((triangle,result_area))
    output=original+appended
    audit=[]
    for (group,material,smoothing),records in sorted(new_faces.items()):
        output.extend(["o "+group,"g "+group,"usemtl "+material,"s "+smoothing])
        for triangle,_ in records:
            output.append("f "+" ".join("/".join(str(a) if a else "" for a in c) for c in triangle))
        geometry=[values[1][corner[0]] for tri,_ in records for corner in tri]
        audit.append((group,len(records),sum(t[1] for t in records),min(map(lambda p:abs(p[0]),geometry)),
                      max(map(lambda p:abs(p[0]),geometry)),material))
    if len({row[0] for row in audit})!=6 or not math.isclose(sum(row[2] for row in audit),original_area,rel_tol=1.e-10):
        raise ValueError("Expected six surfaces and conserved total skin triangle area")
    return "\n".join(output)+"\n",audit,original_area,original_faces,len(appended)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    parser.add_argument("--reference",default="a52049c")
    parser.add_argument("--write",action="store_true")
    args=parser.parse_args()
    args.directory.mkdir(parents=True,exist_ok=True)
    with (args.directory/"VisualGeometryLOD.csv").open("w",newline="",encoding="utf-8") as detail, \
         (args.directory/"ExteriorMeshBeforeAfter.csv").open("w",newline="",encoding="utf-8") as totals:
        rows,counts=csv.writer(detail),csv.writer(totals)
        rows.writerow(("LOD","group","triangles","physical_skin_m2","span_min_m","span_max_m","material"))
        counts.writerow(("LOD","old_aileron_triangles","new_aileron_triangles","old_skin_m2","new_skin_m2","added_attributes"))
        for lod in range(6):
            filename=Path("Models/TrackerA380")/("a380.obj" if lod==0 else f"a380_{lod}.obj")
            source=subprocess.check_output(["git","show",f"{args.reference}:{filename.as_posix()}"]).decode("utf-8")
            output,audit,old_area,old_faces,added=partition(source)
            rows.writerows((lod,*row) for row in audit)
            counts.writerow((lod,old_faces,sum(row[1] for row in audit),old_area,sum(row[2] for row in audit),added))
            if args.write:
                filename.write_bytes(output.encode("utf-8"))
            elif filename.read_bytes()!=output.encode("utf-8"):
                raise RuntimeError(f"Generated mesh differs from {filename}")


if __name__=="__main__":
    main()
