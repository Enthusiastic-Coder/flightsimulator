"""Package the Wind Tunnel evidence and verify its contents."""

import argparse
import hashlib, json, zipfile
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("directory", type=Path, help="Wind Tunnel validation results directory")
d = parser.parse_args().directory.resolve(strict=True)

def digest(stream):
    return hashlib.file_digest(stream,"sha256").hexdigest()
def meta(p):
    with p.open("rb") as f: sha=digest(f)
    return {"path":p.relative_to(d).as_posix(),"bytes":p.stat().st_size,"sha256":sha}
top={x for x in d.iterdir() if x.is_file() and x.suffix in {".csv",".txt",".md",".log"}
     and not x.name.startswith(("Initial_", "LastposBefore","BuildAttempt","Runtime.stderr","CoreBuild"))}
full=set(top)
for key in ("Before","After","Numerical","Repeat","Runtime","FinalUI"):
    if (d/key).exists():
        full.update(x for x in (d/key).rglob("*") if x.is_file() and x.suffix in {".csv",".bin",".json",".png",".mp4",".txt",".log"})
for key in ("ExtendedStock","ExtendedFinal"):
    for x in (d/key).glob("*/*.csv"):
        if x.is_file(): full.add(x)
full={x for x in full if x.name!="ArchiveVerification.json"}
review=set(top)
review.update(x for x in full if x.parent.name in {"Runtime","FinalUI"} and (
    x.suffix==".csv" or x.suffix==".png" and ("_Offscreen_" not in x.name or x.name.endswith("_04.png"))))
review.update(x for x in full if x.parent==d/"After" and x.name.startswith(
    ("A320_BASE_A_ModerateTurbulence","A380_BASE_A_ModerateTurbulence","SR22_BASE_A_ModerateTurbulence",
     "CalmAirRegression","WindResponseComparison","GroundWind")))
review.update(x for x in full if x.suffix==".csv" and x.parent==d/"Numerical")
manifest=d/"ArchiveManifest.json"
review_manifest=d/"ReviewArchiveManifest.json"
def pack(paths, mf, target, omitted):
    ordered=sorted((meta(p) for p in paths),key=lambda x:x["path"])
    package={"package":target.name,"data_count":len(ordered),"archive_entries":len(ordered)+1,
             "uncompressed_data_bytes":sum(x["bytes"] for x in ordered),"files":ordered,
             "omitted_from_review":sorted(x.relative_to(d).as_posix() for x in omitted)}
    mf.write_text(json.dumps(package,indent=2)+"\n",encoding="utf-8")
    with zipfile.ZipFile(target,"w",compression=zipfile.ZIP_DEFLATED,compresslevel=5) as z:
        for f in ordered: z.write(d/f["path"],f["path"])
        z.write(mf,mf.name)
    with zipfile.ZipFile(target) as z:
        crc=z.testzip()
        assert crc is None,crc
        packed=json.loads(z.read(mf.name))
        assert packed==package
        assert set(z.namelist())=={f["path"] for f in ordered}|{mf.name}
        assert len(z.infolist())==package["archive_entries"]
        for f in packed["files"]:
            assert z.getinfo(f["path"]).file_size==f["bytes"],f["path"]
            with z.open(f["path"]) as stream: assert digest(stream)==f["sha256"],f["path"]
    return {"path":str(target),"bytes":target.stat().st_size,"entries":package["archive_entries"],
            "CRC":"pass","SHA256":"pass","full_readback":"pass","manifest_file_count":"pass"}
summary=[pack(full,manifest,d.with_suffix(".zip"),set()),
         pack(review,review_manifest,d.parent/(d.name+"_Review.zip"),full-review)]
(d/"ArchiveVerification.json").write_text(json.dumps(summary,indent=2)+"\n")
print(json.dumps(summary,indent=2))
