"""Neutral OBJ chord measurement, metres in simulator body axes."""
from pathlib import Path
import re,csv,sys,numpy as np
assets=[('TrackerA320/a320',.05,.72),('TrackerA380/a380',.05,-.83),('SR22/sr22',0,0)]
def read(path,y,z):
    vertices=[]; groups=[[],[]]; name=''
    for line in path.open(errors='replace'):
        fields=line.split()
        if not fields:continue
        if fields[0]=='v':vertices.append(list(map(float,fields[1:4])))
        elif fields[0] in ('o','g'):name=fields[1].lower()
        elif fields[0]=='f':
            wing=re.match(r'((left|right)wing(?!let)|wing(_[lr]h|[lr])$|.*ailero|flap(_(in|out)_|[lr]$)|slat_)',name)
            tail=re.match(r'((left|right)stabilizer|stabilizer_|stab[il]+[lr]$|elev)',name)
            if not (wing or tail):continue
            ids=[int(f.split('/')[0]) for f in fields[1:]]
            ids=[i-1 if i>0 else len(vertices)+i for i in ids]
            for i in range(1,len(ids)-1):groups[int(bool(tail))].append([ids[0],ids[i],ids[i+1]])
    points=np.asarray(vertices)+[0,y,z]
    return np.ptp(points[:,0]),[points[g] for g in groups]
def cut(tri,x):
    a=tri.reshape(-1,3)
    b=np.roll(tri,1,axis=1).reshape(-1,3)
    use=(a[:,0]<x)!=(b[:,0]<x)
    a,b=a[use],b[use]
    if len(a)<2:return
    pts=a+(b-a)*((x-a[:,0])/(b[:,0]-a[:,0]))[:,None]
    le,te=pts[pts[:,2].argmin()],pts[pts[:,2].argmax()]
    c=te-le
    if c[2]<.03:return
    inc=np.degrees(np.arctan2(-c[1],c[2]))
    thick=np.ptp(pts[:,1]+pts[:,2]*np.tan(np.radians(inc)))
    return [x,*le[1:],*te[1:],*list((le+c*.25)[1:]),np.linalg.norm(c),inc,thick,len(pts)]
def test():
    for sign in (-1,1):
        def p(x,j):
            z=j*(2-x*.1)
            return [x*sign,.1*x-z*.05,z+x*.3]
        t=np.array([[p(0,0),p(4,0),p(4,1)],[p(0,0),p(4,1),p(0,1)]])
        s=cut(t,2*sign)
        assert abs(s[8]-np.degrees(np.arctan(.05)))<1e-6 and abs(s[6]-1.05)<1e-6
    # Rectangular and tapered, symmetric swept wings with signed incidence.
    for sign in (-1,1):
        for tip in (1.,2.):
            for angle in (-4.,0.,4.):
                def node(x,j):
                    dz=j*(2+(tip-2)*x/4)
                    return [sign*x,.2*x-dz*np.tan(np.radians(angle)),.3*x+dz]
                tri=np.array([[node(0,0),node(4,0),node(4,1)],[node(0,0),node(4,1),node(0,1)]])
                s=cut(tri,sign*2)
                assert abs(s[8]-angle)<1e-6
                assert abs(s[1]-.4)<1e-6 and abs(s[6]-(.6+.125*(2+tip)))<1e-6
                tri[tri[:,:,0]!=0,1]+=tri[tri[:,:,0]!=0,2]*.02
                assert cut(tri,sign*3)[8]<cut(tri,sign)[8]
if __name__=='__main__':
    test()
    if len(sys.argv)==1:sys.exit()
    with open(sys.argv[2],'x',newline='') as f:
        out=csv.writer(f)
        out.writerow('model lod span group eta x yLE zLE yTE zTE y25 z25 chord incidence thickness hits scatter'.split())
        for m,(base,y,z) in enumerate(assets):
            for lod in range(6):
                path=Path(sys.argv[1])/(base+('_'+str(lod) if lod else '')+'.obj')
                if not path.exists():continue
                span,groups=read(path,y,z)
                for i,t in enumerate(groups):
                    if not len(t):continue
                    for sign in (-1,1):
                        tip=(sign*t[:,:,0]).max()
                        for frac in [.01,.05,*np.arange(.1,1,.1),.95,.99]:
                            x=sign*tip*frac
                            s=cut(t,x)
                            if s:
                                near=[p[8] for dx in [-.005,0,.005] if (p:=cut(t,x+tip*dx))]
                                out.writerow([m,lod,span,2*i+int(sign>0),frac,*s,np.ptp(near)])
