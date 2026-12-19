"""Original simulator textures; positions in metres in GibraltarLayout frame."""
from pathlib import Path
from PIL import Image, ImageDraw
output = Path(__file__).parent / "Textures"
output.mkdir(exist_ok=True)
W,H=256,8192
im=Image.new("RGB",(W,H),(67,68,68))
d=ImageDraw.Draw(im)
def xy(x,s):
    return (round((x+22.5)/45*(W-1)),round((1-s/1798)*(H-1)))
def line(points,width=0.65,colour=(211,211,202)):
    d.line([xy(*p) for p in points], fill=colour,width=max(1,round(width*W/45)))
def rect(x0,s0,x1,s1,col):
    a,b=xy(x0,s0),xy(x1,s1)
    d.rectangle((min(a[0],b[0]),min(a[1],b[1]),max(a[0],b[0]),max(a[1],b[1])),fill=col)
white=(218,218,209)
# Restrained pavement seams, rubber deposits, edge markings.
for x in (-15,-7.5,7.5,15):
    line([(x,0),(x,1798)],.12,(64,65,65))
for s in range(20,1798,60):
    line([(-22.5,s),(22.5,s)],.12,(65,66,66))
for x in (-4,4):
    for t,direction in ((133,1),(1661,-1)):
        rect(x-1.1,t+direction*90,x+1.1,t+direction*340,(60,61,61))
for x in (-21.4,21.4):
    line([(x,0),(x,1798)],.8,white)
for s in range(238,1570,60):
    rect(-.45,s,.45,s+30,white)
digits={
 "0":[(0,0),(0,12),(5,12),(5,0),(0,0)],
 "9":[(5,0),(5,12),(0,12),(0,6),(5,6)],
 "2":[(0,12),(5,12),(5,6),(0,6),(0,0),(5,0)],
 "7":[(0,12),(5,12),(1,0)]
}
for t,direction,label in ((133,1,"27"),(1661,-1,"09")):
    def p(x,z): return (direction*x,t+direction*z)
    def bar(x0,z0,x1,z1): rect(*p(x0,z0),*p(x1,z1),white)
    # threshold, runway designator, aiming point blocks and displaced arrows
    bar(-21,-.7,21,.7)
    for x in (-18,-14.7,-11.4,-8.1,-4.8,4.8,8.1,11.4,14.7,18):
        bar(x-1,7,x+1,35)
    for i,char in enumerate(label):
        line([p(x-6+i*7,z+49) for x,z in digits[char]],1.1,white)
    for x in (-9,9):
        bar(x-2.2,286,x+2.2,326)
    for z in (-104,-68,-32):
        line([p(0,z-10),p(0,z+10)],.7,white)
        line([p(-2.2,z+4),p(0,z+10),p(2.2,z+4)],.7,white)
im.save(output/"gibraltar_09_27.png",optimize=True)
apron=Image.new("RGB",(128,128),(104,105,104))
ad=ImageDraw.Draw(apron)
for v in (0,64,127):
    ad.line([(v,0),(v,127)],fill=(91,92,91))
    ad.line([(0,v),(127,v)],fill=(91,92,91))
apron.save(output/"gibraltar_apron.png",optimize=True)
for f in output.glob("*.png"):
    with Image.open(f) as image: image.verify()
