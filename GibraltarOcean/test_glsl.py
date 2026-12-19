"""Linux Mesa/EGL headless shader compile/link smoke test (no Qt required)."""
import os
import ctypes as c
from pathlib import Path
os.environ.setdefault("EGL_PLATFORM","surfaceless")
egl=c.CDLL("libEGL.so.1")
gl=c.CDLL("libGL.so.1")
P=c.c_void_p; I=c.c_int; U=c.c_uint; F=c.c_float
def bind(lib,name,ret,*args):
    f=getattr(lib,name); f.restype=ret; f.argtypes=args; return f
def e(name,ret,*args): return bind(egl,name,ret,*args)
def g(name,ret,*args): return bind(gl,name,ret,*args)
display=e("eglGetDisplay",P,P)(None)
assert display and e("eglInitialize",U,P,P,P)(display,None,None)
assert e("eglBindAPI",U,U)(0x30A2)
attrs=(I*13)(0x3024,8,0x3023,8,0x3022,8,0x3021,8,0x3033,1,0x3040,8,0x3038)
cfg=P(); count=I()
assert e("eglChooseConfig",U,P,P,P,I,P)(display,attrs,c.byref(cfg),1,c.byref(count)) and count.value
pa=(I*5)(0x3057,64,0x3056,64,0x3038)
surface=e("eglCreatePbufferSurface",P,P,P,P)(display,cfg,pa)
ca=(I*1)(0x3038)
ctx=e("eglCreateContext",P,P,P,P,P)(display,cfg,None,ca)
assert ctx and surface and e("eglMakeCurrent",U,P,P,P,P)(display,surface,surface,ctx)
print("GL:",g("glGetString",c.c_char_p,U)(0x1F02).decode())
def compile_shader(kind,file):
    sid=g("glCreateShader",U,U)(kind)
    source=c.c_char_p(file.read_bytes())
    g("glShaderSource",None,U,I,P,P)(sid,1,c.byref(source),None)
    g("glCompileShader",None,U)(sid)
    status=I()
    g("glGetShaderiv",None,U,U,P)(sid,0x8B81,c.byref(status))
    log=c.create_string_buffer(8192)
    g("glGetShaderInfoLog",None,U,I,P,P)(sid,len(log),None,log)
    if log.value: print(file.name,log.value.decode())
    assert status.value, file.name
    return sid
root=Path(__file__).parent/"shaders"
vs=compile_shader(0x8B31,root/"gibraltarOcean.vert")
fs=compile_shader(0x8B30,root/"gibraltarOcean.frag")
program=g("glCreateProgram",U)()
for sid in (vs,fs): g("glAttachShader",None,U,U)(program,sid)
g("glLinkProgram",None,U)(program)
status=I()
g("glGetProgramiv",None,U,U,P)(program,0x8B82,c.byref(status))
log=c.create_string_buffer(8192)
g("glGetProgramInfoLog",None,U,I,P,P)(program,len(log),None,log)
if log.value: print(log.value.decode())
assert status.value
print("GLSL 1.20 compiled and linked.")
g("glUseProgram",None,U)(program)
def loc(n): return g("glGetUniformLocation",I,U,c.c_char_p)(program,n.encode())
def uniform(n,*v):
    l=loc(n)
    if l>=0: g("glUniform%df"%len(v),None,I,*([F]*len(v)))(l,*v)
def matrix(n,dim,values):
    g("glUniformMatrix%dfv"%dim,None,I,I,c.c_ubyte,P)(loc(n),1,0,(F*len(values))(*values))
identity=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]
matrix("modelViewProjectionMatrix",4,identity)
mv=identity[:]; mv[14]=-10
matrix("modelViewMatrix",4,mv)
matrix("normalMatrix",3,[1,0,0,0,0,1,0,-1,0])
for n in ("lightModelViewProjectionMatrix1","lightModelViewProjectionMatrix2","lightModelViewProjectionMatrix3"):
    matrix(n,4,identity)
verts=(F*12)(-1,-1,0,1,-1,0,-1,1,0,1,1,0)
uv=(F*8)(0,0,1,0,0,1,1,1)
for n,size,data in (("vertexIn",3,verts),("textureIn",2,uv)):
    a=g("glGetAttribLocation",I,U,c.c_char_p)(program,n.encode())
    assert a>=0
    g("glEnableVertexAttribArray",None,U)(a)
    g("glVertexAttribPointer",None,U,I,U,c.c_ubyte,I,P)(a,size,0x1406,0,0,data)
tex=U()
g("glGenTextures",None,I,P)(1,c.byref(tex))
g("glBindTexture",None,U,U)(0x0DE1,tex)
for prop in (0x2800,0x2801): g("glTexParameteri",None,U,U,I)(0x0DE1,prop,0x2600)
pixel=(c.c_ubyte*4)(0,0,0,0)
g("glTexImage2D",None,U,I,I,I,I,I,U,U,P)(0x0DE1,0,0x1908,1,1,0,0x1908,0x1401,pixel)
for n in ("reflectionMap","shadowMap1","shadowMap2","shadowMap3"):
    g("glUniform1i",None,I,I)(loc(n),0)
for n,v in {"oceanTileOrigin":(0,0),"oceanUVToMetres":(32,32),"oceanViewport":(0,0,64,64),
    "oceanWindTo":(1,0),"oceanWindStrength":(.5,),"oceanOvercast":(.1,),
    "environmentTint":(.9,.9,.9),"eyeLightDirection":(0,0,1),"oceanMoonEye":(0,0,1),
    "weatherMist":(.6,.6,.6),"weatherVisibility":(100000,),"oceanCarrierDirection":(0,1)}.items(): uniform(n,*v)
g("glViewport",None,I,I,I,I)(0,0,64,64)
def draw(day,time):
    uniform("oceanSeconds",time)
    uniform("oceanDaylight",day)
    uniform("sunStrength",day)
    uniform("oceanMoonStrength",0)
    g("glDrawArrays",None,U,I,I)(5,0,4)
    data=(c.c_ubyte*(64*64*4))()
    g("glReadPixels",None,I,I,I,I,U,U,P)(0,0,64,64,0x1908,0x1401,data)
    assert g("glGetError",U)()==0
    assert all(data[i]==255 for i in range(3,len(data),4))
    return bytes(data)
a,b,night=draw(1,0),draw(1,4),draw(0,0)
def mean(x): return sum(x[i] for i in range(len(x)) if i%4!=3)/(64*64*3)
assert a!=b and mean(a)>mean(night)
print("Synthetic draws: day mean %.2f, night mean %.2f; animation changes pixels."%(mean(a),mean(night)))
