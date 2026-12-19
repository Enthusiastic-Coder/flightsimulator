"""Headless Mesa shader compilation and PCF synthetic test."""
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
    raw = file.read_bytes()
    if not raw.startswith(b"#version"): raw=b"#version 120\n#define highp\n#define mediump\n#define lowp\n"+raw
    source=c.c_char_p(raw)
    g("glShaderSource",None,U,I,P,P)(sid,1,c.byref(source),None)
    g("glCompileShader",None,U)(sid)
    status=I()
    g("glGetShaderiv",None,U,U,P)(sid,0x8B81,c.byref(status))
    log=c.create_string_buffer(8192)
    g("glGetShaderInfoLog",None,U,I,P,P)(sid,len(log),None,log)
    if log.value: print(file.name,log.value.decode())
    assert status.value, file.name
    return sid

def link(v,f):
    program=g("glCreateProgram",U)()
    for sid in (compile_shader(0x8B31,v),compile_shader(0x8B30,f)):
        g("glAttachShader",None,U,U)(program,sid)
    g("glLinkProgram",None,U)(program)
    status=I()
    g("glGetProgramiv",None,U,U,P)(program,0x8B82,c.byref(status))
    log=c.create_string_buffer(8192)
    g("glGetProgramInfoLog",None,U,I,P,P)(program,len(log),None,log)
    if log.value: print(log.value.decode())
    assert status.value, f
    print("Linked",f.name)
    return program
root=Path(__file__).parent
for name in ("shadowShader","shadowShader-mobile","simpleShader","water"):
    link(root/"shaders"/(name+".vert"),root/"shaders"/(name+".frag"))
link(root/"optional-ocean"/"gibraltarOcean.vert",root/"optional-ocean"/"gibraltarOcean.frag")
# Exercise the actual PCF helper on a synthetic depth step.
import tempfile
with tempfile.TemporaryDirectory() as tmp:
    v=Path(tmp)/"pcf.vert"; f=Path(tmp)/"pcf.frag"
    v.write_text("#version 120\nattribute vec2 p; void main(){gl_Position=vec4(p,0.0,1.0);}")
    shader=(root/"shaders"/"shadowShader-mobile.frag").read_text()
    start=shader.index("float areaWeight("); end=shader.index("void main()",start)
    body=shader[start:shader.index("float calcShadowValue",start)]
    f.write_text("#version 120\nuniform sampler2D depthMap;\n"+body+"""
    void main() {
      vec4 pos=vec4(gl_FragCoord.xy/64.0,0.5,1.0);
      vec2 texel=vec2(1.0/64.0);
      float w=areaWeight(pos,texel);
      float raw=filteredShadow(depthMap,pos,texel,0.0001,1.0);
      gl_FragColor=vec4(vec3(mix(1.0,raw,w)),1.0);
    }""")
    program=link(v,f)
    g("glUseProgram",None,U)(program)
    a=g("glGetAttribLocation",I,U,c.c_char_p)(program,b"p")
    verts=(F*8)(-1,-1,1,-1,-1,1,1,1)
    g("glEnableVertexAttribArray",None,U)(a)
    g("glVertexAttribPointer",None,U,I,U,c.c_ubyte,I,P)(a,2,0x1406,0,0,verts)
    texture=U()
    g("glGenTextures",None,I,P)(1,c.byref(texture))
    g("glBindTexture",None,U,U)(0x0DE1,texture)
    for prop,val in ((0x2800,0x2600),(0x2801,0x2600),(0x2802,0x812F),(0x2803,0x812F)):
        g("glTexParameteri",None,U,U,I)(0x0DE1,prop,val)
    pixels=(c.c_ubyte*(64*64*4))(*[v for y in range(64) for x in range(64) for v in ([64,64,64,255] if x<32 else [192,192,192,255])])
    g("glTexImage2D",None,U,I,I,I,I,I,U,U,P)(0x0DE1,0,0x1908,64,64,0,0x1908,0x1401,pixels)
    loc=g("glGetUniformLocation",I,U,c.c_char_p)(program,b"depthMap")
    g("glUniform1i",None,I,I)(loc,0)
    g("glViewport",None,I,I,I,I)(0,0,64,64)
    g("glDrawArrays",None,U,I,I)(5,0,4)
    data=(c.c_ubyte*(64*64*4))()
    g("glReadPixels",None,I,I,I,I,U,U,P)(0,0,64,64,0x1908,0x1401,data)
    row=[data[(32*64+x)*4] for x in (25,31,32,39)]
    assert row[0]==0 and row[-1]==255 and 0<row[1]<row[2]<255,row
    assert g("glGetError",U)()==0
    print("Synthetic PCF depth step:",row)
