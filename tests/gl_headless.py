#!/usr/bin/env python3
"""Linux Mesa EGL smoke test, without Qt. Requires libEGL and Mesa.
Uses exact production GLSL from render_batch_tests --vertex/--fragment.
Tests actual instance attributes, color, VP and non-instanced shader branch.
"""
import ctypes as C
import os
import subprocess
import sys
import struct
os.environ.setdefault("EGL_PLATFORM", "surfaceless")
os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
I, U, P, F, B, S = C.c_int, C.c_uint, C.c_void_p, C.c_float, C.c_ubyte, C.c_ssize_t
egl = C.CDLL("libEGL.so.1")
def bind(lib, name, rt, *args):
    f = getattr(lib, name)
    f.restype, f.argtypes = rt, args
    return f
def E(name, rt, *args):
    return bind(egl, "egl"+name, rt, *args)
getdisplay = E("GetDisplay", P, P)
initialize = E("Initialize", U, P, C.POINTER(I), C.POINTER(I))
choose = E("ChooseConfig", U, P, C.POINTER(I), C.POINTER(P), I, C.POINTER(I))
api = E("BindAPI", U, U)
surface = E("CreatePbufferSurface", P, P, P, C.POINTER(I))
context = E("CreateContext", P, P, P, P, C.POINTER(I))
current = E("MakeCurrent", U, P, P, P, P)
destroyctx = E("DestroyContext", U, P, P)
destroysurf = E("DestroySurface", U, P, P)
terminate = E("Terminate", U, P)
def ints(*values):
    return (I*len(values))(*values)
def check(condition, message):
    if not condition:
        raise RuntimeError(message)
def test(es, vert, frag):
    display = getdisplay(None)
    major, minor = I(), I()
    check(display and initialize(display,C.byref(major),C.byref(minor)), "EGL initialize")
    surf = ctx = None
    try:
        check(api(0x30A0 if es else 0x30A2), "EGL bind")
        config,n = P(),I()
        attrs=ints(0x3033,1,0x3040,0x40 if es else 8,0x3024,8,0x3023,8,0x3022,8,0x3038)
        check(choose(display,attrs,C.byref(config),1,C.byref(n)) and n.value, "EGL config")
        surf=surface(display,config,ints(0x3057,64,0x3056,32,0x3038))
        args=ints(0x3098,3,0x3038) if es else ints(0x3098,3,0x30FB,3,0x30FD,1,0x3038)
        ctx=context(display,config,None,args)
        check(surf and ctx and current(display,surf,surf,ctx),"EGL context")
        gl=C.CDLL("libGLESv2.so.2" if es else "libGL.so.1")
        def G(name,rt,*a): return bind(gl,"gl"+name,rt,*a)
        gs=G("GetString",C.c_char_p,U)
        print("OpenGL",gs(0x1F02).decode(),"; renderer",gs(0x1F01).decode(),flush=True)
        create=G("CreateShader",U,U); source=G("ShaderSource",None,U,I,C.POINTER(C.c_char_p),P)
        compile_=G("CompileShader",None,U); query=G("GetShaderiv",None,U,U,C.POINTER(I))
        shaderlog=G("GetShaderInfoLog",None,U,I,P,P)
        createprog=G("CreateProgram",U); attach=G("AttachShader",None,U,U); link=G("LinkProgram",None,U)
        progquery=G("GetProgramiv",None,U,U,C.POINTER(I)); proglog=G("GetProgramInfoLog",None,U,I,P,P)
        prog=createprog();prefix=b"#version 300 es\nprecision highp float;\n" if es else b"#version 330 core\n"
        for typ,src in ((0x8B31,vert),(0x8B30,frag)):
            sh=create(typ);str_=C.c_char_p(prefix+src);source(sh,1,C.byref(str_),None);compile_(sh)
            ok=I();query(sh,0x8B81,C.byref(ok));log=C.create_string_buffer(8192);shaderlog(sh,8192,None,log)
            check(ok.value,log.value.decode());attach(prog,sh)
        link(prog);ok=I();progquery(prog,0x8B82,C.byref(ok));log=C.create_string_buffer(8192);proglog(prog,8192,None,log)
        check(ok.value,log.value.decode())
        G("UseProgram",None,U)(prog)
        loc=G("GetUniformLocation",I,U,C.c_char_p); vp=loc(prog,b"vp"); mode=loc(prog,b"instanced")
        check(vp>=0 and mode>=0,"uniforms")
        identity=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]
        G("UniformMatrix4fv",None,I,I,B,P)(vp,1,0,(F*16)(*identity))
        flag=G("Uniform1i",None,I,I)
        vao=U();G("GenVertexArrays",None,I,C.POINTER(U))(1,C.byref(vao));G("BindVertexArray",None,U)(vao)
        buffers=(U*2)();G("GenBuffers",None,I,C.POINTER(U))(2,buffers)
        bb=G("BindBuffer",None,U,U); bd=G("BufferData",None,U,S,P,U)
        enable=G("EnableVertexAttribArray",None,U); ptr=G("VertexAttribPointer",None,U,I,U,B,I,P)
        divisor=G("VertexAttribDivisor",None,U,U)
        bb(0x8892,buffers[0])
        verts=(F*18)(-.22,-.6,0,1,1,1,.22,-.6,0,1,1,1,0,.6,0,1,1,1)
        bd(0x8892,C.sizeof(verts),verts,0x88E4)
        for k in (0,1): enable(k);ptr(k,3,0x1406,0,24,P(k*12))
        left=identity.copy();right=identity.copy();left[12]=-.5;right[12]=.5
        inst=(F*38)(*(left+[1,0,0]+right+[0,1,0]))
        bb(0x8892,buffers[1]);bd(0x8892,C.sizeof(inst),None,0x88E0)
        G("BufferSubData",None,U,S,S,P)(0x8892,0,C.sizeof(inst),inst)
        for k in range(4):enable(k+2);ptr(k+2,4,0x1406,0,76,P(k*16));divisor(k+2,1)
        enable(6);ptr(6,3,0x1406,0,76,P(64));divisor(6,1)
        G("Viewport",None,I,I,I,I)(0,0,64,32)
        G("ClearColor",None,F,F,F,F)(0,0,0,1)
        clear=G("Clear",None,U);clear(0x4000);flag(mode,1)
        G("DrawArraysInstanced",None,U,I,I,I)(4,0,3,2)
        read=G("ReadPixels",None,I,I,I,I,U,U,P)
        def pixel(x,y):
            data=(B*4)();read(x,y,1,1,0x1908,0x1401,data);return tuple(data)
        check(pixel(16,16)==(255,0,0,255) and pixel(48,16)==(0,255,0,255) and pixel(32,16)==(0,0,0,255),"instance pixels")
        print("PASS instanced matrices and RGB")
        # Mirror projection flips the positions, retaining vertex colors.
        mirror=identity.copy();mirror[0]=-1
        G("UniformMatrix4fv",None,I,I,B,P)(vp,1,0,(F*16)(*mirror))
        clear(0x4000);G("DrawArraysInstanced",None,U,I,I,I)(4,0,3,2)
        check(pixel(16,16)==(0,255,0,255) and pixel(48,16)==(255,0,0,255),"mirror pixels")
        print("PASS reflected VP")
        clear(0x4000);flag(mode,0);G("DrawArrays",None,U,I,I)(4,0,3)
        check(pixel(32,16)==(255,255,255,255) and pixel(16,16)==(0,0,0,255),"static shader branch")
        check(G("GetError",U)()==0,"GL error")
        print("PASS static geometry")
    finally:
        current(display,None,None,None)
        if ctx: destroyctx(display,ctx)
        if surf: destroysurf(display,surf)
        terminate(display)
if __name__=="__main__":
    if len(sys.argv)!=2: raise SystemExit("usage: gl_headless.py path-to-render_batch_tests")
    vert=subprocess.check_output([sys.argv[1],"--vertex"])
    frag=subprocess.check_output([sys.argv[1],"--fragment"])
    test(False,vert,frag)
    test(True,vert,frag)
