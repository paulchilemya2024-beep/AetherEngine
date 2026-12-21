#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/wglext.h>
#include "aether/particles.hpp"
#include <chrono>
#include <cstdint>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <string_view>
#include <algorithm>
using namespace aether;
namespace {
template<class T>T glproc(const char* name){
    auto p=wglGetProcAddress(name);auto v=reinterpret_cast<std::uintptr_t>(p);
    if(!p||v<=3||v==static_cast<std::uintptr_t>(-1))p=GetProcAddress(GetModuleHandleW(L"opengl32.dll"),name);
    if(!p)throw std::runtime_error(std::string("Missing GL function: ")+name);
    T out{};static_assert(sizeof(out)==sizeof(p));std::memcpy(&out,&p,sizeof(p));return out;
}
#define GL_FUNCTIONS(X) \
 X(PFNGLCREATESHADERPROC,CreateShader) X(PFNGLSHADERSOURCEPROC,ShaderSource) X(PFNGLCOMPILESHADERPROC,CompileShader) \
 X(PFNGLGETSHADERIVPROC,GetShaderiv) X(PFNGLGETSHADERINFOLOGPROC,GetShaderInfoLog) X(PFNGLCREATEPROGRAMPROC,CreateProgram) \
 X(PFNGLATTACHSHADERPROC,AttachShader) X(PFNGLLINKPROGRAMPROC,LinkProgram) X(PFNGLGETPROGRAMIVPROC,GetProgramiv) \
 X(PFNGLGETPROGRAMINFOLOGPROC,GetProgramInfoLog) X(PFNGLDELETESHADERPROC,DeleteShader) X(PFNGLDELETEPROGRAMPROC,DeleteProgram) \
 X(PFNGLUSEPROGRAMPROC,UseProgram) X(PFNGLGETUNIFORMLOCATIONPROC,GetUniformLocation) X(PFNGLUNIFORM1FPROC,Uniform1f) \
 X(PFNGLUNIFORM1UIPROC,Uniform1ui) X(PFNGLUNIFORM2FPROC,Uniform2f) X(PFNGLGENBUFFERSPROC,GenBuffers) \
 X(PFNGLBINDBUFFERPROC,BindBuffer) X(PFNGLBUFFERDATAPROC,BufferData) X(PFNGLBINDBUFFERBASEPROC,BindBufferBase) \
 X(PFNGLGETBUFFERSUBDATAPROC,GetBufferSubData) X(PFNGLDELETEBUFFERSPROC,DeleteBuffers) X(PFNGLGENVERTEXARRAYSPROC,GenVertexArrays) \
 X(PFNGLBINDVERTEXARRAYPROC,BindVertexArray) X(PFNGLDELETEVERTEXARRAYSPROC,DeleteVertexArrays) X(PFNGLDISPATCHCOMPUTEPROC,DispatchCompute) \
 X(PFNGLMEMORYBARRIERPROC,MemoryBarrier) X(PFNGLDRAWARRAYSINSTANCEDPROC,DrawArraysInstanced)
#define DECL(type,name) type name{};
struct GL {GL_FUNCTIONS(DECL)
    void load(){
#define LOAD(type,name) name=glproc<type>("gl" #name);
        GL_FUNCTIONS(LOAD)
#undef LOAD
    }
};
#undef DECL
GL g;
const char* compute=R"GLSL(#version 430 core
layout(local_size_x=256) in;
struct Particle {vec4 position;vec4 velocity;};
layout(std430,binding=0) buffer Particles {Particle p[];};
uniform uint count;uniform float dt;
void main(){
 uint i=gl_GlobalInvocationID.x;if(i>=count)return;
 vec3 pos=p[i].position.xyz,vel=p[i].velocity.xyz;
 vec3 acc=vec3(-.3*pos.x+.4*pos.z,-.3*pos.y,-.3*pos.z-.4*pos.x);
 vel=(vel+acc*dt)*.999;pos+=vel*dt;
 for(int k=0;k<3;k++){if(pos[k]>12){pos[k]=12;vel[k]=-abs(vel[k])*.85;}if(pos[k]<-12){pos[k]=-12;vel[k]=abs(vel[k])*.85;}}
 p[i].position.xyz=pos;p[i].velocity.xyz=vel;
}
)GLSL";
const char* vertex=R"GLSL(#version 430 core
struct Particle {vec4 position;vec4 velocity;};
layout(std430,binding=0) readonly buffer Particles {Particle p[];};
uniform vec2 viewport;uniform float yaw,pitch,distance;
out vec2 uv;out vec3 color;
const vec2 quad[6]=vec2[6](vec2(-1,-1),vec2(1,-1),vec2(1,1),vec2(-1,-1),vec2(1,1),vec2(-1,1));
void main(){
 Particle particle=p[gl_InstanceID];
 vec3 v=particle.position.xyz;
 float cy=cos(yaw),sy=sin(yaw),cx=cos(pitch),sx=sin(pitch);
 v=vec3(cy*v.x+sy*v.z,v.y,-sy*v.x+cy*v.z);
 v=vec3(v.x,cx*v.y-sx*v.z,sx*v.y+cx*v.z);
 float depth=distance-v.z;
 float f=2.41421356;
 uv=quad[gl_VertexID];float size=clamp(80.0/depth,1.4,4.5);
 vec2 clip=v.xy*vec2(f*viewport.y/viewport.x,f);
 clip+=uv*(2*size/viewport)*depth;
 gl_Position=vec4(clip,1.002002*depth-.2002,depth);
 float energy=clamp(length(particle.velocity.xyz)*.12,0,1);
 color=mix(vec3(.08,.54,.95),vec3(1,.36,.12),energy);
 color=mix(color,vec3(.59,.20,1),particle.velocity.w*.55);
}
)GLSL";
const char* fragment=R"GLSL(#version 430 core
in vec2 uv;in vec3 color;out vec4 result;
void main(){float r=dot(uv,uv);if(r>1)discard;float alpha=pow(1-r,2.3)*.42;result=vec4(color,alpha);}
)GLSL";
GLuint shader(GLenum type,const char* src){
    GLuint s=g.CreateShader(type);g.ShaderSource(s,1,&src,nullptr);g.CompileShader(s);GLint status{};g.GetShaderiv(s,GL_COMPILE_STATUS,&status);
    if(!status){char log[4096]{};g.GetShaderInfoLog(s,sizeof(log),nullptr,log);throw std::runtime_error(log);}return s;
}
GLuint program(std::initializer_list<GLuint> shaders){
    GLuint p=g.CreateProgram();for(auto s:shaders)g.AttachShader(p,s);g.LinkProgram(p);GLint status{};g.GetProgramiv(p,GL_LINK_STATUS,&status);
    if(!status){char log[4096]{};g.GetProgramInfoLog(p,sizeof(log),nullptr,log);throw std::runtime_error(log);}for(auto s:shaders)g.DeleteShader(s);return p;
}
int width=1200,height=800;bool running=true,paused=false,reset=true;unsigned count=100000;float yaw=.4f,pitch=.35f,distance=36;
LRESULT CALLBACK proc(HWND h,UINT msg,WPARAM w,LPARAM l){
    switch(msg){
      case WM_CLOSE:running=false;return 0;
      case WM_DESTROY:running=false;PostQuitMessage(0);return 0;
      case WM_SIZE:width=std::max(1,int(LOWORD(l)));height=std::max(1,int(HIWORD(l)));return 0;
      case WM_MOUSEWHEEL:distance=std::clamp(distance-GET_WHEEL_DELTA_WPARAM(w)/120.f*2,20.f,90.f);return 0;
      case WM_KEYDOWN:if(w==VK_ESCAPE)running=false;
        if(!(l&(1L<<30))){if(w==VK_SPACE)paused=!paused;if(w=='R')reset=true;if(w=='1'){count=10000;reset=true;}if(w=='2'){count=100000;reset=true;}if(w=='3'){count=1000000;reset=true;}}return 0;
    }return DefWindowProcW(h,msg,w,l);
}
}
int main(int argc,char** argv){
 try{
    bool smoke=argc>1&&std::string_view(argv[1])=="--smoke";if(smoke)count=4096;
    WNDCLASSW wc{};wc.style=CS_OWNDC;wc.lpfnWndProc=proc;wc.hInstance=GetModuleHandleW(nullptr);wc.lpszClassName=L"AetherGpuLab";wc.hCursor=LoadCursor(nullptr,IDC_ARROW);
    if(!RegisterClassW(&wc))throw std::runtime_error("RegisterClass");
    HWND win=CreateWindowW(wc.lpszClassName,L"Aether GPU Lab",WS_OVERLAPPEDWINDOW|(smoke?0:WS_VISIBLE),CW_USEDEFAULT,CW_USEDEFAULT,width,height,nullptr,nullptr,wc.hInstance,nullptr);
    if(!win)throw std::runtime_error("CreateWindow");
    HDC dc=GetDC(win);PIXELFORMATDESCRIPTOR pf{};pf.nSize=sizeof(pf);pf.nVersion=1;pf.dwFlags=PFD_DRAW_TO_WINDOW|PFD_SUPPORT_OPENGL|PFD_DOUBLEBUFFER;pf.iPixelType=PFD_TYPE_RGBA;pf.cColorBits=32;pf.cDepthBits=24;
    auto fmt=ChoosePixelFormat(dc,&pf);if(!fmt||!SetPixelFormat(dc,fmt,&pf))throw std::runtime_error("pixel format");
    HGLRC temp=wglCreateContext(dc);if(!temp||!wglMakeCurrent(dc,temp))throw std::runtime_error("bootstrap GL");
    auto create=glproc<PFNWGLCREATECONTEXTATTRIBSARBPROC>("wglCreateContextAttribsARB");
    int attrs[]={WGL_CONTEXT_MAJOR_VERSION_ARB,4,WGL_CONTEXT_MINOR_VERSION_ARB,3,WGL_CONTEXT_PROFILE_MASK_ARB,WGL_CONTEXT_CORE_PROFILE_BIT_ARB,0};
    HGLRC ctx=create(dc,nullptr,attrs);if(!ctx)throw std::runtime_error("OpenGL 4.3 core context unavailable");
    wglMakeCurrent(nullptr,nullptr);wglDeleteContext(temp);if(!wglMakeCurrent(dc,ctx))throw std::runtime_error("core context");g.load();
    std::printf("OpenGL device: %s\nOpenGL context: %s\n",reinterpret_cast<const char*>(glGetString(GL_RENDERER)),reinterpret_cast<const char*>(glGetString(GL_VERSION)));
    GLuint comp=program({shader(GL_COMPUTE_SHADER,compute)}),draw=program({shader(GL_VERTEX_SHADER,vertex),shader(GL_FRAGMENT_SHADER,fragment)});
    GLuint buf{},vao{};g.GenBuffers(1,&buf);g.GenVertexArrays(1,&vao);g.BindVertexArray(vao);g.BindBuffer(GL_SHADER_STORAGE_BUFFER,buf);g.BindBufferBase(GL_SHADER_STORAGE_BUFFER,0,buf);
    glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE);glDisable(GL_DEPTH_TEST);
    auto init=[&](){auto data=make_particles(count);g.BindBuffer(GL_SHADER_STORAGE_BUFFER,buf);g.BufferData(GL_SHADER_STORAGE_BUFFER,data.size()*sizeof(Particle),data.data(),GL_DYNAMIC_COPY);g.BindBufferBase(GL_SHADER_STORAGE_BUFFER,0,buf);reset=false;};
    auto advance=[&](){g.UseProgram(comp);g.Uniform1ui(g.GetUniformLocation(comp,"count"),count);g.Uniform1f(g.GetUniformLocation(comp,"dt"),1.f/120);g.DispatchCompute((count+255)/256,1,1);g.MemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);};
    if(smoke){
        init();auto cpu=make_particles(count);for(int i=0;i<120;++i){advance();step_particles(cpu,1.f/120);}
        g.MemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT|GL_SHADER_STORAGE_BARRIER_BIT);auto gpu=make_particles(count);g.GetBufferSubData(GL_SHADER_STORAGE_BUFFER,0,gpu.size()*sizeof(Particle),gpu.data());
        float error=particle_max_error(cpu,gpu);std::printf("GL compute vs CPU max absolute error: %.7f\n",error);if(error>.005f)throw std::runtime_error("GPU numerical agreement failed");std::puts("PASS GL compute CPU parity");
    }
    auto last=std::chrono::steady_clock::now();double accum=0,report=0;unsigned frames=0,total=0;
    while(running){
        MSG m;while(PeekMessageW(&m,nullptr,0,0,PM_REMOVE)){TranslateMessage(&m);DispatchMessageW(&m);}if(!running)break;
        auto now=std::chrono::steady_clock::now();double dt=std::chrono::duration<double>(now-last).count();last=now;report+=dt;
        if(reset){init();accum=0;}if(!paused){accum+=std::min(dt,.1);for(int i=0;i<12&&accum>=1./120;++i){advance();accum-=1./120;}}
        if(GetAsyncKeyState(VK_LEFT)&0x8000)yaw-=float(dt);
        if(GetAsyncKeyState(VK_RIGHT)&0x8000)yaw+=float(dt);
        if(GetAsyncKeyState(VK_UP)&0x8000)pitch+=float(dt);
        if(GetAsyncKeyState(VK_DOWN)&0x8000)pitch-=float(dt);
        glViewport(0,0,width,height);glClearColor(.015f,.023f,.045f,1);glClear(GL_COLOR_BUFFER_BIT);
        g.UseProgram(draw);g.Uniform2f(g.GetUniformLocation(draw,"viewport"),float(width),float(height));g.Uniform1f(g.GetUniformLocation(draw,"yaw"),yaw);g.Uniform1f(g.GetUniformLocation(draw,"pitch"),pitch);g.Uniform1f(g.GetUniformLocation(draw,"distance"),distance);
        g.DrawArraysInstanced(GL_TRIANGLES,0,6,count);if(!SwapBuffers(dc))throw std::runtime_error("SwapBuffers");++frames;++total;
        if(smoke&&total>=60){glFinish();if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("GL smoke error");std::puts("PASS OpenGL core compute + instanced rendering (60 frames)");break;}
        if(report>.5){char title[256];std::snprintf(title,sizeof(title),"Aether v0.4 GPU Lab | %u particles | %.1f FPS | %s | 1:10k  2:100k  3:1M | SPACE pause | R reset | arrows orbit | wheel zoom",count,frames/report,paused?"PAUSED":"COMPUTE ON GPU");SetWindowTextA(win,title);report=0;frames=0;}
    }
    g.DeleteBuffers(1,&buf);g.DeleteVertexArrays(1,&vao);g.DeleteProgram(comp);g.DeleteProgram(draw);wglMakeCurrent(nullptr,nullptr);wglDeleteContext(ctx);ReleaseDC(win,dc);DestroyWindow(win);return 0;
 }catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 1;}
}
