#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/wglext.h>
#include "aether/aether.hpp"
#include <memory>
#ifdef AETHER_WITH_CUDA
#include "aether/cuda_broadphase.hpp"
#endif
#include <windowsx.h>
#include <random>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <string_view>
#include <algorithm>
#include <commdlg.h>
#include <fstream>
#include <filesystem>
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
constexpr double pi=3.141592653589793;
World world;
FixedClock clock120;
std::mt19937 rng(42);
std::uniform_real_distribution<double> rand01(0,1);
bool running=true,paused=false;int width=1200,height=800,scene=9;
double yaw=32,pitch=27,distance=18,focus_y=2.5;
std::optional<BodyId> selected;
Vec3 selected_local{},pick_dir{};
const char* scene_names[]={"","Sphere Lab","Block Tower","Domino Run","Ramp Lab","Robot Arm IK","Mobile Robot A* + LiDAR","Joint & Spring Lab","GPU Particle Lab","Editable Scene","Physical Robot + Depth Camera"};
unsigned particle_count=100000;bool particle_reset=true,single_step=false;
robotics::Arm arm;
robotics::ArticulatedArm physical_arm;
double shoulder_target=.45,elbow_target=-.65;
Vec3 depth_origin{.5,4,3};
std::vector<robotics::DepthSample> depth_samples;
Vec3 arm_target{2.8,3.2,1.3};
robotics::Navigator navigator;
robotics::Grid grid(40,40,.5,{-10,0,-10});
std::vector<robotics::ScanRay> scan;
Vec3 nav_goal{7,0,7};
int scan_tick=0;
Scene editor;
SolverOptions solver_options;
SceneHistory history;
std::shared_ptr<SafeBroadphase> accelerator;
std::string backend="CPU sweep";
void configure_editor(){editor.set_solver_options(solver_options);if(accelerator)editor.set_broadphase([p=accelerator](const auto& b){return (*p)(b);});}
std::optional<EntityId> editor_selected;
void refresh_editor();
void sync_inspector();
BodyId box(Vec3 p,Vec3 h, double mass=1,Quat q={},Vec3 velocity={}){
    BodyDesc b;b.shape=Shape::box;b.position=p;b.half_extents=h;b.mass=mass;b.orientation=q;b.velocity=velocity;b.restitution=.12;b.friction=.7;return world.create(b);
}
void spawn(int count,bool boxes=false){
    for(int i=0;i<count;++i){
        Vec3 p{(rand01(rng)-.5)*8,6+rand01(rng)*5,(rand01(rng)-.5)*8};
        if(boxes)box(p,{.4,.4,.4},1,Quat::axis_angle({1,0,1},rand01(rng)*pi));
        else world.create({p,{(rand01(rng)-.5)*4,0,(rand01(rng)-.5)*4},.35+rand01(rng)*.2,1,.75});
    }
}
void reset(){
    world.clear();clock120.reset();rng.seed(42);selected.reset();scan.clear();scan_tick=0;single_step=false;if(scene==8){particle_reset=true;distance=36;focus_y=0;pitch=20;yaw=25;}
    if(scene==9){editor=Scene{};history.clear();configure_editor();editor_selected.reset();BodyDesc b;b.position={-1,3,0};editor.create_body("Sphere",b,{.95,.55,.2});b.shape=Shape::box;b.position={1,1,0};editor.create_body("Box",b,{.18,.75,.95});paused=true;distance=15;focus_y=1.5;pitch=25;yaw=30;refresh_editor();return;}
    if(scene==1){spawn(36);distance=28;focus_y=3;}
    if(scene==2){
        for(int y=0;y<6;++y)for(int x=-1;x<=1;++x)box({x*1.02,.5+y*1.002,0},{.5,.5,.5});
        // Bowling ball approaches the base of the tower.
        world.create({{0,.55,9},{0,0,-8},.55,4,.25});distance=20;focus_y=2.8;
    }
    if(scene==3){
        for(int i=0;i<12;++i)box({-5.5+i,1,0},{.13,1,.48},1);
        auto id=BodyId(0);world.apply_impulse(id,{2.8,0,0},world.body(id).position+Vec3{0,.8,0});
        distance=24;focus_y=1.2;
    }
    if(scene==4){
        box({-3,2.3,0},{3.4,.24,2},0,Quat::axis_angle({0,0,1},-.43));
        box({3,.5,-1.7},{.6,.5,.6},0);
        box({4,.5,1.4},{.6,.5,.6},0);
        for(int i=0;i<5;++i)world.create({{-5.4,4.5+i*1.1,0},{},.4,1,.3});
        distance=22;focus_y=2.3;
    }
    if(scene==5){
        arm=robotics::Arm();arm_target={2.8,3.2,1.3};distance=16;focus_y=2.5;pitch=22;yaw=30;
    }
    if(scene==6){
        box({0,1,-3.1},{.5,1,4.4},0);
        box({-5,1,2.5},{1.5,1,1.1},0);
        box({4.2,1,3.9},{1.25,1,1.2},0);
        box({4.8,1,-4},{1.6,1,1.1},0);
        navigator=robotics::Navigator{};navigator.drive.pose.position={-7.25,0,-7.25};nav_goal={7.25,0,7.25};
        grid=robotics::Grid(40,40,.5,{-10,0,-10});grid.add_obstacles(world,.65);navigator.set_goal(grid,nav_goal);
        scan=navigator.drive.scan(world);distance=32;focus_y=0;pitch=64;yaw=8;
    }
    if(scene==10){
        physical_arm=robotics::ArticulatedArm::create(world);
        box({-.2,.73,0},{.18,.73,.4},0);
        box({2.7,1.42,0},{.55,.2,.65},0);
        box({2.5,1.87,0},{.25,.25,.25},.35);
        shoulder_target=.45;elbow_target=-.65;physical_arm.target(world,shoulder_target,elbow_target);
        depth_samples=robotics::depth_scan(world,depth_origin,{1,-.5,-3},{0,1,0},12,8,.7,7);
        distance=10;focus_y=2.2;pitch=15;yaw=20;
    }
    if(scene==7){
        auto a=box({-4,7,0},{.4,.15,.4},0);
        for(int i=0;i<5;++i){
            double x=-4+i*.85;double y=6.45-i*.55;
            auto b=box({x,y,0},{.36,.24,.24},1,Quat::axis_angle({0,0,1},-.57));
            Vec3 mid=(world.body(a).position+world.body(b).position)*.5;
            auto local=[&](BodyId id){const auto& o=world.body(id);return o.orientation.conjugate().rotate(mid-o.position);};
            world.create_joint({a,b,i==0?JointKind::ball:JointKind::hinge,local(a),local(b)});a=b;
        }
        world.apply_impulse(a,{2,0,1},world.body(a).position);
        auto fixed=box({3,7,0},{.3,.15,.3},0);auto bob=world.create({{5,4,0},{},.5,1,.1});
        world.create_joint({fixed,bob,JointKind::spring,{},{},2.2,35,3});
        distance=22;focus_y=3.5;pitch=20;yaw=26;
    }
}
void simulation_step(double dt){
    if(scene==9){editor.step(dt);return;}
    world.step(dt);
    if(scene==5)arm.track(arm_target,dt);
    if(scene==10&&++scan_tick>=8){depth_samples=robotics::depth_scan(world,depth_origin,{1,-.5,-3},{0,1,0},12,8,.7,7);scan_tick=0;}
    if(scene==6){
        navigator.update(grid,dt);
        if(++scan_tick>=12){scan=navigator.drive.scan(world);scan_tick=0;}
    }
}
void change_scene(int next){scene=next;paused=false;reset();refresh_editor();}
Vec3 camera_to_world(Vec3 v){
    return Quat::axis_angle({0,1,0},-yaw*pi/180).rotate(Quat::axis_angle({1,0,0},-pitch*pi/180).rotate(v));
}
void pick(int x,int y){if(scene==8)return;
    double h=std::max(1,height),w=std::max(1,width),t=std::tan(45*pi/360);
    Vec3 origin=camera_to_world({0,focus_y,distance});
    pick_dir=unit(camera_to_world({(2*x/w-1)*t*w/h,(1-2*y/h)*t,-1}));
    if(scene==9){auto hit=editor.physics().raycast(origin,pick_dir,200);editor_selected=hit?editor.entity_from_body(hit->id):std::nullopt;paused=true;sync_inspector();return;}
    if(scene==5||scene==6){
        double yplane=scene==5?arm_target.y:0;
        if(std::abs(pick_dir.y)>1e-8){
            double range=(yplane-origin.y)/pick_dir.y;
            if(range>0&&range<200){
                Vec3 p=origin+pick_dir*range;
                if(scene==5){arm_target.x=std::clamp(p.x,-6.,6.);arm_target.z=std::clamp(p.z,-6.,6.);}
                else {nav_goal=p;navigator.set_goal(grid,nav_goal);}
            }
        }
        return;
    }
    auto hit=world.raycast(origin,pick_dir,200);selected.reset();
    if(hit){selected=hit->id;const auto& b=world.body(*selected);selected_local=b.orientation.conjugate().rotate(hit->point-b.position);}
}
void launch(){
    Vec3 origin=camera_to_world({0,focus_y,distance});
    Vec3 dir=unit(camera_to_world({0,0,-1}));
    world.create({origin+dir*2,dir*14,.38,3,.2});
}
LRESULT CALLBACK proc(HWND h,UINT msg,WPARAM w,LPARAM l){
    switch(msg){
        case WM_CLOSE:running=false;return 0;
        case WM_DESTROY:running=false;PostQuitMessage(0);return 0;
        case WM_SIZE:width=LOWORD(l);height=HIWORD(l);return 0;
        case WM_LBUTTONDOWN:SetFocus(h);pick(GET_X_LPARAM(l),GET_Y_LPARAM(l));return 0;
        case WM_KEYDOWN:
            if(w==VK_ESCAPE)running=false;
            if(!(l&(1L<<30))){
                if(w==VK_SPACE)paused=!paused;
                if(w>='1'&&w<='9')change_scene(int(w-'0'));
                if(w=='0')change_scene(10);
                if(w=='R'){reset();refresh_editor();}
                if(scene!=5&&scene!=6&&scene!=8&&scene!=9&&w=='N'&&world.bodies().size()<1000){spawn(12);refresh_editor();}
                if(scene!=5&&scene!=6&&scene!=8&&scene!=9&&w=='B'&&world.bodies().size()<1000){spawn(8,true);refresh_editor();}
                if(scene!=5&&scene!=6&&scene!=8&&scene!=9&&w=='L'&&world.bodies().size()<1000){launch();refresh_editor();}
                if(w=='F'&&scene==9&&editor_selected){auto& e=editor.entity(*editor_selected);if(e.body)editor.apply_impulse(*editor_selected,pick_dir*5,editor.transform(*editor_selected).position);}
                if(w=='F'&&selected&&scene!=9){const auto& b=world.body(*selected);world.apply_impulse(*selected,pick_dir*5,b.position+b.orientation.rotate(selected_local));}
                if(w=='T'&&paused)single_step=true;
                if(scene==8&&w>=VK_F1&&w<=VK_F3){particle_count=w==VK_F1?10000:w==VK_F2?100000:1000000;particle_reset=true;}
            }
            return 0;
        case WM_MOUSEWHEEL:distance=std::clamp(distance-GET_WHEEL_DELTA_WPARAM(w)/120.0*1.5,5.,80.);return 0;
    }
    return DefWindowProcW(h,msg,w,l);
}
// Core-profile renderer: world snapshot primitives + GPU particle compute in one context.
const char* solid_vertex=R"GLSL(#version 430 core
struct Instance {vec4 pos;vec4 scale;vec4 rot;vec4 color;};
layout(std430,binding=1) readonly buffer Instances {Instance objects[];};
uniform vec2 viewport;uniform float yaw,pitch,distance,focus;uniform uint kind;
out vec3 normal;out vec3 color;
const vec3 corners[8]=vec3[8](vec3(-1,-1,-1),vec3(1,-1,-1),vec3(1,1,-1),vec3(-1,1,-1),vec3(-1,-1,1),vec3(1,-1,1),vec3(1,1,1),vec3(-1,1,1));
const ivec4 faces[6]=ivec4[6](ivec4(0,3,2,1),ivec4(4,5,6,7),ivec4(0,4,7,3),ivec4(1,2,6,5),ivec4(0,1,5,4),ivec4(3,7,6,2));
const vec3 normals[6]=vec3[6](vec3(0,0,-1),vec3(0,0,1),vec3(-1,0,0),vec3(1,0,0),vec3(0,-1,0),vec3(0,1,0));
const int tri[6]=int[6](0,1,2,0,2,3);
const vec2 sphere_tri[6]=vec2[6](vec2(0,0),vec2(1,0),vec2(1,1),vec2(0,0),vec2(1,1),vec2(0,1));
vec3 rotate(vec4 q,vec3 v){return v+2*cross(q.xyz,cross(q.xyz,v)+q.w*v);}
vec4 project(vec3 v){float cy=cos(yaw),sy=sin(yaw),cx=cos(pitch),sx=sin(pitch);v=vec3(cy*v.x+sy*v.z,v.y,-sy*v.x+cy*v.z);v=vec3(v.x,cx*v.y-sx*v.z,sx*v.y+cx*v.z);v.y-=focus;float z=distance-v.z;return vec4(v.xy*vec2(2.41421356*viewport.y/viewport.x,2.41421356),1.0010005*z-.2001,z);}
void main(){Instance i=objects[gl_InstanceID];vec3 p,n;
 if(kind==0u){int face=gl_VertexID/6; p=corners[faces[face][tri[gl_VertexID%6]]];n=normals[face];}
 else{int cell=gl_VertexID/6;vec2 a=sphere_tri[gl_VertexID%6];float phi=3.14159265*(float(cell/24)+a.y)/12-1.57079633;float theta=6.2831853*(float(cell%24)+a.x)/24;n=vec3(cos(phi)*cos(theta),sin(phi),cos(phi)*sin(theta));p=n;}
 normal=normalize(rotate(i.rot,n));color=i.color.xyz;gl_Position=project(i.pos.xyz+rotate(i.rot,p*i.scale.xyz));
}
)GLSL";
const char* solid_fragment=R"GLSL(#version 430 core
in vec3 normal;in vec3 color;out vec4 result;
void main(){vec3 n=normalize(normal);float light=.30+.68*max(dot(n,normalize(vec3(-.45,.8,.55))),0)+.12*max(dot(n,normalize(vec3(.6,.2,-.6))),0);result=vec4(color*light,1);}
)GLSL";
const char* line_vertex=R"GLSL(#version 430 core
struct LineVertex {vec4 pos;vec4 color;};layout(std430,binding=2) readonly buffer Lines {LineVertex vertices[];};
uniform vec2 viewport;uniform float yaw,pitch,distance,focus;out vec3 col;
void main(){LineVertex i=vertices[gl_VertexID];vec3 v=i.pos.xyz;float cy=cos(yaw),sy=sin(yaw),cx=cos(pitch),sx=sin(pitch);v=vec3(cy*v.x+sy*v.z,v.y,-sy*v.x+cy*v.z);v=vec3(v.x,cx*v.y-sx*v.z,sx*v.y+cx*v.z);v.y-=focus;float z=distance-v.z;gl_Position=vec4(v.xy*vec2(2.41421356*viewport.y/viewport.x,2.41421356),1.0010005*z-.2001,z);col=i.color.xyz;}
)GLSL";
const char* line_fragment=R"GLSL(#version 430 core
in vec3 col;out vec4 result;void main(){result=vec4(col,1);}
)GLSL";
struct alignas(16) V4{float x,y,z,w;};
static_assert(sizeof(V4)==16);
V4 f4(Vec3 v,float w=0){return {float(v.x),float(v.y),float(v.z),w};}
struct Instance{V4 pos,scale,rot,color;};
struct LineVert{V4 pos,color;};
static_assert(sizeof(Instance)==64&&sizeof(LineVert)==32);
std::vector<Instance> cubes,spheres;std::vector<LineVert> lines;
void draw_item(const RenderItem& i){
  auto t=i.transform;Instance a{f4(t.position,1),f4(t.scale),{float(t.orientation.x),float(t.orientation.y),float(t.orientation.z),float(t.orientation.w)},f4(i.color,1)};
  (i.shape==Shape::box?cubes:spheres).push_back(a);
}
void draw_block(Vec3 p,Vec3 h,Quat q,Vec3 c){draw_item({0,Shape::box,{p,q,h},c});}
void draw_ball(Vec3 p,double r,Vec3 c){draw_item({0,Shape::sphere,{p,{},Vec3{r,r,r}},c});}
void line(Vec3 a,Vec3 b,Vec3 c){lines.push_back({f4(a,1),f4(c,1)});lines.push_back({f4(b,1),f4(c,1)});}
void link(Vec3 a,Vec3 b,double radius,Vec3 color){
    Vec3 n=unit(b-a),up{0,1,0},ax=cross(up,n);double angle=std::acos(std::clamp(dot(up,n),-1.,1.));if(length(ax)<1e-8)ax={1,0,0};
    draw_block((a+b)*.5,{radius,length(b-a)/2,radius},Quat::axis_angle(ax,angle),color);
}
void build_scene_batches(){
    cubes.clear();spheres.clear();lines.clear();
    draw_block({0,-.055,0},{24,.05,24},{},{.045,.072,.10});
    for(int i=-24;i<=24;++i){Vec3 c=i%5==0?Vec3{.16,.27,.34}:Vec3{.09,.16,.22};line({double(i),.005,-24},{double(i),.005,24},c);line({-24,.005,double(i)},{24,.005,double(i)},c);}
    line({0,.02,0},{3,.02,0},{.95,.24,.25});line({0,0,0},{0,3,0},{.3,.9,.45});line({0,.02,0},{0,.02,3},{.25,.55,1});
    if(scene==9){
        for(auto i:editor.snapshot()){if(editor_selected&&*editor_selected==i.entity)i.color={1,.92,.32};draw_item(i);}
        return;
    }
    for(const auto& b:world.bodies()){
        Vec3 color=b.inverse_mass==0?Vec3{.28,.37,.48}:b.id%3==0?Vec3{.16,.76,.94}:b.id%3==1?Vec3{.97,.56,.20}:Vec3{.57,.48,.99};
        if(selected&&*selected==b.id)color={1,.92,.32};
        draw_item(render_body(b,color));
    }
    if(scene==5){
        auto p=arm.pose();const Vec3 metal{.2,.78,.95},joint{.98,.62,.18};
        draw_block({0,.25,0},{.9,.25,.9},{},{.23,.34,.48});
        draw_block({0,.85,0},{.44,.6,.44},Quat::axis_angle({0,1,0},-arm.angles().yaw),{.35,.45,.58});
        link(p.base,p.elbow,.20,metal);link(p.elbow,p.tip,.16,{.45,.49,.96});
        draw_ball(p.base,.31,joint);draw_ball(p.elbow,.26,joint);draw_ball(p.tip,.18,{.9,.9,.95});
        Vec3 direction=unit(p.tip-p.elbow),side=unit(cross(direction,{0,1,0}));if(length(side)<1e-8)side={1,0,0};
        for(double s:{-1.,1.})link(p.tip+side*(.22*s),p.tip+direction*.35+side*(.22*s),.07,{.8,.86,.92});
        draw_ball(arm_target,.14,arm.inverse(arm_target).reachable?Vec3{.3,1,.55}:Vec3{1,.3,.25});
        line(p.tip,arm_target,{.5,.95,.7});
    }
    if(scene==6){
        auto p=navigator.drive.pose;Quat q=Quat::axis_angle({0,1,0},-p.heading);
        draw_block(p.position+Vec3{0,.28,0},{.43,.23,.35},q,{.18,.72,.95});
        for(double s:{-1.,1.})draw_block(p.position+q.rotate({0,.24,s*.42}),{.27,.24,.10},q,{.15,.19,.25});
        draw_ball(p.position+Vec3{0,.65,0},.15,{1,.65,.2});draw_block(p.position+q.rotate({.36,.33,0}),{.1,.08,.12},q,{.8,.95,1});
        draw_ball(nav_goal+Vec3{0,.12,0},.15,{.32,1,.5});
        const auto& path=navigator.path();for(std::size_t i=1;i<path.size();++i)line(path[i-1]+Vec3{0,.055,0},path[i]+Vec3{0,.055,0},{.22,.92,.48});
        for(auto r:scan)line(p.position+Vec3{0,.65,0},r.end,r.hit?Vec3{.95,.55,.18}:Vec3{.17,.37,.48});
    }
    if(scene==10){
        draw_ball(depth_origin,.12,{.3,.9,1});
        for(const auto& r:depth_samples)if(r.hit){line(depth_origin,r.end,{.23,.62,.68});draw_ball(r.end,.025,{.2,1,.85});}
        draw_ball(physical_arm.tip(world),.08,{.9,.95,1});
    }
    if(scene==7||scene==10)for(const auto& j:world.joints()){
        auto a=world.anchor(j.a,j.anchor_a),b=world.anchor(j.b,j.anchor_b);line(a,b,{.25,.9,.65});draw_ball(a,.09,{1,.69,.2});
    }
    if(selected){const auto& b=world.body(*selected);draw_ball(b.position+b.orientation.rotate(selected_local),.065,{1,1,.4});}
}
void camera_uniforms(GLuint p){
    g.UseProgram(p);g.Uniform2f(g.GetUniformLocation(p,"viewport"),float(std::max(width,1)),float(std::max(height,1)));
    g.Uniform1f(g.GetUniformLocation(p,"yaw"),float(yaw*pi/180));g.Uniform1f(g.GetUniformLocation(p,"pitch"),float(pitch*pi/180));g.Uniform1f(g.GetUniformLocation(p,"distance"),float(distance));g.Uniform1f(g.GetUniformLocation(p,"focus"),float(focus_y));
}

// Native authoring sidebar. The editable sandbox uses Scene, while existing demos remain read-only.
constexpr int panel_width=290;
HWND frame{},viewport{},scene_combo{},entity_list{},profiler{},status_text{},edit_name{},edit_xyz[3]{},edit_scale[3]{},edit_mass{};
std::vector<EntityId> list_ids;
std::vector<HWND> editing_controls;
enum Control {C_SCENE=100,C_ENTITY,C_BOX,C_SPHERE,C_DELETE,C_APPLY,C_SAVE,C_LOAD,C_PLAY,C_RESET,C_UNDO,C_REDO};
void feedback(const char* s){if(status_text)SetWindowTextA(status_text,s);}
void set_num(HWND h,double n){char txt[64];std::snprintf(txt,sizeof(txt),"%.6g",n);SetWindowTextA(h,txt);}
double number(HWND h){char txt[128]{};GetWindowTextA(h,txt,sizeof(txt));std::size_t used=0;double n=std::stod(txt,&used);if(used!=std::strlen(txt)||!std::isfinite(n))throw std::invalid_argument("Invalid numeric value");return n;}
void sync_inspector(){
    if(!entity_list)return;
    if(!editor_selected){SetWindowTextA(edit_name,"");for(int i=0;i<3;++i){SetWindowTextA(edit_xyz[i],"");SetWindowTextA(edit_scale[i],"");}SetWindowTextA(edit_mass,"");return;}
    const auto& e=editor.entity(*editor_selected);auto t=editor.transform(e.id);
    SetWindowTextA(edit_name,e.name.c_str());
    for(int i=0;i<3;++i){set_num(edit_xyz[i],t.position[i]);set_num(edit_scale[i],t.scale[i]);}
    if(e.body)set_num(edit_mass,editor.physics().describe(*e.body).mass);else SetWindowTextA(edit_mass,"");
    for(std::size_t i=0;i<list_ids.size();++i)if(list_ids[i]==e.id)SendMessageA(entity_list,LB_SETCURSEL,i,0);
}
void refresh_editor(){
    if(!entity_list)return;
    SendMessageA(scene_combo,CB_SETCURSEL,scene-1,0);SendMessageA(entity_list,LB_RESETCONTENT,0,0);list_ids.clear();
    for(auto h:editing_controls)EnableWindow(h,scene==9);
    if(scene==9){for(auto item:editor.snapshot()){auto name=editor.entity(item.entity).name;SendMessageA(entity_list,LB_ADDSTRING,0,reinterpret_cast<LPARAM>(name.c_str()));list_ids.push_back(item.entity);}}
    else{for(const auto& b:world.bodies()){char name[80];std::snprintf(name,sizeof(name),"%s %u (%s)",b.shape==Shape::box?"Box":"Sphere",unsigned(b.id),b.inverse_mass>0?"dynamic":"static");SendMessageA(entity_list,LB_ADDSTRING,0,reinterpret_cast<LPARAM>(name));}}
    sync_inspector();
}
void new_entity(Shape shape){
    BodyDesc b;b.shape=shape;b.position={0,3+double(editor.snapshot().size()%5),0};b.restitution=.3;
    Scene next=editor;editor_selected=next.create_body(shape==Shape::box?"Box":"Sphere",b,shape==Shape::box?Vec3{.23,.72,.93}:Vec3{.98,.56,.24});history.commit(editor,std::move(next));paused=true;refresh_editor();feedback("Object created. Edit fields, then Apply.");
}
void apply_fields(){
    if(!editor_selected)return;
    Scene next=editor;const auto id=*editor_selected;char name[256]{};GetWindowTextA(edit_name,name,sizeof(name));
    auto t=next.transform(id);t.position={number(edit_xyz[0]),number(edit_xyz[1]),number(edit_xyz[2])};t.scale={number(edit_scale[0]),number(edit_scale[1]),number(edit_scale[2])};
    const auto& e=next.entity(id);
    if(e.shape==Shape::sphere)t.scale={t.scale.x,t.scale.x,t.scale.x};
    if(e.body){auto d=next.physics().describe(*e.body);d.position=t.position;d.radius=t.scale.x;d.half_extents=t.scale;d.mass=number(edit_mass);d.velocity={};d.angular_velocity={};next.replace_body(id,d);}
    else next.set_transform(id,t);
    next.rename(id,name);history.commit(editor,std::move(next));paused=true;refresh_editor();feedback("Changes applied; moving bodies paused.");
}
bool select_file(bool save,wchar_t* path,DWORD n){
    OPENFILENAMEW of{};of.lStructSize=sizeof(of);of.hwndOwner=frame;of.lpstrFilter=L"Aether scene (*.aether)\0*.aether\0All files\0*.*\0";
    of.lpstrFile=path;of.nMaxFile=n;of.lpstrDefExt=L"aether";of.Flags=OFN_PATHMUSTEXIST|OFN_NOCHANGEDIR|(save?OFN_OVERWRITEPROMPT:OFN_FILEMUSTEXIST);
    return save?GetSaveFileNameW(&of):GetOpenFileNameW(&of);
}
void file_action(bool save){
    wchar_t path[32768]{};if(!select_file(save,path,32768))return;
    if(save){std::ofstream out{std::filesystem::path(path)};if(!out)throw std::runtime_error("Cannot write file");editor.save(out);out.close();if(!out)throw std::runtime_error("Scene write failed");feedback("Scene saved.");}
    else{std::ifstream in{std::filesystem::path(path)};if(!in)throw std::runtime_error("Cannot read file");auto next=Scene::load(in);history.commit(editor,std::move(next));configure_editor();editor_selected.reset();paused=true;refresh_editor();feedback("Scene loaded.");}
}
HWND control(const char* cls,const char* text,DWORD style,int x,int y,int w,int h,int id=0){
    auto c=CreateWindowExA(0,cls,text,WS_CHILD|WS_VISIBLE|style,x,y,w,h,frame,reinterpret_cast<HMENU>(static_cast<INT_PTR>(id)),GetModuleHandleW(nullptr),nullptr);
    if(!c)throw std::runtime_error("sidebar control creation failed");
    SendMessageA(c,WM_SETFONT,reinterpret_cast<WPARAM>(GetStockObject(DEFAULT_GUI_FONT)),TRUE);return c;
}
void label(const char* text,int x,int y,int w=255){control("STATIC",text,0,x,y,w,20);}
void sidebar(){
    label("AETHER  /  STUDIO 0.9",16,12);
    label("Environment",16,39);
    scene_combo=control("COMBOBOX","",CBS_DROPDOWNLIST|WS_TABSTOP|WS_VSCROLL,16,60,256,240,C_SCENE);
    for(int i=1;i<=10;++i)SendMessageA(scene_combo,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(scene_names[i]));
    label("Scene objects",16,95);
    entity_list=control("LISTBOX","",LBS_NOTIFY|WS_BORDER|WS_VSCROLL|WS_TABSTOP,16,115,256,128,C_ENTITY);
    editing_controls.push_back(control("BUTTON","Add box",WS_TABSTOP,16,251,82,27,C_BOX));
    editing_controls.push_back(control("BUTTON","Add sphere",WS_TABSTOP,104,251,90,27,C_SPHERE));
    editing_controls.push_back(control("BUTTON","Delete",WS_TABSTOP,200,251,72,27,C_DELETE));
    label("Inspector: name",16,287);
    edit_name=control("EDIT","",WS_BORDER|ES_AUTOHSCROLL|WS_TABSTOP,16,307,256,24);editing_controls.push_back(edit_name);
    label("Position X / Y / Z (m)",16,339);
    label("Half-size X / Y / Z (m); sphere uses X",16,391);
    for(int i=0;i<3;++i){
        edit_xyz[i]=control("EDIT","",WS_BORDER|ES_AUTOHSCROLL|WS_TABSTOP,16+i*86,359,82,24);
        edit_scale[i]=control("EDIT","",WS_BORDER|ES_AUTOHSCROLL|WS_TABSTOP,16+i*86,411,82,24);
        editing_controls.push_back(edit_xyz[i]);editing_controls.push_back(edit_scale[i]);
    }
    label("Mass kg (0 = static)",16,443);
    edit_mass=control("EDIT","",WS_BORDER|ES_AUTOHSCROLL|WS_TABSTOP,16,463,104,24);editing_controls.push_back(edit_mass);
    editing_controls.push_back(control("BUTTON","Apply",BS_DEFPUSHBUTTON|WS_TABSTOP,128,463,144,25,C_APPLY));
    editing_controls.push_back(control("BUTTON","Save as...",WS_TABSTOP,16,498,124,28,C_SAVE));
    editing_controls.push_back(control("BUTTON","Load scene...",WS_TABSTOP,148,498,124,28,C_LOAD));
    control("BUTTON","Play / Pause",WS_TABSTOP,16,534,124,28,C_PLAY);
    control("BUTTON","Reset scene",WS_TABSTOP,148,534,124,28,C_RESET);
    editing_controls.push_back(control("BUTTON","Undo",WS_TABSTOP,16,568,124,25,C_UNDO));
    editing_controls.push_back(control("BUTTON","Redo",WS_TABSTOP,148,568,124,25,C_REDO));
    label("Profiler",16,600);
    profiler=control("STATIC","Waiting...",SS_LEFT,16,620,256,86);
    status_text=control("STATIC","Use scene 9 to edit objects.",SS_LEFT,16,710,256,50);
    refresh_editor();
}
LRESULT CALLBACK frame_proc(HWND h,UINT msg,WPARAM w,LPARAM l){
    switch(msg){
    case WM_CLOSE:running=false;return 0;
    case WM_SIZE:if(viewport)MoveWindow(viewport,panel_width,0,std::max(1,int(LOWORD(l))-panel_width),std::max(1,int(HIWORD(l))),TRUE);return 0;
    case WM_GETMINMAXINFO:{auto* m=reinterpret_cast<MINMAXINFO*>(l);m->ptMinTrackSize={900,845};return 0;}
    case WM_COMMAND:
        try{
            int id=LOWORD(w),code=HIWORD(w);
            if(id==C_SCENE&&code==CBN_SELCHANGE){change_scene(int(SendMessageA(scene_combo,CB_GETCURSEL,0,0))+1);refresh_editor();SetFocus(viewport);}
            if(id==C_ENTITY&&code==LBN_SELCHANGE){auto i=SendMessageA(entity_list,LB_GETCURSEL,0,0);if(scene==9&&i>=0&&std::size_t(i)<list_ids.size()){editor_selected=list_ids[i];paused=true;sync_inspector();}else if(scene!=9&&i>=0&&std::size_t(i)<world.bodies().size())selected=world.bodies()[i].id;}
            if(id==C_BOX&&scene==9)new_entity(Shape::box);
            if(id==C_SPHERE&&scene==9)new_entity(Shape::sphere);
            if(id==C_DELETE&&scene==9&&editor_selected){Scene next=editor;next.destroy(*editor_selected);history.commit(editor,std::move(next));editor_selected.reset();refresh_editor();feedback("Object and attached joints removed.");}
            if(id==C_APPLY&&scene==9)apply_fields();
            if(scene==9&&(id==C_UNDO||id==C_REDO)){bool changed=id==C_UNDO?history.undo(editor):history.redo(editor);configure_editor();editor_selected.reset();paused=true;refresh_editor();feedback(changed?"History restored.":"No history available.");}
            if(id==C_SAVE&&scene==9)file_action(true);
            if(id==C_LOAD&&scene==9)file_action(false);
            if(id==C_PLAY){paused=!paused;SetFocus(viewport);}
            if(id==C_RESET){reset();refresh_editor();SetFocus(viewport);}
        }catch(const std::exception& e){feedback(e.what());}
        return 0;
    }
    return DefWindowProcW(h,msg,w,l);
}

}
int main(int argc,char** argv){
 try{
    bool smoke=false,use_cuda=false;for(int i=1;i<argc;++i){auto arg=std::string_view(argv[i]);if(arg=="--smoke")smoke=true;else if(arg=="--cuda")use_cuda=true;else if(arg=="--warm-start")solver_options.warm_start=true;else if(arg=="--workers"&&i+1<argc){std::string value=argv[++i];std::size_t parsed=0;int n=std::stoi(value,&parsed);if(n<1||n>32||parsed!=value.size())throw std::runtime_error("workers must be 1..32");solver_options.narrowphase_workers=static_cast<unsigned>(n);}else throw std::runtime_error("usage: aether_studio [--cuda] [--warm-start] [--workers 1..32] [--smoke]");}
    world.set_solver_options(solver_options);
    if(smoke)particle_count=4096;
    if(use_cuda){
#ifdef AETHER_WITH_CUDA
        try{auto cuda=std::make_shared<CudaBroadphase>();accelerator=std::make_shared<SafeBroadphase>([cuda](const auto& b){return cuda->candidates(b);});backend="CUDA verified";world.set_broadphase([p=accelerator](const auto& b){return (*p)(b);});std::printf("CUDA broadphase: %s\n",cuda->device_name().c_str());}
        catch(const std::exception& e){backend="CPU fallback";std::fprintf(stderr,"CUDA unavailable: %s\n",e.what());}
#else
        backend="CPU (CUDA not built)";
#endif
    }
    if(smoke&&use_cuda&&!accelerator)throw std::runtime_error("requested CUDA smoke but CUDA backend unavailable");
    WNDCLASSW wc{};wc.style=CS_OWNDC;wc.lpfnWndProc=proc;wc.hInstance=GetModuleHandleW(nullptr);wc.lpszClassName=L"AetherStudio";wc.hCursor=LoadCursor(nullptr,IDC_ARROW);
    if(!RegisterClassW(&wc))throw std::runtime_error("RegisterClass");
    WNDCLASSW fw{};fw.lpfnWndProc=frame_proc;fw.hInstance=wc.hInstance;fw.lpszClassName=L"AetherFrame";fw.hbrBackground=reinterpret_cast<HBRUSH>(COLOR_BTNFACE+1);fw.hCursor=wc.hCursor;
    if(!RegisterClassW(&fw))throw std::runtime_error("Register frame");
    frame=CreateWindowW(fw.lpszClassName,L"Aether Studio v0.9",WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN|(smoke?0:WS_VISIBLE),CW_USEDEFAULT,CW_USEDEFAULT,1400,850,nullptr,nullptr,wc.hInstance,nullptr);
    if(!frame)throw std::runtime_error("Create frame");
    RECT client{};GetClientRect(frame,&client);
    HWND win=CreateWindowW(wc.lpszClassName,L"Viewport",WS_CHILD|WS_VISIBLE,panel_width,0,client.right-panel_width,client.bottom,frame,nullptr,wc.hInstance,nullptr);
    viewport=win;
    if(!win)throw std::runtime_error("CreateWindow");
    HDC dc=GetDC(win);PIXELFORMATDESCRIPTOR pf{};pf.nSize=sizeof(pf);pf.nVersion=1;pf.dwFlags=PFD_DRAW_TO_WINDOW|PFD_SUPPORT_OPENGL|PFD_DOUBLEBUFFER;pf.iPixelType=PFD_TYPE_RGBA;pf.cColorBits=32;pf.cDepthBits=24;
    auto fmt=ChoosePixelFormat(dc,&pf);if(!fmt||!SetPixelFormat(dc,fmt,&pf))throw std::runtime_error("pixel format");
    HGLRC temp=wglCreateContext(dc);if(!temp||!wglMakeCurrent(dc,temp))throw std::runtime_error("bootstrap GL");
    auto create=glproc<PFNWGLCREATECONTEXTATTRIBSARBPROC>("wglCreateContextAttribsARB");
    int attrs[]={WGL_CONTEXT_MAJOR_VERSION_ARB,4,WGL_CONTEXT_MINOR_VERSION_ARB,3,WGL_CONTEXT_PROFILE_MASK_ARB,WGL_CONTEXT_CORE_PROFILE_BIT_ARB,0};
    HGLRC ctx=create(dc,nullptr,attrs);if(!ctx)throw std::runtime_error("OpenGL 4.3 core context unavailable");
    wglMakeCurrent(nullptr,nullptr);wglDeleteContext(temp);if(!wglMakeCurrent(dc,ctx))throw std::runtime_error("core context");g.load();
    std::printf("Aether Studio | %s | %s\n",reinterpret_cast<const char*>(glGetString(GL_RENDERER)),reinterpret_cast<const char*>(glGetString(GL_VERSION)));
    GLuint comp=program({shader(GL_COMPUTE_SHADER,compute)}),particles=program({shader(GL_VERTEX_SHADER,vertex),shader(GL_FRAGMENT_SHADER,fragment)});
    GLuint solids=program({shader(GL_VERTEX_SHADER,solid_vertex),shader(GL_FRAGMENT_SHADER,solid_fragment)}),lin=program({shader(GL_VERTEX_SHADER,line_vertex),shader(GL_FRAGMENT_SHADER,line_fragment)});
    GLuint buffers[3]{},vao{};g.GenBuffers(3,buffers);g.GenVertexArrays(1,&vao);g.BindVertexArray(vao);
    auto upload=[&](int i,const void* p,std::size_t size,GLenum use){g.BindBuffer(GL_SHADER_STORAGE_BUFFER,buffers[i]);g.BufferData(GL_SHADER_STORAGE_BUFFER,size,p,use);g.BindBufferBase(GL_SHADER_STORAGE_BUFFER,i,buffers[i]);};
    auto init=[&](){auto data=make_particles(particle_count);upload(0,data.data(),data.size()*sizeof(Particle),GL_DYNAMIC_COPY);particle_reset=false;};
    auto advance=[&](){g.UseProgram(comp);g.Uniform1ui(g.GetUniformLocation(comp,"count"),particle_count);g.Uniform1f(g.GetUniformLocation(comp,"dt"),1.f/120);g.DispatchCompute((particle_count+255)/256,1,1);g.MemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);};
    sidebar();reset();refresh_editor();if(!smoke)SetFocus(viewport);auto last=std::chrono::steady_clock::now();double report=0,physics_ms=0;unsigned frames=0,total=0,steps=0;
    while(running){
        MSG msg;while(PeekMessageW(&msg,nullptr,0,0,PM_REMOVE)){TranslateMessage(&msg);DispatchMessageW(&msg);}if(!running)break;
        auto now=std::chrono::steady_clock::now();double dt=std::chrono::duration<double>(now-last).count();last=now;report+=dt;
                if(smoke&&total%20==0){
            change_scene(1+int(total/20));
            if(scene==9){auto count=editor.snapshot().size();SendMessageA(frame,WM_COMMAND,C_BOX,0);if(editor.snapshot().size()!=count+1)throw std::runtime_error("editor add smoke");
                SetWindowTextA(edit_xyz[0],"2.5");SendMessageA(frame,WM_COMMAND,C_APPLY,0);if(std::abs(editor.transform(*editor_selected).position.x-2.5)>1e-6)throw std::runtime_error("editor apply smoke");
                SendMessageA(frame,WM_COMMAND,C_DELETE,0);if(editor.snapshot().size()!=count)throw std::runtime_error("editor delete smoke");SendMessageA(frame,WM_COMMAND,C_UNDO,0);if(editor.snapshot().size()!=count+1)throw std::runtime_error("editor undo smoke");SendMessageA(frame,WM_COMMAND,C_REDO,0);if(editor.snapshot().size()!=count)throw std::runtime_error("editor redo smoke");}
        }
        if(scene==8&&particle_reset)init();
        auto start=std::chrono::steady_clock::now();
        auto step=[&](double h){if(scene==8)advance();else simulation_step(h);++steps;};
        if(smoke){step(1./120);step(1./120);}else if(!paused)clock120.advance(dt,step);
        if(single_step){step(1./120);single_step=false;}
        physics_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        if(GetAsyncKeyState(VK_LEFT)&0x8000)yaw-=dt*65;
        if(GetAsyncKeyState(VK_RIGHT)&0x8000)yaw+=dt*65;
        if(GetAsyncKeyState(VK_UP)&0x8000)pitch=std::min(85.,pitch+dt*50);
        if(GetAsyncKeyState(VK_DOWN)&0x8000)pitch=std::max(-5.,pitch-dt*50);
        if(scene==5){double v=std::min(dt,.05)*3; if(GetAsyncKeyState('A')&0x8000)arm_target.x-=v;if(GetAsyncKeyState('D')&0x8000)arm_target.x+=v;if(GetAsyncKeyState('W')&0x8000)arm_target.z-=v;if(GetAsyncKeyState('S')&0x8000)arm_target.z+=v;if(GetAsyncKeyState('Q')&0x8000)arm_target.y-=v;if(GetAsyncKeyState('E')&0x8000)arm_target.y+=v;arm_target.x=std::clamp(arm_target.x,-6.,6.);arm_target.z=std::clamp(arm_target.z,-6.,6.);arm_target.y=std::clamp(arm_target.y,.3,6.5);}
        if(scene==10&&!smoke){double v=std::min(dt,.05)*1.4;if(GetAsyncKeyState('A')&0x8000)shoulder_target-=v;if(GetAsyncKeyState('D')&0x8000)shoulder_target+=v;if(GetAsyncKeyState('Q')&0x8000)elbow_target-=v;if(GetAsyncKeyState('E')&0x8000)elbow_target+=v;shoulder_target=std::clamp(shoulder_target,-1.35,1.35);elbow_target=std::clamp(elbow_target,-2.2,2.2);physical_arm.target(world,shoulder_target,elbow_target);}
        glViewport(0,0,std::max(width,1),std::max(height,1));glClearColor(.018f,.028f,.05f,1);glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        if(scene==8){
            glDisable(GL_DEPTH_TEST);glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE);camera_uniforms(particles);g.DrawArraysInstanced(GL_TRIANGLES,0,6,particle_count);glDisable(GL_BLEND);
        }else{
            glEnable(GL_DEPTH_TEST);glDisable(GL_BLEND);build_scene_batches();camera_uniforms(solids);
            if(!cubes.empty()){upload(1,cubes.data(),cubes.size()*sizeof(Instance),GL_STREAM_DRAW);g.Uniform1ui(g.GetUniformLocation(solids,"kind"),0);g.DrawArraysInstanced(GL_TRIANGLES,0,36,static_cast<GLsizei>(cubes.size()));}
            if(!spheres.empty()){upload(1,spheres.data(),spheres.size()*sizeof(Instance),GL_STREAM_DRAW);g.Uniform1ui(g.GetUniformLocation(solids,"kind"),1);g.DrawArraysInstanced(GL_TRIANGLES,0,1728,static_cast<GLsizei>(spheres.size()));}
            if(!lines.empty()){camera_uniforms(lin);upload(2,lines.data(),lines.size()*sizeof(LineVert),GL_STREAM_DRAW);glDrawArrays(GL_LINES,0,static_cast<GLsizei>(lines.size()));}
        }
        if(!SwapBuffers(dc))throw std::runtime_error("SwapBuffers");
        ++frames;++total;
        if(smoke&&total>=200){glFinish();if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("GL smoke error");if(scene!=10||world.joints().size()!=2||!finite(physical_arm.tip(world))||depth_samples.size()!=96)throw std::runtime_error("physical arm smoke");std::puts("PASS unified OpenGL core viewer: 10 scenes / 200 frames + editor add/apply/delete/undo/redo");if(accelerator){auto r=accelerator->report();std::printf("CUDA verified=%zu fallback=%zu\n",r.verified,r.fallbacks);if(!r.verified||r.fallbacks)throw std::runtime_error("CUDA smoke failed");}break;}
        if(report>.4){
            char title[400];double fps=frames/report;
            if(scene==8)std::snprintf(title,sizeof(title),"Aether Studio v0.9 | GPU Lab | %u particles | %.0f FPS | F1/F2/F3 count | 1-9, 0 scenes | SPACE pause",particle_count,fps);
            else if(scene==5)std::snprintf(title,sizeof(title),"Aether Studio v0.9 | Robot Arm | error %.3f m | %.0f FPS | WASD Q/E target | click target | 1-9, 0 scenes",length(arm.pose().tip-arm_target),fps);
            else if(scene==6)std::snprintf(title,sizeof(title),"Aether Studio v0.9 | A* + LiDAR | %s | waypoint %zu/%zu | %.0f FPS | click goal | 1-9, 0 scenes",navigator.arrived()?"ARRIVED":navigator.blocked()?"NO ROUTE":"NAVIGATING",navigator.waypoint(),navigator.path().size(),fps);
            else std::snprintf(title,sizeof(title),"Aether Studio v0.9 | %s | %zu bodies | %zu joints | %.0f FPS | %.3f ms/step | 1-9, 0 scenes | click+F impulse | Space pause | R reset",scene_names[scene],world.bodies().size(),world.joints().size(),fps,steps?physics_ms/steps:0);
            if(scene==10)std::snprintf(title,sizeof(title),"Aether Studio v0.9 | Physical arm | shoulder %.2f / %.2f | elbow %.2f / %.2f rad | A/D Q/E | %.0f FPS",world.hinge_angle(physical_arm.shoulder),shoulder_target,world.hinge_angle(physical_arm.elbow),elbow_target,fps);
            if(scene==9)std::snprintf(title,sizeof(title),"Aether Studio v0.9 | Editable Scene | %zu entities | %.0f FPS",editor.snapshot().size(),fps);
            SetWindowTextA(frame,title);
            const World& pw=scene==9?editor.physics():world;auto st=pw.stats();char profile[256];
            std::snprintf(profile,sizeof(profile),"FPS %.1f  |  host %.3f ms/step\r\nBodies %zu  |  Pairs %zu\r\nContacts %zu  |  Joints %zu\r\n%s | fallback %zu\r\nWarm %zu | CPU jobs %zu",fps,steps?physics_ms/steps:0,pw.bodies().size(),st.candidates,st.contacts+st.ground_contacts,pw.joints().size(),backend.c_str(),accelerator?accelerator->report().fallbacks:0,st.warm_started,st.narrowphase_workers);
            SetWindowTextA(profiler,profile);report=0;frames=0;steps=0;physics_ms=0;
        }
        Sleep(1);
    }
    g.DeleteBuffers(3,buffers);g.DeleteVertexArrays(1,&vao);for(GLuint p:{comp,particles,solids,lin})g.DeleteProgram(p);wglMakeCurrent(nullptr,nullptr);wglDeleteContext(ctx);ReleaseDC(win,dc);DestroyWindow(frame);return 0;
 }catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 1;}
}
