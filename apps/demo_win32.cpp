#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <windowsx.h>
#include <GL/gl.h>
#include "aether/world.hpp"
#include "aether/robotics.hpp"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <algorithm>
#include <string_view>
using namespace aether;
namespace {
constexpr double pi=3.141592653589793;
World world;
FixedClock clock120;
std::mt19937 rng(42);
std::uniform_real_distribution<double> rand01(0,1);
bool running=true,paused=false;int width=1200,height=800,scene=5;
double yaw=32,pitch=27,distance=18,focus_y=2.5;
std::optional<BodyId> selected;
Vec3 selected_local{},pick_dir{};
const char* scene_names[]={"","Sphere Lab","Block Tower","Domino Run","Ramp Lab","Robot Arm IK","Mobile Robot A* + LiDAR","Joint & Spring Lab"};
robotics::Arm arm;
Vec3 arm_target{2.8,3.2,1.3};
robotics::Navigator navigator;
robotics::Grid grid(40,40,.5,{-10,0,-10});
std::vector<robotics::ScanRay> scan;
Vec3 nav_goal{7,0,7};
int scan_tick=0;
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
    world.clear();clock120.reset();rng.seed(42);selected.reset();scan.clear();scan_tick=0;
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
    world.step(dt);
    if(scene==5)arm.track(arm_target,dt);
    if(scene==6){
        navigator.update(grid,dt);
        if(++scan_tick>=12){scan=navigator.drive.scan(world);scan_tick=0;}
    }
}
void change_scene(int next){scene=next;paused=false;reset();}
Vec3 camera_to_world(Vec3 v){
    return Quat::axis_angle({0,1,0},-yaw*pi/180).rotate(Quat::axis_angle({1,0,0},-pitch*pi/180).rotate(v));
}
void pick(int x,int y){
    double h=std::max(1,height),w=std::max(1,width),t=std::tan(45*pi/360);
    Vec3 origin=camera_to_world({0,focus_y,distance});
    pick_dir=unit(camera_to_world({(2*x/w-1)*t*w/h,(1-2*y/h)*t,-1}));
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
        case WM_LBUTTONDOWN:pick(GET_X_LPARAM(l),GET_Y_LPARAM(l));return 0;
        case WM_KEYDOWN:
            if(w==VK_ESCAPE)running=false;
            if(!(l&(1L<<30))){
                if(w==VK_SPACE)paused=!paused;
                if(w>='1'&&w<='7')change_scene(int(w-'0'));
                if(w=='R')reset();
                if(scene!=5&&scene!=6&&w=='N'&&world.bodies().size()<1000)spawn(12);
                if(scene!=5&&scene!=6&&w=='B'&&world.bodies().size()<1000)spawn(8,true);
                if(scene!=5&&scene!=6&&w=='L'&&world.bodies().size()<1000)launch();
                if(w=='F'&&selected){const auto& b=world.body(*selected);world.apply_impulse(*selected,pick_dir*5,b.position+b.orientation.rotate(selected_local));}
                if(w=='T'&&paused)simulation_step(1./120);
            }
            return 0;
        case WM_MOUSEWHEEL:distance=std::clamp(distance-GET_WHEEL_DELTA_WPARAM(w)/120.0*1.5,5.,80.);return 0;
    }
    return DefWindowProcW(h,msg,w,l);
}
void sphere(double r){
    for(int j=0;j<12;++j){
        double a=-pi/2+pi*j/12,b=-pi/2+pi*(j+1)/12;
        glBegin(GL_QUAD_STRIP);
        for(int i=0;i<=24;++i){
            double t=2*pi*i/24;
            for(double p:{a,b}){
                double x=std::cos(p)*std::cos(t),y=std::sin(p),z=std::cos(p)*std::sin(t);
                glNormal3d(x,y,z);glVertex3d(x*r,y*r,z*r);
            }
        }
        glEnd();
    }
}
void cube(Vec3 h){
    const Vec3 vertices[]={{-h.x,-h.y,-h.z},{h.x,-h.y,-h.z},{h.x,h.y,-h.z},{-h.x,h.y,-h.z},{-h.x,-h.y,h.z},{h.x,-h.y,h.z},{h.x,h.y,h.z},{-h.x,h.y,h.z}};
    const int faces[6][4]={{0,3,2,1},{4,5,6,7},{0,4,7,3},{1,2,6,5},{0,1,5,4},{3,7,6,2}};
    const Vec3 normals[]={{0,0,-1},{0,0,1},{-1,0,0},{1,0,0},{0,-1,0},{0,1,0}};
    glBegin(GL_QUADS);
    for(int i=0;i<6;++i){auto n=normals[i];glNormal3d(n.x,n.y,n.z);for(auto index:faces[i]){auto v=vertices[index];glVertex3d(v.x,v.y,v.z);}}
    glEnd();
}
void orient(Quat q){
    Vec3 x=q.rotate({1,0,0}),y=q.rotate({0,1,0}),z=q.rotate({0,0,1});
    double m[]={x.x,x.y,x.z,0,y.x,y.y,y.z,0,z.x,z.y,z.z,0,0,0,0,1};glMultMatrixd(m);
}
void shape(const Body& b){if(b.shape==Shape::sphere)sphere(b.radius);else cube(b.half_extents);}
void draw_block(Vec3 p,Vec3 h,Quat q,Vec3 c){
    glPushMatrix();glTranslated(p.x,p.y,p.z);orient(q);glColor3d(c.x,c.y,c.z);cube(h);glPopMatrix();
}
void draw_ball(Vec3 p,double r,Vec3 c){
    glPushMatrix();glTranslated(p.x,p.y,p.z);glColor3d(c.x,c.y,c.z);sphere(r);glPopMatrix();
}
void link(Vec3 a,Vec3 b,double radius,Vec3 color){
    Vec3 n=unit(b-a),up{0,1,0},ax=cross(up,n);double angle=std::acos(std::clamp(dot(up,n),-1.,1.));
    if(length(ax)<1e-8)ax={1,0,0};
    draw_block((a+b)*.5,{radius,length(b-a)/2,radius},Quat::axis_angle(ax,angle),color);
}
void robotics_overlay(){
    if(scene==5){
        auto p=arm.pose();const Vec3 metal{.2,.78,.95},joint{.98,.62,.18};
        draw_block({0,.25,0},{.9,.25,.9},{},{.23,.34,.48});
        draw_block({0,.85,0},{.44,.6,.44},Quat::axis_angle({0,1,0},-arm.angles().yaw),{.35,.45,.58});
        link(p.base,p.elbow,.20,metal);link(p.elbow,p.tip,.16,{.45,.49,.96});
        draw_ball(p.base,.31,joint);draw_ball(p.elbow,.26,joint);draw_ball(p.tip,.18,{.9,.9,.95});
        Vec3 direction=unit(p.tip-p.elbow),side=unit(cross(direction,{0,1,0}));if(length(side)<1e-8)side={1,0,0};
        for(double s:{-1.,1.})link(p.tip+side*(.22*s),p.tip+direction*.35+side*(.22*s),.07,{.8,.86,.92});
        bool reachable=arm.inverse(arm_target).reachable;
        draw_ball(arm_target,.14,reachable?Vec3{.3,1,.55}:Vec3{1,.3,.25});
        glDisable(GL_LIGHTING);glColor3f(.5f,.95f,.7f);glBegin(GL_LINES);glVertex3d(p.tip.x,p.tip.y,p.tip.z);glVertex3d(arm_target.x,arm_target.y,arm_target.z);glEnd();glEnable(GL_LIGHTING);
    }
    if(scene==6){
        auto p=navigator.drive.pose;Quat q=Quat::axis_angle({0,1,0},-p.heading);
        draw_block(p.position+Vec3{0,.28,0},{.43,.23,.35},q,{.18,.72,.95});
        for(double s:{-1.,1.})draw_block(p.position+q.rotate({0,.24,s*.42}),{.27,.24,.10},q,{.15,.19,.25});
        draw_ball(p.position+Vec3{0,.65,0},.15,{1,.65,.2});
        draw_block(p.position+q.rotate({.36,.33,0}),{.1,.08,.12},q,{.8,.95,1});
        draw_ball(nav_goal+Vec3{0,.12,0},.15,{.32,1,.5});
        glDisable(GL_LIGHTING);glLineWidth(2);glColor3f(.22f,.92f,.48f);glBegin(GL_LINE_STRIP);
        for(auto v:navigator.path())glVertex3d(v.x,.055,v.z);
        glEnd();glLineWidth(1);
        glBegin(GL_LINES);
        for(auto r:scan){if(r.hit)glColor3f(.95f,.55f,.18f);else glColor3f(.17f,.37f,.48f);
            glVertex3d(p.position.x,.65,p.position.z);glVertex3d(r.end.x,r.end.y,r.end.z);}
        glEnd();glEnable(GL_LIGHTING);
    }
    if(scene==7){
        glDisable(GL_LIGHTING);glLineWidth(3);glBegin(GL_LINES);
        for(const auto& j:world.joints()){
            auto a=world.anchor(j.a,j.anchor_a),b=world.anchor(j.b,j.anchor_b);
            glColor3f(.25f,.9f,.65f);glVertex3d(a.x,a.y,a.z);glVertex3d(b.x,b.y,b.z);
        }
        glEnd();glLineWidth(1);glEnable(GL_LIGHTING);
        for(const auto& j:world.joints())draw_ball(world.anchor(j.a,j.anchor_a),.09,{1,.69,.2});
    }
}
void render(){
    int h=std::max(height,1),w=std::max(width,1);
    glViewport(0,0,w,h);glClearColor(.025f,.04f,.065f,1);glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    glMatrixMode(GL_PROJECTION);glLoadIdentity();double top=.1*std::tan(45*pi/360),right=top*w/h;
    glFrustum(-right,right,-top,top,.1,200);
    glMatrixMode(GL_MODELVIEW);glLoadIdentity();glTranslated(0,-focus_y,-distance);glRotated(pitch,1,0,0);glRotated(yaw,0,1,0);
    glEnable(GL_DEPTH_TEST);glDisable(GL_LIGHTING);
    glColor3f(.045f,.075f,.10f);glBegin(GL_QUADS);glVertex3d(-24,-.015,-24);glVertex3d(-24,-.015,24);glVertex3d(24,-.015,24);glVertex3d(24,-.015,-24);glEnd();
    glColor3f(.12f,.24f,.34f);
    glBegin(GL_LINES);
    for(int i=-24;i<=24;++i){glVertex3d(i,0,-24);glVertex3d(i,0,24);glVertex3d(-24,0,i);glVertex3d(24,0,i);}
    glEnd();
    glBegin(GL_LINES);
    glColor3f(.95f,.24f,.25f);glVertex3d(0,.01,0);glVertex3d(3,.01,0);
    glColor3f(.3f,.9f,.45f);glVertex3d(0,0,0);glVertex3d(0,3,0);
    glColor3f(.25f,.55f,1);glVertex3d(0,.01,0);glVertex3d(0,.01,3);
    glEnd();
    GLfloat light[]={-5,12,7,1},ambient[]={.20f,.22f,.28f,1},diffuse[]={.85f,.91f,1,1};
    glLightfv(GL_LIGHT0,GL_POSITION,light);glLightfv(GL_LIGHT0,GL_AMBIENT,ambient);glLightfv(GL_LIGHT0,GL_DIFFUSE,diffuse);
    glEnable(GL_LIGHTING);glEnable(GL_LIGHT0);glEnable(GL_COLOR_MATERIAL);glEnable(GL_NORMALIZE);
    for(const auto& b:world.bodies()){
        glPushMatrix();glTranslated(b.position.x,b.position.y,b.position.z);orient(b.orientation);
        if(b.inverse_mass==0)glColor3f(.28f,.37f,.48f);
        else if(selected&&*selected==b.id)glColor3f(1,.92f,.32f);
        else if(b.id%3==0)glColor3f(.16f,.76f,.94f);
        else if(b.id%3==1)glColor3f(.97f,.56f,.20f);
        else glColor3f(.57f,.48f,.99f);
        shape(b);
        if(b.shape==Shape::box){
            glDisable(GL_LIGHTING);glColor3f(.10f,.14f,.19f);glPolygonMode(GL_FRONT_AND_BACK,GL_LINE);glEnable(GL_POLYGON_OFFSET_LINE);glPolygonOffset(-1,-1);shape(b);glDisable(GL_POLYGON_OFFSET_LINE);glPolygonMode(GL_FRONT_AND_BACK,GL_FILL);glEnable(GL_LIGHTING);
        }
        glPopMatrix();
    }
    if(selected){
        const auto& b=world.body(*selected);Vec3 p=b.position+b.orientation.rotate(selected_local);
        glDisable(GL_LIGHTING);glColor3f(1,1,.4f);glPointSize(8);glBegin(GL_POINTS);glVertex3d(p.x,p.y,p.z);glEnd();glPointSize(1);
    }
    robotics_overlay();
    // Crosshair makes center launch direction visible.
    glDisable(GL_LIGHTING);glDisable(GL_DEPTH_TEST);glMatrixMode(GL_PROJECTION);glPushMatrix();glLoadIdentity();glOrtho(0,w,h,0,-1,1);glMatrixMode(GL_MODELVIEW);glPushMatrix();glLoadIdentity();
    glColor3f(.5f,.8f,.9f);glBegin(GL_LINES);glVertex2d(w/2.-6,h/2.);glVertex2d(w/2.+6,h/2.);glVertex2d(w/2.,h/2.-6);glVertex2d(w/2.,h/2.+6);glEnd();
    glPopMatrix();glMatrixMode(GL_PROJECTION);glPopMatrix();glMatrixMode(GL_MODELVIEW);glEnable(GL_DEPTH_TEST);
}
}
int main(int argc,char** argv){
    const bool smoke=argc>1&&std::string_view(argv[1])=="--smoke";
    HINSTANCE instance=GetModuleHandleW(nullptr);
    WNDCLASSW wc{};wc.style=CS_OWNDC;wc.lpfnWndProc=proc;wc.hInstance=instance;wc.hCursor=LoadCursor(nullptr,IDC_ARROW);wc.lpszClassName=L"AetherEngineDemo";
    if(!RegisterClassW(&wc))return 1;
    HWND win=CreateWindowW(wc.lpszClassName,L"Aether v0.3",WS_OVERLAPPEDWINDOW|(smoke?0:WS_VISIBLE),CW_USEDEFAULT,CW_USEDEFAULT,width,height,nullptr,nullptr,instance,nullptr);
    if(!win)return 2;
    HDC dc=GetDC(win);PIXELFORMATDESCRIPTOR pfd{};pfd.nSize=sizeof(pfd);pfd.nVersion=1;pfd.dwFlags=PFD_DRAW_TO_WINDOW|PFD_SUPPORT_OPENGL|PFD_DOUBLEBUFFER;pfd.iPixelType=PFD_TYPE_RGBA;pfd.cColorBits=32;pfd.cDepthBits=24;
    int pf=ChoosePixelFormat(dc,&pfd);if(!pf||!SetPixelFormat(dc,pf,&pfd))return 3;
    HGLRC context=wglCreateContext(dc);if(!context||!wglMakeCurrent(dc,context))return 4;
    std::printf("OpenGL renderer: %s\nOpenGL version: %s\n",reinterpret_cast<const char*>(glGetString(GL_RENDERER)),reinterpret_cast<const char*>(glGetString(GL_VERSION)));
    reset();auto last=std::chrono::steady_clock::now();double title_time=0,physics_ms=0;unsigned frames=0,total_frames=0,steps=0;
    while(running){
        MSG msg;while(PeekMessageW(&msg,nullptr,0,0,PM_REMOVE)){if(msg.message==WM_QUIT)running=false;TranslateMessage(&msg);DispatchMessageW(&msg);}
        if(!running)break;
        auto now=std::chrono::steady_clock::now();double dt=std::chrono::duration<double>(now-last).count();last=now;
        auto p0=std::chrono::steady_clock::now();
        if(smoke){if(total_frames%30==0)change_scene(1+int(total_frames/30));simulation_step(1./120);simulation_step(1./120);steps+=2;}
        else if(!paused)steps+=clock120.advance(dt,[](double s){simulation_step(s);});
        physics_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-p0).count();
        if(GetAsyncKeyState(VK_LEFT)&0x8000)yaw-=dt*65;
        if(GetAsyncKeyState(VK_RIGHT)&0x8000)yaw+=dt*65;
        if(GetAsyncKeyState(VK_UP)&0x8000)pitch=std::min(80.,pitch+dt*50);
        if(GetAsyncKeyState(VK_DOWN)&0x8000)pitch=std::max(0.,pitch-dt*50);
        if(scene==5){
            double motion=std::min(dt,.05)*3;
            if(GetAsyncKeyState('A')&0x8000)arm_target.x-=motion;
            if(GetAsyncKeyState('D')&0x8000)arm_target.x+=motion;
            if(GetAsyncKeyState('W')&0x8000)arm_target.z-=motion;
            if(GetAsyncKeyState('S')&0x8000)arm_target.z+=motion;
            if(GetAsyncKeyState('Q')&0x8000)arm_target.y-=motion;
            if(GetAsyncKeyState('E')&0x8000)arm_target.y+=motion;
            arm_target.x=std::clamp(arm_target.x,-6.,6.);arm_target.z=std::clamp(arm_target.z,-6.,6.);arm_target.y=std::clamp(arm_target.y,.3,6.5);
        }
        render();if(!SwapBuffers(dc))return 5;++frames;++total_frames;title_time+=dt;
        if(smoke&&total_frames>=210){if(glGetError()!=GL_NO_ERROR)return 6;std::puts("PASS OpenGL smoke: all seven scenes / 210 frames");break;}
        if(title_time>.35){
            char title[512];
            if(scene==5)std::snprintf(title,sizeof(title),"Aether v0.3 | %s | %s | tip error %.3f m | %.0f FPS | WASD move target, Q/E height, click target | 1-7 scenes | Space pause | R reset",scene_names[scene],arm.inverse(arm_target).reachable?"REACHABLE":"OUT OF RANGE",length(arm.pose().tip-arm_target),frames/title_time);
            else if(scene==6)std::snprintf(title,sizeof(title),"Aether v0.3 | %s | %s | waypoint %zu/%zu | %zu LiDAR rays | %.0f FPS | Click ground: new goal | 1-7 scenes | R reset",scene_names[scene],navigator.arrived()?"ARRIVED":navigator.blocked()?"NO ROUTE":"NAVIGATING",navigator.waypoint(),navigator.path().size(),scan.size(),frames/title_time);
            else std::snprintf(title,sizeof(title),"Aether v0.3 | %s | %s | %zu bodies, %zu joints | %.0f FPS | %.3f ms/step | 1-7 scenes | Click + F impulse | Space pause | R reset | arrows/wheel",scene_names[scene],paused?"PAUSED":"RUNNING",world.bodies().size(),world.joints().size(),frames/title_time,steps?physics_ms/steps:0);
            SetWindowTextA(win,title);title_time=0;frames=0;steps=0;physics_ms=0;
        }
        Sleep(1);
    }
    wglMakeCurrent(nullptr,nullptr);wglDeleteContext(context);ReleaseDC(win,dc);DestroyWindow(win);return 0;
}
