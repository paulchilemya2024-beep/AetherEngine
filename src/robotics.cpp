#include "aether/robotics.hpp"
#include <queue>
#include <limits>
#include <stdexcept>
namespace aether::robotics {
namespace {constexpr double pi=3.141592653589793;double wrap(double a){return std::remainder(a,2*pi);}double move_angle(double a,double b,double amount){return wrap(a+std::clamp(wrap(b-a),-amount,amount));}
void validate_dt(double dt){if(!std::isfinite(dt)||dt<=0||dt>.1)throw std::invalid_argument("invalid robotics timestep");}}
Arm::Arm(Vec3 base,double first,double second):base_(base),first_(first),second_(second){
    if(!finite(base)||!std::isfinite(first)||!std::isfinite(second)||first<=0||second<=0)throw std::invalid_argument("invalid arm geometry");
}
ArmPose Arm::forward(ArmAngles a)const{
    Vec3 radial{std::cos(a.yaw),0,std::sin(a.yaw)};
    Vec3 elbow=base_+radial*(first_*std::cos(a.shoulder))+Vec3{0,first_*std::sin(a.shoulder),0};
    double sum=a.shoulder+a.elbow;
    return {base_,elbow,elbow+radial*(second_*std::cos(sum))+Vec3{0,second_*std::sin(sum),0}};
}
IkResult Arm::inverse(Vec3 target)const{
    if(!finite(target))throw std::invalid_argument("invalid target");
    Vec3 p=target-base_;double radial=std::hypot(p.x,p.z),d=std::hypot(radial,p.y);
    double inner=std::abs(first_-second_),outer=first_+second_;
    double r=std::clamp(d,inner,outer),yaw=radial>1e-10?std::atan2(p.z,p.x):angles_.yaw;
    double pitch=d>1e-10?std::atan2(p.y,radial):0;
    double elbow=-std::acos(std::clamp((r*r-first_*first_-second_*second_)/(2*first_*second_),-1.,1.));
    double shoulder=pitch-std::atan2(second_*std::sin(elbow),first_+second_*std::cos(elbow));
    return {{yaw,shoulder,elbow},d>=inner-1e-9&&d<=outer+1e-9};
}
ArticulatedArm ArticulatedArm::create(World& w,Vec3 p){
    if(!finite(p))throw std::invalid_argument("invalid articulated arm origin");
    ArticulatedArm arm;BodyDesc d;d.shape=Shape::box;d.mass=0;d.position=p-Vec3{.2,.35,0};d.half_extents={.18,.7,.4};d.restitution=0;arm.base=w.create(d);
    d.mass=1.5;d.position=p+Vec3{.6,0,0};d.half_extents={.6,.14,.16};arm.upper=w.create(d);
    d.mass=.8;d.position=p+Vec3{1.7,0,0};d.half_extents={.5,.12,.13};arm.forearm=w.create(d);
    JointDesc j;j.a=arm.base;j.b=arm.upper;j.kind=JointKind::hinge;j.anchor_a={.2,.35,0};j.anchor_b={-.6,0,0};
    j.drive.motor=true;j.drive.limits=true;j.drive.gain=7;j.drive.max_speed=2;j.drive.max_torque=100;j.drive.lower=-1.35;j.drive.upper=1.35;
    arm.shoulder=w.create_joint(j);
    j.a=arm.upper;j.b=arm.forearm;j.anchor_a={.6,0,0};j.anchor_b={-.5,0,0};j.drive.max_torque=50;j.drive.lower=-2.2;j.drive.upper=2.2;
    arm.elbow=w.create_joint(j);return arm;
}
void ArticulatedArm::target(World& w,double a,double b)const{
    if(!std::isfinite(a)||!std::isfinite(b))throw std::invalid_argument("invalid arm target");
    w.set_hinge_target(shoulder,a);w.set_hinge_target(elbow,b);
}
Vec3 ArticulatedArm::tip(const World& w)const{return w.anchor(forearm,{.5,0,0});}
PidController::PidController(PidConfig c):config_(c){
    if(!std::isfinite(c.kp)||!std::isfinite(c.ki)||!std::isfinite(c.kd)||!std::isfinite(c.output_limit)||!std::isfinite(c.integral_limit)||
       c.kp<0||c.ki<0||c.kd<0||c.output_limit<=0||c.integral_limit<0)throw std::invalid_argument("invalid PID config");
}
double PidController::update(double target,double measurement,double dt){
    validate_dt(dt);if(!std::isfinite(target)||!std::isfinite(measurement))throw std::invalid_argument("invalid PID input");
    const double error=target-measurement;
    const double derivative=initialized_?-(measurement-previous_)/dt:0;
    double proposed=std::clamp(integral_+error*dt,-config_.integral_limit,config_.integral_limit);
    double raw=config_.kp*error+config_.ki*proposed+config_.kd*derivative;
    if(!std::isfinite(raw))throw std::invalid_argument("PID overflow");
    // Conditional integration avoids adding windup when saturated in the same direction.
    if(!((raw>config_.output_limit&&error>0)||(raw<-config_.output_limit&&error<0)))integral_=proposed;
    previous_=measurement;initialized_=true;
    return std::clamp(raw,-config_.output_limit,config_.output_limit);
}
std::vector<DepthSample> depth_scan(const World& world,Vec3 origin,Vec3 forward,Vec3 up,unsigned width,unsigned height,double fov,double range){
    if(!finite(origin)||!finite(forward)||!finite(up)||!std::isfinite(fov)||fov<=0||fov>=pi||!std::isfinite(range)||range<=0||!width||!height||width>512||height>512||length(forward)<1e-9)throw std::invalid_argument("invalid depth camera");
    forward=unit(forward);Vec3 right=unit(cross(forward,up));if(length(right)<1e-9)throw std::invalid_argument("degenerate camera up");up=cross(right,forward);
    double scale=std::tan(fov*.5),aspect=double(width)/height;
    std::vector<DepthSample> samples;samples.reserve(std::size_t(width)*height);
    for(unsigned y=0;y<height;++y)for(unsigned x=0;x<width;++x){
        double u=(2*(x+.5)/width-1)*scale*aspect,v=(1-2*(y+.5)/height)*scale;Vec3 direction=unit(forward+right*u+up*v);
        auto hit=world.raycast(origin,direction,range);
        samples.push_back(hit?DepthSample{hit->point,hit->distance,true,hit->id}:DepthSample{origin+direction*range,range,false,{}});
    }
    return samples;
}
void Arm::track(Vec3 target,double dt,double rate){
    validate_dt(dt);if(!std::isfinite(rate)||rate<=0)throw std::invalid_argument("invalid rate");
    auto a=inverse(target).angles;angles_.yaw=move_angle(angles_.yaw,a.yaw,rate*dt);
    angles_.shoulder=move_angle(angles_.shoulder,a.shoulder,rate*dt);
    angles_.elbow=move_angle(angles_.elbow,a.elbow,rate*dt);
}
void DifferentialDrive::step(double left,double right,double dt){
    validate_dt(dt);if(!std::isfinite(left)||!std::isfinite(right)||!std::isfinite(wheel_base)||wheel_base<=0||!finite(pose.position)||!std::isfinite(pose.heading))throw std::invalid_argument("invalid drive");
    double v=(left+right)/2,w=(right-left)/wheel_base,a=pose.heading,b=a+w*dt;
    if(std::abs(w)<1e-9)pose.position+=Vec3{std::cos(a),0,std::sin(a)}*(v*dt);
    else pose.position+=Vec3{(std::sin(b)-std::sin(a))*v/w,0,(std::cos(a)-std::cos(b))*v/w};
    pose.heading=wrap(b);
}
std::vector<ScanRay> DifferentialDrive::scan(const World& world,std::size_t count,double range,double height)const{
    if(count==0||count>4096||!std::isfinite(range)||range<=0||!std::isfinite(height)||!std::isfinite(pose.heading)||!finite(pose.position))throw std::invalid_argument("invalid scan");
    std::vector<ScanRay> rays;rays.reserve(count);Vec3 origin=pose.position+Vec3{0,height,0};
    for(std::size_t i=0;i<count;++i){double a=pose.heading+2*pi*i/count;Vec3 dir{std::cos(a),0,std::sin(a)};auto hit=world.raycast(origin,dir,range);rays.push_back({hit?hit->point:origin+dir*range,hit?hit->distance:range,hit.has_value()});}
    return rays;
}
Grid::Grid(int w,int d,double r,Vec3 o):width_(w),depth_(d),resolution_(r),origin_(o){
    if(w<=0||d<=0||w>512||d>512||!std::isfinite(r)||r<=0||!finite(o))throw std::invalid_argument("invalid grid");
    blocked_.resize(w*d);
}
std::optional<Cell> Grid::locate(Vec3 p)const{
    if(!finite(p))return {};
    double x=(p.x-origin_.x)/resolution_,z=(p.z-origin_.z)/resolution_;
    if(x<0||z<0||x>=width_||z>=depth_)return {};
    return Cell{int(std::floor(x)),int(std::floor(z))};
}
Vec3 Grid::center(Cell c)const{return origin_+Vec3{(c.x+.5)*resolution_,0,(c.z+.5)*resolution_};}
bool Grid::free(Cell c)const{return c.x>=0&&c.z>=0&&c.x<width_&&c.z<depth_&&!blocked_[index(c)];}
void Grid::block(Cell c){if(c.x<0||c.z<0||c.x>=width_||c.z>=depth_)throw std::out_of_range("grid cell");blocked_[index(c)]=1;}
void Grid::add_obstacles(const World& world,double inflation){
    if(!std::isfinite(inflation)||inflation<0)throw std::invalid_argument("invalid inflation");
    for(const auto& b:world.bodies()){
        auto a=b.bounds();double margin=inflation+resolution_*.5;
        for(int z=0;z<depth_;++z)for(int x=0;x<width_;++x){
            auto p=center({x,z});if(p.x>=a.min.x-margin&&p.x<=a.max.x+margin&&p.z>=a.min.z-margin&&p.z<=a.max.z+margin)block({x,z});
        }
    }
}
std::vector<Vec3> Grid::plan(Vec3 start,Vec3 goal)const{
    auto a=locate(start),b=locate(goal);if(!a||!b||!free(*a)||!free(*b))return {};
    int s=index(*a),g=index(*b),n=width_*depth_;
    std::vector<double> cost(n,std::numeric_limits<double>::infinity());std::vector<int> parent(n,-1);
    auto cell=[&](int i){return Cell{i%width_,i/width_};};
    auto heuristic=[&](Cell c){return std::abs(c.x-b->x)+std::abs(c.z-b->z);};
    using Node=std::pair<double,int>;std::priority_queue<Node,std::vector<Node>,std::greater<Node>> q;
    cost[s]=0;q.push({double(heuristic(*a)),s});
    constexpr int dx[]={1,-1,0,0},dz[]={0,0,1,-1};
    while(!q.empty()){
        auto [f,i]=q.top();q.pop();Cell c=cell(i);
        if(f>cost[i]+heuristic(c))continue;
        if(i==g)break;
        for(int k=0;k<4;++k){Cell t{c.x+dx[k],c.z+dz[k]};if(!free(t))continue;int j=index(t);
            if(cost[i]+1<cost[j]){cost[j]=cost[i]+1;parent[j]=i;q.push({cost[j]+heuristic(t),j});}}
    }
    if(!std::isfinite(cost[g]))return {};
    std::vector<Vec3> path;for(int i=g;i!=-1;i=parent[i])path.push_back(center(cell(i)));
    std::reverse(path.begin(),path.end());return path;
}
bool Navigator::set_goal(const Grid& grid,Vec3 goal){
    path_=grid.plan(drive.pose.position,goal);waypoint_=0;blocked_=path_.empty();return !blocked_;
}
void Navigator::update(const Grid& grid,double dt){
    validate_dt(dt);if(blocked_||path_.empty()||arrived())return;
    Vec3 delta=path_[waypoint_]-drive.pose.position;delta.y=0;double d=length(delta);
    if(d<.09){++waypoint_;return;}
    double error=wrap(std::atan2(delta.z,delta.x)-drive.pose.heading);
    double w=std::clamp(4*error,-2.5,2.5);
    double v=std::abs(error)<.3?std::min(1.7,4*d):0;
    DifferentialDrive next=drive;next.step(v-w*drive.wheel_base/2,v+w*drive.wheel_base/2,dt);
    auto c=grid.locate(next.pose.position);if(!c||!grid.free(*c)){blocked_=true;return;}drive=next;
}
}
