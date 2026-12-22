#include "aether/world.hpp"
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <numeric>
#include <future>
namespace aether {
namespace {
constexpr double eps=1e-10;
constexpr Vec3 basis[3]={{1,0,0},{0,1,0},{0,0,1}};
std::array<Vec3,3> axes(const Body& b){return {b.orientation.rotate(basis[0]),b.orientation.rotate(basis[1]),b.orientation.rotate(basis[2])};}
std::array<Vec3,8> vertices(const Body& b){
    std::array<Vec3,8> vs{};
    for(int i=0;i<8;++i)vs[i]=b.position+b.orientation.rotate({b.half_extents.x*(i&1?1:-1),b.half_extents.y*(i&2?1:-1),b.half_extents.z*(i&4?1:-1)});
    return vs;
}
double projected_radius(const Body& b,Vec3 n){
    if(b.shape==Shape::sphere)return b.radius;
    auto ax=axes(b);return std::abs(dot(ax[0],n))*b.half_extents.x+std::abs(dot(ax[1],n))*b.half_extents.y+std::abs(dot(ax[2],n))*b.half_extents.z;
}
Vec3 support(const Body& b,Vec3 n){
    if(b.shape==Shape::sphere)return b.position+n*b.radius;
    Vec3 p=b.position;auto ax=axes(b);
    for(int i=0;i<3;++i){auto d=dot(ax[i],n);if(std::abs(d)>eps)p+=ax[i]*(b.half_extents[i]*(d>0?1:-1));}
    return p;
}
struct Contact {Body* a;Body* b;Vec3 point,normal;double depth,normal_impulse{},bounce{},mu{};Vec3 friction_impulse{};bool correct_position{true};};
Vec3 velocity_at(const Body* b,Vec3 p){return b?b->velocity+cross(b->angular_velocity,p-b->position):Vec3{};}
void impulse(Body* b,Vec3 j,Vec3 p){
    if(!b||b->inverse_mass==0)return;
    b->velocity+=j*b->inverse_mass;
    b->angular_velocity+=b->inverse_inertia_world(cross(p-b->position,j));
}
double effective(const Body* b,Vec3 p,Vec3 n){
    if(!b||b->inverse_mass==0)return 0;
    Vec3 r=p-b->position;
    return b->inverse_mass+dot(cross(b->inverse_inertia_world(cross(r,n)),r),n);
}
void prepare(Contact& c){
    double vn=dot(velocity_at(c.b,c.point)-velocity_at(c.a,c.point),c.normal);
    double rest=c.a&&c.b?std::min(c.a->restitution,c.b->restitution):(c.a?c.a->restitution:c.b->restitution);
    c.bounce=vn<-.25?-rest*vn:0;
    c.mu=c.a&&c.b?std::sqrt(c.a->friction*c.b->friction):(c.a?c.a->friction:c.b->friction);
}
void solve(Contact& c){
    Vec3 n=c.normal;double k=effective(c.a,c.point,n)+effective(c.b,c.point,n);
    if(k<eps)return;
    double vn=dot(velocity_at(c.b,c.point)-velocity_at(c.a,c.point),n);
    double next=std::max(0.,c.normal_impulse+(c.bounce-vn)/k);
    Vec3 j=n*(next-c.normal_impulse);c.normal_impulse=next;
    impulse(c.a,-j,c.point);impulse(c.b,j,c.point);
    Vec3 rv=velocity_at(c.b,c.point)-velocity_at(c.a,c.point);
    Vec3 tangent=rv-n*dot(rv,n);double speed=length(tangent);
    Vec3 candidate=c.friction_impulse;
    if(speed>=eps){Vec3 t=tangent/speed;double kt=effective(c.a,c.point,t)+effective(c.b,c.point,t);
        if(kt>=eps)candidate-=t*(speed/kt);}

    double limit=c.mu*c.normal_impulse,m=length(candidate);
    if(m>limit)candidate=candidate*(limit/m);
    j=candidate-c.friction_impulse;c.friction_impulse=candidate;
    impulse(c.a,-j,c.point);impulse(c.b,j,c.point);
}
constexpr double pi=3.14159265358979323846;
Vec3 hinge_axis(const Body& a,const JointDesc& j){return a.orientation.rotate(j.axis_a);}
Vec3 tangent_to(Vec3 a){return unit(cross(a,std::abs(a.x)<.8?basis[0]:basis[1]));}
double angle_between_hinge(const Body& a,const Body& b,const JointDesc& j){
    Vec3 axis=hinge_axis(a,j),ra=a.orientation.rotate(j.drive.reference_a),rb=b.orientation.rotate(j.drive.reference_b);
    ra=unit(ra-axis*dot(ra,axis));rb=unit(rb-axis*dot(rb,axis));
    return std::atan2(dot(axis,cross(ra,rb)),dot(ra,rb));
}
bool valid_drive(const HingeDrive& d){
    return std::isfinite(d.target)&&std::isfinite(d.gain)&&d.gain>=0&&std::isfinite(d.max_speed)&&d.max_speed>=0&&
      std::isfinite(d.max_torque)&&d.max_torque>=0&&std::isfinite(d.lower)&&std::isfinite(d.upper)&&
      d.lower>-pi&&d.upper<pi&&d.lower<d.upper&&finite(d.reference_a)&&finite(d.reference_b);
}
bool sphere_sphere(Body& a,Body& b,Contact& c){
    Vec3 delta=b.position-a.position;double d=length(delta),r=a.radius+b.radius;
    if(d>=r)return false;
    Vec3 n=d>eps?delta/d:Vec3{1,0,0};
    c={&a,&b,(a.position+n*a.radius+b.position-n*b.radius)*.5,n,r-d};return true;
}
bool sphere_box(Body& a,Body& b,Contact& c){
    // normal points from sphere A toward box B, including contained centers.
    Vec3 local=b.orientation.conjugate().rotate(a.position-b.position),h=b.half_extents;
    Vec3 q{std::clamp(local.x,-h.x,h.x),std::clamp(local.y,-h.y,h.y),std::clamp(local.z,-h.z,h.z)};
    Vec3 delta=q-local;double d=length(delta);
    if(d>=a.radius)return false;
    Vec3 normal;double depth;
    if(d>eps){normal=delta/d;depth=a.radius-d;}
    else {
        int axis=0;double gap=h.x-std::abs(local.x);
        for(int i=1;i<3;++i){double g=h[i]-std::abs(local[i]);if(g<gap){axis=i;gap=g;}}
        Vec3 outward=basis[axis]*(local[axis]>=0?1:-1);
        normal=-outward;q=local+outward*gap;depth=a.radius+gap;
    }
    c={&a,&b,b.position+b.orientation.rotate(q),b.orientation.rotate(normal),depth};return true;
}
bool box_box(Body& a,Body& b,Contact& c){
    auto aa=axes(a),bb=axes(b);Vec3 delta=b.position-a.position,best{};
    double depth=std::numeric_limits<double>::infinity();
    auto axis=[&](Vec3 n){
        double l=length(n);if(l<1e-7)return true;
        n=n/l;double d=dot(delta,n);
        double overlap=projected_radius(a,n)+projected_radius(b,n)-std::abs(d);
        if(overlap<=0)return false;
        if(overlap<depth){depth=overlap;best=d<0?-n:n;}return true;
    };
    for(auto n:aa)if(!axis(n))return false;
    for(auto n:bb)if(!axis(n))return false;
    for(auto x:aa)for(auto y:bb)if(!axis(cross(x,y)))return false;
    // Single-point fallback for edge-edge axes and degenerate faces.
    c={&a,&b,(support(a,best)+support(b,-best))*.5,best,depth};return true;
}
// Clip an incident face against the four side planes of the reference face.
void append_manifold(Contact base,std::vector<Contact>& contacts){
    if(base.a->shape!=Shape::box||base.b->shape!=Shape::box){contacts.push_back(base);return;}
    Body* ref=base.a;Body* inc=base.b;Vec3 n=base.normal;
    auto ra=axes(*ref),ia=axes(*inc);int r=-1;
    for(int k=0;k<3;++k)if(std::abs(dot(ra[k],n))>1-1e-8){r=k;break;}
    if(r<0){std::swap(ref,inc);std::swap(ra,ia);n=-n;for(int k=0;k<3;++k)if(std::abs(dot(ra[k],n))>1-1e-8){r=k;break;}}
    if(r<0){contacts.push_back(base);return;}
    int k=0;for(int j=1;j<3;++j)if(std::abs(dot(ia[j],n))>std::abs(dot(ia[k],n)))k=j;
    Vec3 ref_center=ref->position+n*ref->half_extents[r];
    Vec3 inc_center=inc->position+ia[k]*(dot(ia[k],n)>0?-inc->half_extents[k]:inc->half_extents[k]);
    Vec3 u=ia[(k+1)%3]*inc->half_extents[(k+1)%3],v=ia[(k+2)%3]*inc->half_extents[(k+2)%3];
    std::vector<Vec3> poly{inc_center-u-v,inc_center+u-v,inc_center+u+v,inc_center-u+v};
    for(int j=0;j<3;++j)if(j!=r)for(double sign:{-1.,1.}){
        if(poly.empty())break;
        Vec3 plane=ra[j]*sign;double bound=ref->half_extents[j];
        auto dist=[&](Vec3 p){return dot(p-ref_center,plane)-bound;};
        std::vector<Vec3> clipped;Vec3 prev=poly.back();double dp=dist(prev);
        for(Vec3 cur:poly){double dc=dist(cur);if((dp<=0)!=(dc<=0))clipped.push_back(prev+(cur-prev)*(dp/(dp-dc)));if(dc<=0)clipped.push_back(cur);prev=cur;dp=dc;}
        poly=std::move(clipped);
    }
    std::vector<Vec3> hits;for(auto p:poly){double depth=dot(ref_center-p,n);if(depth>=-eps){auto q=p+n*(depth*.5);bool unique=true;for(auto old:hits)if(length(old-q)<1e-8)unique=false;if(unique)hits.push_back(q);}}
    if(hits.empty()){contacts.push_back(base);return;}
    std::size_t count=std::min<std::size_t>(hits.size(),4);
    for(std::size_t j=0;j<count;++j){auto c=base;c.point=hits[j*hits.size()/count];c.correct_position=j==0;contacts.push_back(c);}
}
bool collide(Body& a,Body& b,Contact& c){
    if(a.shape==Shape::sphere&&b.shape==Shape::sphere)return sphere_sphere(a,b,c);
    if(a.shape==Shape::sphere)return sphere_box(a,b,c);
    if(b.shape==Shape::sphere){
        if(!sphere_box(b,a,c))return false;
        std::swap(c.a,c.b);c.normal=-c.normal;return true;
    }
    return box_box(a,b,c);
}
}
Aabb Body::bounds() const{
    Vec3 r=shape==Shape::sphere?Vec3{radius,radius,radius}:Vec3{projected_radius(*this,basis[0]),projected_radius(*this,basis[1]),projected_radius(*this,basis[2])};
    return {position-r,position+r};
}
Vec3 Body::inverse_inertia_world(Vec3 v)const{return orientation.rotate(hadamard(inverse_inertia,orientation.conjugate().rotate(v)));}
World::World(Vec3 gravity,bool ground):gravity_(gravity),ground_(ground) {if(!finite(gravity))throw std::invalid_argument("nonfinite gravity");}
BodyId World::create(const BodyDesc& d) {
    if(!finite(d.position)||!finite(d.velocity)||!finite(d.angular_velocity)||!finite(d.orientation)||
       !std::isfinite(d.orientation.norm())||d.orientation.norm()<eps||
       !std::isfinite(d.radius)||d.radius<=0||!finite(d.half_extents)||d.half_extents.x<=0||d.half_extents.y<=0||d.half_extents.z<=0||
       !std::isfinite(d.mass)||d.mass<0||(d.mass>0&&!std::isfinite(1/d.mass))||
       !std::isfinite(d.restitution)||d.restitution<0||d.restitution>1||!std::isfinite(d.friction)||d.friction<0||
       (d.shape!=Shape::sphere&&d.shape!=Shape::box))throw std::invalid_argument("invalid body");
    if(bodies_.size()>=std::numeric_limits<BodyId>::max())throw std::overflow_error("body limit");
    Body b{};b.id=static_cast<BodyId>(bodies_.size());b.position=d.position;b.shape=d.shape;b.radius=d.radius;b.half_extents=d.half_extents;b.orientation=d.orientation.normalized();b.restitution=d.restitution;b.friction=d.friction;
    if(d.mass>0){
        b.inverse_mass=1/d.mass;b.velocity=d.velocity;b.angular_velocity=d.angular_velocity;
        if(d.shape==Shape::sphere){double i=2.5*b.inverse_mass/(d.radius*d.radius);b.inverse_inertia={i,i,i};}
        else{Vec3 h=d.half_extents;b.inverse_inertia={3*b.inverse_mass/(h.y*h.y+h.z*h.z),3*b.inverse_mass/(h.x*h.x+h.z*h.z),3*b.inverse_mass/(h.x*h.x+h.y*h.y)};}
        if(!finite(b.inverse_inertia)||b.inverse_inertia.x<=0||b.inverse_inertia.y<=0||b.inverse_inertia.z<=0)throw std::invalid_argument("invalid inertia");
    }
    bodies_.push_back(b);return b.id;
}
const Body& World::body(BodyId id)const{return bodies_.at(id);}
BodyDesc World::describe(BodyId id)const{
    const auto& b=body(id);
    return {b.position,b.velocity,b.radius,b.inverse_mass>0?1/b.inverse_mass:0,b.restitution,b.shape,b.half_extents,b.orientation,b.angular_velocity,b.friction};
}
void World::replace(BodyId id,const BodyDesc& d){
    body(id);World tmp(gravity_,ground_);tmp.create(d);auto b=tmp.body(0);
    for(const auto& j:joints_)if((j.a==id||j.b==id)&&b.inverse_mass==0&&body(j.a==id?j.b:j.a).inverse_mass==0)
        throw std::invalid_argument("replacement would connect two static bodies");
    b.id=id;bodies_[id]=b;invalidate_contacts();
}
std::optional<BodyId> World::erase(BodyId id){
    body(id);BodyId last=static_cast<BodyId>(bodies_.size()-1);
    joints_.erase(std::remove_if(joints_.begin(),joints_.end(),[&](const auto& j){return j.a==id||j.b==id;}),joints_.end());
    if(id!=last){bodies_[id]=bodies_[last];bodies_[id].id=id;for(auto& j:joints_){if(j.a==last)j.a=id;if(j.b==last)j.b=id;}}
    bodies_.pop_back();stats_={};invalidate_contacts();return id!=last?std::optional<BodyId>(last):std::nullopt;
}
void World::add_force(BodyId id,Vec3 f){if(!finite(f))throw std::invalid_argument("nonfinite force");auto& b=bodies_.at(id);if(b.inverse_mass>0)b.force+=f;}
void World::add_torque(BodyId id,Vec3 t){if(!finite(t))throw std::invalid_argument("nonfinite torque");auto& b=bodies_.at(id);if(b.inverse_mass>0)b.torque+=t;}
void World::apply_impulse(BodyId id,Vec3 j,Vec3 p){if(!finite(j)||!finite(p))throw std::invalid_argument("invalid impulse");impulse(&bodies_.at(id),j,p);}
Vec3 World::anchor(BodyId id,Vec3 local) const {const Body& b=body(id);return b.position+b.orientation.rotate(local);}
std::size_t World::create_joint(JointDesc j){
    if(j.a==j.b||j.a>=bodies_.size()||j.b>=bodies_.size()||
       !finite(j.anchor_a)||!finite(j.anchor_b)||!std::isfinite(j.rest_length)||j.rest_length<0||
       !std::isfinite(j.stiffness)||j.stiffness<0||!std::isfinite(j.damping)||j.damping<0||
       (j.kind!=JointKind::distance&&j.kind!=JointKind::ball&&j.kind!=JointKind::hinge&&j.kind!=JointKind::spring)||
       (j.kind==JointKind::hinge&&(!finite(j.axis_a)||!finite(j.axis_b)||length(j.axis_a)<eps||length(j.axis_b)<eps)))
        throw std::invalid_argument("invalid joint");
    if(bodies_[j.a].inverse_mass+bodies_[j.b].inverse_mass==0)throw std::invalid_argument("two static endpoints");
    if(!valid_drive(j.drive)||(j.kind!=JointKind::hinge&&(j.drive.motor||j.drive.limits)))throw std::invalid_argument("invalid hinge drive");
    if(j.kind==JointKind::hinge){
        j.axis_a=unit(j.axis_a);j.axis_b=unit(j.axis_b);
        auto& d=j.drive;const auto& a=body(j.a);const auto& b=body(j.b);
        if(length(d.reference_a)<eps&&length(d.reference_b)<eps){
            Vec3 t=tangent_to(hinge_axis(a,j));
            d.reference_a=a.orientation.conjugate().rotate(t);d.reference_b=b.orientation.conjugate().rotate(t);
        }
        d.reference_a=unit(d.reference_a-j.axis_a*dot(d.reference_a,j.axis_a));
        d.reference_b=unit(d.reference_b-j.axis_b*dot(d.reference_b,j.axis_b));
        if(length(d.reference_a)<eps||length(d.reference_b)<eps){
            // Legacy hinges sometimes begin misaligned; choose valid tangents.
            if(d.motor||d.limits)throw std::invalid_argument("degenerate hinge reference");
            d.reference_a=tangent_to(j.axis_a);d.reference_b=tangent_to(j.axis_b);
        }
        d.target=d.limits?std::clamp(d.target,d.lower,d.upper):std::remainder(d.target,2*pi);
    }
    joints_.push_back(j);invalidate_contacts();return joints_.size()-1;
}
double World::joint_error(std::size_t i) const {
    const auto& j=joints_.at(i);double d=length(anchor(j.b,j.anchor_b)-anchor(j.a,j.anchor_a));
    return j.kind==JointKind::distance||j.kind==JointKind::spring?std::abs(d-j.rest_length):d;
}
double World::hinge_angle(std::size_t id) const{
    const auto& j=joints_.at(id);if(j.kind!=JointKind::hinge)throw std::invalid_argument("not a hinge");
    return angle_between_hinge(body(j.a),body(j.b),j);
}
double World::hinge_speed(std::size_t id) const{
    const auto& j=joints_.at(id);if(j.kind!=JointKind::hinge)throw std::invalid_argument("not a hinge");
    return dot(body(j.b).angular_velocity-body(j.a).angular_velocity,hinge_axis(body(j.a),j));
}
void World::set_hinge_target(std::size_t id,double target){
    auto& j=joints_.at(id);if(j.kind!=JointKind::hinge||!j.drive.motor||!std::isfinite(target))throw std::invalid_argument("invalid motor target");
    j.drive.target=j.drive.limits?std::clamp(target,j.drive.lower,j.drive.upper):std::remainder(target,2*pi);
}
void World::set_solver_options(SolverOptions options){
    if(options.narrowphase_workers<1||options.narrowphase_workers>32)throw std::invalid_argument("narrowphase workers must be 1..32");
    if(options.warm_start!=solver_options_.warm_start)invalidate_contacts();
    solver_options_=options;
}
void World::clear(){invalidate_contacts();bodies_.clear();order_.clear();bounds_.clear();joints_.clear();stats_={};}
void World::step(double dt){
    if(!std::isfinite(dt)||dt<=0||dt>0.1)throw std::invalid_argument("dt must be within (0,0.1]");
    stats_={};
    if(cached_dt_!=dt)invalidate_contacts();
    bounds_.resize(bodies_.size());order_.resize(bodies_.size());
    std::vector<Contact> contacts;
    // Damped Hooke springs act before integration at the attachment points.
    for(const auto& j:joints_)if(j.kind==JointKind::spring){
        auto& a=bodies_[j.a];auto& b=bodies_[j.b];
        Vec3 pa=anchor(j.a,j.anchor_a),pb=anchor(j.b,j.anchor_b),delta=pb-pa;
        double d=length(delta);if(d<eps)continue;Vec3 n=delta/d;
        Vec3 f=n*(j.stiffness*(d-j.rest_length)+j.damping*dot(velocity_at(&b,pb)-velocity_at(&a,pa),n));
        if(a.inverse_mass>0){a.force+=f;a.torque+=cross(pa-a.position,f);}
        if(b.inverse_mass>0){b.force-=f;b.torque+=cross(pb-b.position,-f);}
    }
    for(auto& b:bodies_){
        if(b.inverse_mass>0){
            b.velocity+=(gravity_+b.force*b.inverse_mass)*dt;b.position+=b.velocity*dt;
            // Euler rigid body equations in world frame with diagonal body-space inertia.
            Vec3 wl=b.orientation.conjugate().rotate(b.angular_velocity);
            Vec3 L=b.orientation.rotate({wl.x/b.inverse_inertia.x,wl.y/b.inverse_inertia.y,wl.z/b.inverse_inertia.z});
            b.angular_velocity+=b.inverse_inertia_world(b.torque-cross(b.angular_velocity,L))*dt;
            double speed=length(b.angular_velocity);
            if(speed>eps)b.orientation=(Quat::axis_angle(b.angular_velocity,speed*dt)*b.orientation).normalized();
        }
        b.force={};b.torque={};bounds_[b.id]=b.bounds();
        if(ground_&&b.inverse_mass>0&&bounds_[b.id].min.y<0){
            if(b.shape==Shape::sphere){contacts.push_back({nullptr,&b,b.position-Vec3{0,b.radius,0},{0,1,0},-bounds_[b.id].min.y});++stats_.ground_contacts;}
            else for(auto v:vertices(b))if(v.y<0){contacts.push_back({nullptr,&b,v,{0,1,0},-v.y});++stats_.ground_contacts;}
        }
    }
    std::iota(order_.begin(),order_.end(),0);
    std::sort(order_.begin(),order_.end(),[&](auto a,auto b){double x=bounds_[a].min.x,y=bounds_[b].min.x;return x==y?a<b:x<y;});
    std::vector<CandidatePair> eligible;
    auto pair_contact=[&](std::size_t ai,std::size_t bi){
        if(bodies_[ai].inverse_mass+bodies_[bi].inverse_mass==0)return;
        for(const auto& joint:joints_)if(!joint.collide_connected&&((joint.a==ai&&joint.b==bi)||(joint.a==bi&&joint.b==ai)))return;
        eligible.push_back({static_cast<BodyId>(ai),static_cast<BodyId>(bi)});
    };
    if(broadphase_){
        auto pairs=broadphase_(bounds_);std::vector<std::size_t> rank(order_.size());
        for(std::size_t i=0;i<order_.size();++i)rank[order_[i]]=i;
        for(auto& p:pairs){
            if(p.a>=bounds_.size()||p.b>=bounds_.size()||p.a==p.b)throw std::invalid_argument("invalid broadphase candidate ID");
            if(rank[p.a]>rank[p.b])std::swap(p.a,p.b);
        }
        std::sort(pairs.begin(),pairs.end(),[&](auto a,auto b){return rank[a.a]==rank[b.a]?rank[a.b]<rank[b.b]:rank[a.a]<rank[b.a];});
        pairs.erase(std::unique(pairs.begin(),pairs.end()),pairs.end());
        for(auto p:pairs)if(overlaps(bounds_[p.a],bounds_[p.b]))pair_contact(p.a,p.b);
    }else{
        for(std::size_t i=0;i<order_.size();++i){
            auto ai=order_[i];const auto& a=bounds_[ai];
            for(std::size_t j=i+1;j<order_.size();++j){
                auto bi=order_[j];const auto& b=bounds_[bi];if(b.min.x>a.max.x)break;
                if(overlaps(a,b))pair_contact(ai,bi);
            }
        }
    }
    // Each task owns its contact vector; narrowphase reads immutable transforms.
    // Merge in original sweep order, before any solver writes to bodies.
    stats_.candidates=eligible.size();
    auto generate=[&](std::size_t begin,std::size_t end){
        std::vector<Contact> result;
        for(std::size_t i=begin;i<end;++i){auto p=eligible[i];Contact c{};
            if(collide(bodies_[p.a],bodies_[p.b],c))append_manifold(c,result);
        }
        return result;
    };
    auto merge=[&](std::vector<Contact> result){
        for(const auto& c:result)if(c.correct_position)++stats_.contacts;
        stats_.manifold_points+=result.size();
        contacts.insert(contacts.end(),result.begin(),result.end());
    };
    unsigned workers=eligible.empty()?0:std::min<unsigned>(solver_options_.narrowphase_workers,static_cast<unsigned>((eligible.size()+127)/128));
    stats_.narrowphase_workers=workers;
    if(workers<=1){if(workers)merge(generate(0,eligible.size()));}
    else{
        std::vector<std::future<std::vector<Contact>>> jobs;
        for(unsigned i=0;i<workers;++i){auto begin=eligible.size()*i/workers,end=eligible.size()*(i+1)/workers;jobs.push_back(std::async(std::launch::async,generate,begin,end));}
        for(auto& job:jobs)merge(job.get());
    }
    for(auto& c:contacts)prepare(c);
    // Match previous-frame contact points one-to-one; cached impulses are only a
    // starting guess for the same constraint, never used on restitution impacts.
    auto key=[](const Contact& c){return ContactKey{c.a?c.a->id:std::numeric_limits<BodyId>::max(),c.b->id};};
    auto local=[](const Body* b,Vec3 p){return b?b->orientation.conjugate().rotate(p-b->position):Vec3{};};
    auto extent=[](const Body* b){return b->shape==Shape::sphere?b->radius:std::min({b->half_extents.x,b->half_extents.y,b->half_extents.z});};
    if(solver_options_.warm_start){
        // Match all points before applying impulses so matching cannot depend on solve order.
        std::map<ContactKey,std::vector<bool>> used;
        for(auto& c:contacts){
            double vn=dot(velocity_at(c.b,c.point)-velocity_at(c.a,c.point),c.normal);
            if(c.bounce>0||std::abs(vn)>.25)continue;
            auto k=key(c);auto entry=contact_cache_.find(k);if(entry==contact_cache_.end())continue;
            auto& taken=used[k];taken.resize(entry->second.size());
            auto la=local(c.a,c.point),lb=local(c.b,c.point);
            double tol=std::min(.04,.08*(c.a?std::min(extent(c.a),extent(c.b)):extent(c.b)));
            double best=2*tol*tol;std::size_t match=entry->second.size();
            for(std::size_t i=0;i<entry->second.size();++i){
                const auto& old=entry->second[i];if(taken[i]||dot(old.normal,c.normal)<.98)continue;
                auto da=la-old.local_a,db=lb-old.local_b;double score=dot(da,da)+dot(db,db);
                if(score<best&&length(da)<=tol&&length(db)<=tol){best=score;match=i;}
            }
            if(match==entry->second.size())continue;
            taken[match]=true;const auto& old=entry->second[match];
            c.normal_impulse=old.impulse*.85;
            c.friction_impulse=(old.friction-c.normal*dot(old.friction,c.normal))*.85;
            double m=length(c.friction_impulse),limit=c.mu*c.normal_impulse;
            if(m>limit)c.friction_impulse=c.friction_impulse*(limit/m);
            ++stats_.warm_started;
        }
        for(auto& c:contacts){auto j=c.normal*c.normal_impulse+c.friction_impulse;impulse(c.a,-j,c.point);impulse(c.b,j,c.point);}
    }

    // Per-step accumulated motor and unilateral-limit impulses. Torque budget
    // is shared across solver passes, not reapplied once per iteration.
    std::vector<double> motor_impulses(joints_.size()),lower_impulses(joints_.size()),upper_impulses(joints_.size());
    const int contact_passes=stats_.manifold_points>stats_.contacts?48:12;
    for(int i=0;i<std::max(16,contact_passes);++i){
        if(i<contact_passes)for(auto& c:contacts)solve(c);
        if(i>=16)continue;
        for(std::size_t ji=0;ji<joints_.size();++ji){const auto& j=joints_[ji];if(j.kind==JointKind::spring)continue;
            Body& a=bodies_[j.a];Body& b=bodies_[j.b];
            Vec3 pa=anchor(j.a,j.anchor_a),pb=anchor(j.b,j.anchor_b),delta=pb-pa;
            auto constrain=[&](Vec3 n,double error){
                double k=effective(&a,pa,n)+effective(&b,pb,n);if(k<eps)return;
                double v=dot(velocity_at(&b,pb)-velocity_at(&a,pa),n);
                double bias=std::clamp(.18*error/dt,-8.,8.);
                Vec3 imp=n*(-(v+bias)/k);impulse(&a,-imp,pa);impulse(&b,imp,pb);
            };
            if(j.kind==JointKind::distance){
                double d=length(delta);constrain(d>eps?delta/d:Vec3{1,0,0},d-j.rest_length);
            }else{
                for(auto n:basis)constrain(n,dot(delta,n));
                if(j.kind==JointKind::hinge){
                    Vec3 aa=a.orientation.rotate(j.axis_a),bb=b.orientation.rotate(j.axis_b);
                    Vec3 t=unit(cross(aa,std::abs(aa.x)<.8?basis[0]:basis[1])),u=cross(aa,t);
                    Vec3 err=cross(aa,bb);
                    if(dot(aa,bb)<-.999)err=t;
                    for(Vec3 n:{t,u}){
                        double k=dot(n,a.inverse_inertia_world(n)+b.inverse_inertia_world(n));if(k<eps)continue;
                        double v=dot(b.angular_velocity-a.angular_velocity,n);
                        Vec3 imp=n*(-(v+std::clamp(.18*dot(err,n)/dt,-8.,8.))/k);
                        a.angular_velocity-=a.inverse_inertia_world(imp);b.angular_velocity+=b.inverse_inertia_world(imp);
                    }
                    if(j.drive.motor||j.drive.limits){
                        const auto& d=j.drive;double angle=angle_between_hinge(a,b,j);
                        double k=dot(aa,a.inverse_inertia_world(aa)+b.inverse_inertia_world(aa));
                        if(k>eps){
                            auto speed=[&](){return dot(b.angular_velocity-a.angular_velocity,aa);};
                            auto apply=[&](double p){Vec3 impulse=aa*p;a.angular_velocity-=a.inverse_inertia_world(impulse);b.angular_velocity+=b.inverse_inertia_world(impulse);};
                            if(d.motor){
                                double error=d.limits?d.target-angle:std::remainder(d.target-angle,2*pi);
                                double desired=std::clamp(d.gain*error,-d.max_speed,d.max_speed);
                                double cap=d.max_torque*dt;
                                double next=std::clamp(motor_impulses[ji]+(desired-speed())/k,-cap,cap);
                                apply(next-motor_impulses[ji]);motor_impulses[ji]=next;
                            }
                            if(d.limits){
                                // Predict crossing over the next step; when outside, use bounded recovery bias.
                                double lower_v=angle<d.lower?std::min(8.,.2*(d.lower-angle)/dt):(d.lower-angle)/dt;
                                double upper_v=angle>d.upper?std::max(-8.,.2*(d.upper-angle)/dt):(d.upper-angle)/dt;
                                double next=std::max(0.,lower_impulses[ji]+(lower_v-speed())/k);
                                apply(next-lower_impulses[ji]);lower_impulses[ji]=next;
                                next=std::min(0.,upper_impulses[ji]+(upper_v-speed())/k);
                                apply(next-upper_impulses[ji]);upper_impulses[ji]=next;
                            }
                        }
                    }
                }
            }
        }
    }
    if(solver_options_.warm_start){
        contact_cache_.clear();
        for(const auto& c:contacts)if(c.bounce==0&&c.normal_impulse>0&&std::isfinite(c.normal_impulse)&&finite(c.friction_impulse))
            contact_cache_[key(c)].push_back({local(c.a,c.point),local(c.b,c.point),c.normal,c.friction_impulse,c.normal_impulse});
        cached_dt_=dt;
    }
    for(auto& c:contacts)if(c.a&&c.b&&c.correct_position){
        double w=c.a->inverse_mass+c.b->inverse_mass;
        Vec3 correction=c.normal*(std::max(0.,c.depth-.001)*.8/w);
        c.a->position-=correction*c.a->inverse_mass;c.b->position+=correction*c.b->inverse_mass;
    }
    if(ground_)for(auto& b:bodies_)if(b.inverse_mass>0){
        double bottom=b.bounds().min.y;if(bottom<0)b.position.y-=bottom;
    }
}
std::optional<RayHit> World::raycast(Vec3 origin,Vec3 direction,double max_distance)const{
    if(!finite(origin)||!finite(direction)||!std::isfinite(max_distance)||max_distance<0||length(direction)<eps)throw std::invalid_argument("invalid ray");
    direction=unit(direction);std::optional<RayHit> best;
    for(const auto& b:bodies_){
        double t;Vec3 normal;
        if(b.shape==Shape::sphere){
            Vec3 o=origin-b.position;double p=dot(o,direction),disc=p*p-dot(o,o)+b.radius*b.radius;
            if(disc<0)continue;
            double s=std::sqrt(disc);t=-p-s;if(t<0)t=-p+s;if(t<0)continue;
            normal=unit(origin+direction*t-b.position);
        }else{
            Vec3 o=b.orientation.conjugate().rotate(origin-b.position),d=b.orientation.conjugate().rotate(direction),h=b.half_extents;
            double enter=-std::numeric_limits<double>::infinity(),exit=std::numeric_limits<double>::infinity();
            Vec3 en{},ex{};bool miss=false;
            for(int i=0;i<3;++i){
                if(std::abs(d[i])<eps){if(std::abs(o[i])>h[i])miss=true;continue;}
                double a=(-h[i]-o[i])/d[i],z=(h[i]-o[i])/d[i];Vec3 na=-basis[i],nz=basis[i];
                if(a>z){std::swap(a,z);std::swap(na,nz);}
                if(a>enter){enter=a;en=na;}if(z<exit){exit=z;ex=nz;}if(enter>exit)miss=true;
            }
            if(miss||exit<0)continue;
            t=enter>=0?enter:exit;normal=b.orientation.rotate(enter>=0?en:ex);
        }
        if(t<=max_distance&&(!best||t<best->distance))best=RayHit{b.id,t,origin+direction*t,normal};
    }
    return best;
}
FixedClock::FixedClock(double dt,unsigned max_steps):dt_(dt),max_steps_(max_steps){if(!std::isfinite(dt)||dt<=0||dt>0.1||max_steps==0)throw std::invalid_argument("invalid fixed clock");}
}
