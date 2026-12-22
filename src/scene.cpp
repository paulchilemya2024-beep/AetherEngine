#include "aether/scene.hpp"
#include <limits>
#include <stdexcept>
#include <iomanip>
#include <iostream>
#include <locale>
namespace aether {
namespace {
void check_color(Vec3 c){if(!finite(c)||c.x<0||c.x>1||c.y<0||c.y>1||c.z<0||c.z>1)throw std::invalid_argument("color must be in [0,1]");}
void check_transform(Transform t){if(!finite(t.position)||!finite(t.orientation)||!std::isfinite(t.orientation.norm())||t.orientation.norm()<1e-10||!finite(t.scale)||t.scale.x<=0||t.scale.y<=0||t.scale.z<=0)throw std::invalid_argument("invalid transform");}
}
RenderItem render_body(const Body& b,Vec3 color,EntityId entity){return {entity,b.shape,{b.position,b.orientation,b.shape==Shape::sphere?Vec3{b.radius,b.radius,b.radius}:b.half_extents},color};}
EntityId Scene::add(Entity e){
    if(next_==std::numeric_limits<EntityId>::max())throw std::overflow_error("entity limit");
    e.id=next_;entities_.push_back(std::move(e));
    try{index_.emplace(next_,entities_.size()-1);}catch(...){entities_.pop_back();throw;}
    return next_++;
}
EntityId Scene::create_visual(std::string name,Shape shape,Transform t,Vec3 color){
    if(shape!=Shape::sphere&&shape!=Shape::box)throw std::invalid_argument("invalid shape");
    check_transform(t);check_color(color);t.orientation=t.orientation.normalized();
    if(shape==Shape::sphere&&(t.scale.x!=t.scale.y||t.scale.x!=t.scale.z))throw std::invalid_argument("sphere scale must be uniform");
    return add({0,std::move(name),shape,t,color,{}});
}
EntityId Scene::create_body(std::string name,const BodyDesc& d,Vec3 color){
    check_color(color);
    auto id=add({0,std::move(name),d.shape,{},color,{}});
    try{mutable_entity(id).body=world_.create(d);}catch(...){index_.erase(id);entities_.pop_back();throw;}
    return id;
}
const Entity& Scene::entity(EntityId id)const{return entities_.at(index_.at(id));}
Entity& Scene::mutable_entity(EntityId id){return entities_.at(index_.at(id));}
BodyId Scene::require_body(EntityId id)const{auto b=entity(id).body;if(!b)throw std::invalid_argument("entity has no rigid body");return *b;}
Transform Scene::transform(EntityId id)const{const auto& e=entity(id);return e.body?render_body(world_.body(*e.body),e.color,id).transform:e.visual;}
void Scene::set_transform(EntityId id,Transform t){
    check_transform(t);auto& e=mutable_entity(id);if(e.body)throw std::invalid_argument("cannot teleport physics entity; use forces");
    if(e.shape==Shape::sphere&&(t.scale.x!=t.scale.y||t.scale.x!=t.scale.z))throw std::invalid_argument("sphere scale must be uniform");
    t.orientation=t.orientation.normalized();e.visual=t;
}
void Scene::set_color(EntityId id,Vec3 color){check_color(color);mutable_entity(id).color=color;}
std::size_t Scene::create_joint(EntityId a,EntityId b,JointDesc d){d.a=require_body(a);d.b=require_body(b);return world_.create_joint(d);}
void Scene::add_force(EntityId id,Vec3 f){world_.add_force(require_body(id),f);}
void Scene::add_torque(EntityId id,Vec3 t){world_.add_torque(require_body(id),t);}
void Scene::apply_impulse(EntityId id,Vec3 j,Vec3 p){world_.apply_impulse(require_body(id),j,p);}
std::vector<RenderItem> Scene::snapshot()const{
    std::vector<RenderItem> result;result.reserve(entities_.size());
    for(const auto& e:entities_)result.push_back({e.id,e.shape,transform(e.id),e.color});
    return result;
}
void Scene::clear(){world_.clear();entities_.clear();index_.clear();}
void Scene::rename(EntityId id,std::string name){mutable_entity(id).name=std::move(name);}
void Scene::replace_body(EntityId id,const BodyDesc& d){auto b=require_body(id);world_.replace(b,d);mutable_entity(id).shape=d.shape;}
void Scene::destroy(EntityId id){
    auto pos=index_.at(id);auto b=entities_[pos].body;
    if(b){auto moved=world_.erase(*b);if(moved)for(auto& e:entities_)if(e.body==moved){e.body=*b;break;}}
    index_.erase(id);
    if(pos+1!=entities_.size()){entities_[pos]=std::move(entities_.back());index_.at(entities_[pos].id)=pos;}
    entities_.pop_back();
}
std::optional<EntityId> Scene::entity_from_body(BodyId id)const{
    for(const auto& e:entities_)if(e.body&&*e.body==id)return e.id;
    return {};
}
namespace {
void write_vec(std::ostream& o,Vec3 v){o<<v.x<<' '<<v.y<<' '<<v.z<<' ';}
void write_q(std::ostream& o,Quat q){o<<q.w<<' '<<q.x<<' '<<q.y<<' '<<q.z<<' ';}
Vec3 read_vec(std::istream& i){Vec3 v;if(!(i>>v.x>>v.y>>v.z))throw std::runtime_error("invalid vector");return v;}
Quat read_q(std::istream& i){Quat q;if(!(i>>q.w>>q.x>>q.y>>q.z))throw std::runtime_error("invalid quaternion");return q;}
template<class T>T read(std::istream& i){T t{};if(!(i>>t))throw std::runtime_error("invalid scene data");return t;}
}
void Scene::save(std::ostream& o)const{
    // Format uses decimal points regardless of caller locale (restore settings on exit).
    struct Format{std::ostream& s;std::locale loc;std::streamsize prec;std::ios::fmtflags flags;~Format(){s.imbue(loc);s.precision(prec);s.flags(flags);}} format{o,o.getloc(),o.precision(),o.flags()};
    o.imbue(std::locale::classic());o<<std::defaultfloat<<std::noboolalpha<<std::dec<<std::setprecision(17)<<"AETHER_SCENE 2\n";write_vec(o,world_.gravity());o<<world_.ground()<<' '<<entities_.size()<<' '<<world_.joints().size()<<'\n';
    for(const auto& e:entities_){
        auto t=transform(e.id);o<<std::quoted(e.name)<<' '<<int(e.shape)<<' '<<bool(e.body)<<' ';write_vec(o,e.color);write_vec(o,t.position);write_q(o,t.orientation);write_vec(o,t.scale);
        if(e.body){auto b=world_.describe(*e.body);o<<b.mass<<' '<<b.restitution<<' '<<b.friction<<' ';write_vec(o,b.velocity);write_vec(o,b.angular_velocity);}
        o<<'\n';
    }
    for(const auto& j:world_.joints()){
        o<<index_.at(*entity_from_body(j.a))<<' '<<index_.at(*entity_from_body(j.b))<<' '<<int(j.kind)<<' ';write_vec(o,j.anchor_a);write_vec(o,j.anchor_b);o<<j.rest_length<<' '<<j.stiffness<<' '<<j.damping<<' ';write_vec(o,j.axis_a);write_vec(o,j.axis_b);o<<j.collide_connected<<' ';const auto& d=j.drive;o<<d.motor<<' '<<d.limits<<' '<<d.target<<' '<<d.gain<<' '<<d.max_speed<<' '<<d.max_torque<<' '<<d.lower<<' '<<d.upper<<' ';write_vec(o,d.reference_a);write_vec(o,d.reference_b);o<<'\n';
    }
    if(!o)throw std::runtime_error("scene write failed");
}
Scene Scene::load(std::istream& i){
    struct Format{std::istream& s;std::locale loc;std::ios::fmtflags flags;~Format(){s.imbue(loc);s.flags(flags);}} format{i,i.getloc(),i.flags()};
    i.imbue(std::locale::classic());i>>std::noboolalpha>>std::dec;
    if(read<std::string>(i)!="AETHER_SCENE")throw std::runtime_error("unsupported scene format");
    int version=read<int>(i);if(version!=1&&version!=2)throw std::runtime_error("unsupported scene format");
    auto gravity=read_vec(i);bool ground=read<bool>(i);auto count=read<std::size_t>(i),jc=read<std::size_t>(i);
    if(count>10000||jc>50000)throw std::runtime_error("scene size limit");
    Scene result(gravity,ground);std::vector<EntityId> ids;
    for(std::size_t k=0;k<count;++k){
        std::string name;if(!(i>>std::quoted(name))||name.size()>1024)throw std::runtime_error("invalid entity name");
        int shape=read<int>(i);if(shape<0||shape>1)throw std::runtime_error("invalid entity shape");
        bool physical=read<bool>(i);auto color=read_vec(i);Transform t{read_vec(i),read_q(i),read_vec(i)};
        if(!physical)ids.push_back(result.create_visual(name,Shape(shape),t,color));
        else{check_transform(t);if(shape==0&&(t.scale.x!=t.scale.y||t.scale.x!=t.scale.z))throw std::runtime_error("invalid sphere scale");BodyDesc d;d.shape=Shape(shape);d.position=t.position;d.orientation=t.orientation;d.radius=t.scale.x;d.half_extents=t.scale;d.mass=read<double>(i);d.restitution=read<double>(i);d.friction=read<double>(i);d.velocity=read_vec(i);d.angular_velocity=read_vec(i);ids.push_back(result.create_body(name,d,color));}
    }
    for(std::size_t k=0;k<jc;++k){
        auto a=read<std::size_t>(i),b=read<std::size_t>(i);auto kind=read<int>(i);if(kind<0||kind>3||a>=ids.size()||b>=ids.size())throw std::runtime_error("invalid joint reference");
        JointDesc j;j.kind=JointKind(kind);j.anchor_a=read_vec(i);j.anchor_b=read_vec(i);j.rest_length=read<double>(i);j.stiffness=read<double>(i);j.damping=read<double>(i);j.axis_a=read_vec(i);j.axis_b=read_vec(i);j.collide_connected=read<bool>(i);
        if(version==2){auto& d=j.drive;d.motor=read<bool>(i);d.limits=read<bool>(i);d.target=read<double>(i);d.gain=read<double>(i);d.max_speed=read<double>(i);d.max_torque=read<double>(i);d.lower=read<double>(i);d.upper=read<double>(i);d.reference_a=read_vec(i);d.reference_b=read_vec(i);}
        result.create_joint(ids[a],ids[b],j);
    }
    return result;
}
}
