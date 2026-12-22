#pragma once
#include "aether/world.hpp"
#include <string>
#include <iosfwd>
#include <unordered_map>
namespace aether {
using EntityId=std::uint64_t;
struct Transform {Vec3 position{};Quat orientation{};Vec3 scale{.5,.5,.5};};
struct RenderItem {EntityId entity{};Shape shape{Shape::box};Transform transform{};Vec3 color{.3,.7,.9};};
struct Entity {EntityId id{};std::string name;Shape shape{Shape::box};Transform visual{};Vec3 color{.3,.7,.9};std::optional<BodyId> body;};
// Renderer-independent snapshots; scale is a sphere radius on all axes or a box half-extent.
RenderItem render_body(const Body& body,Vec3 color,EntityId entity=0);
class Scene {
public:
    explicit Scene(Vec3 gravity={0,-9.81,0},bool ground=true):world_(gravity,ground){}
    EntityId create_visual(std::string name,Shape shape,Transform transform={},Vec3 color={.3,.7,.9});
    EntityId create_body(std::string name,const BodyDesc& desc,Vec3 color={.3,.7,.9});
    const Entity& entity(EntityId id)const;
    Transform transform(EntityId id)const;
    void set_transform(EntityId id,Transform transform); // visual-only entities
    void set_color(EntityId id,Vec3 color);
    void rename(EntityId id,std::string name);
    void replace_body(EntityId id,const BodyDesc& desc);
    void destroy(EntityId id);
    std::optional<EntityId> entity_from_body(BodyId id) const;
    void save(std::ostream& output) const;
    static Scene load(std::istream& input);
    std::size_t create_joint(EntityId a,EntityId b,JointDesc desc={});
    void set_hinge_target(std::size_t joint,double radians){world_.set_hinge_target(joint,radians);}
    void add_force(EntityId id,Vec3 force);
    void add_torque(EntityId id,Vec3 torque);
    void apply_impulse(EntityId id,Vec3 impulse,Vec3 world_point);
    std::vector<RenderItem> snapshot()const;
    void step(double dt){world_.step(dt);}
    void set_broadphase(World::Broadphase provider){world_.set_broadphase(std::move(provider));}
    void set_solver_options(SolverOptions options){world_.set_solver_options(options);}
    const World& physics()const{return world_;}
    void clear(); // invalidates previous IDs; they are never recycled within this Scene
private:
    World world_;
    EntityId next_{1};
    std::vector<Entity> entities_;
    std::unordered_map<EntityId,std::size_t> index_;
    Entity& mutable_entity(EntityId id);
    BodyId require_body(EntityId id)const;
    EntityId add(Entity e);
};
}
