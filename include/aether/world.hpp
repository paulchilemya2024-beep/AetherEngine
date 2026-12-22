#pragma once
#include "aether/math.hpp"
#include "aether/broadphase.hpp"
#include <functional>
#include <cstddef>
#include <cstdint>
#include <vector>
#include <optional>
#include <map>
#include <utility>
namespace aether {
using BodyId = std::uint32_t;
enum class Shape {sphere,box};
struct BodyDesc {
    Vec3 position{}, velocity{};
    double radius{0.5}, mass{1.0}, restitution{0.6};
    Shape shape{Shape::sphere};
    Vec3 half_extents{.5,.5,.5};
    Quat orientation{};
    Vec3 angular_velocity{};
    double friction{.6};
};
struct Body {
    BodyId id{};
    Vec3 position{}, velocity{}, force{};
    double radius{}, inverse_mass{}, restitution{};
    Shape shape{};
    Vec3 half_extents{}, angular_velocity{}, torque{}, inverse_inertia{};
    Quat orientation{};
    double friction{};
    Aabb bounds() const;
    Vec3 inverse_inertia_world(Vec3 v) const;
};
struct Stats {std::size_t candidates{}, contacts{}, ground_contacts{}, manifold_points{}, warm_started{}, narrowphase_workers{};};
// Runtime options; defaults preserve the v0.7 cold serial solver.
struct SolverOptions {bool warm_start{false}; unsigned narrowphase_workers{1};};
enum class JointKind {distance,ball,hinge,spring};
// Position servo and optional unilateral angular stop, relative to hinge reference axes.
struct HingeDrive {
    bool motor{false}, limits{false};
    double target{}, gain{8}, max_speed{4}, max_torque{50};
    double lower{-2.8}, upper{2.8};
    Vec3 reference_a{},reference_b{}; // zero vectors request initial relative angle = 0
};
struct JointDesc {
    BodyId a{},b{};
    JointKind kind{JointKind::distance};
    Vec3 anchor_a{},anchor_b{}; // local body coordinates
    double rest_length{1},stiffness{30},damping{4};
    Vec3 axis_a{0,0,1},axis_b{0,0,1}; // local hinge axes
    bool collide_connected{false};
    HingeDrive drive{};
};
struct RayHit {BodyId id; double distance; Vec3 point,normal;};
class World {
public:
    explicit World(Vec3 gravity={0,-9.81,0}, bool ground=true);
    BodyId create(const BodyDesc& desc);
    BodyDesc describe(BodyId id) const;
    void replace(BodyId id,const BodyDesc& desc);
    // Erase swaps the final body into id; return its previous ID, if moved.
    std::optional<BodyId> erase(BodyId id);
    Vec3 gravity() const {return gravity_;}
    bool ground() const {return ground_;}
    void add_force(BodyId id, Vec3 force);
    void add_torque(BodyId id, Vec3 torque);
    void apply_impulse(BodyId id, Vec3 impulse, Vec3 world_point);
    std::optional<RayHit> raycast(Vec3 origin,Vec3 direction,double max_distance=1000) const;
    std::size_t create_joint(JointDesc joint);
    const std::vector<JointDesc>& joints() const {return joints_;}
    double joint_error(std::size_t id) const;
    double hinge_angle(std::size_t id) const;
    double hinge_speed(std::size_t id) const;
    void set_hinge_target(std::size_t id,double radians); // clamps to enabled limits

    Vec3 anchor(BodyId id,Vec3 local) const;
    void step(double dt);
    const Body& body(BodyId id) const;
    const std::vector<Body>& bodies() const {return bodies_;}
    using Broadphase = std::function<std::vector<CandidatePair>(const std::vector<Aabb>&)>;
    // Callback must return every overlapping pair. Called after integration.
    void set_broadphase(Broadphase provider){broadphase_=std::move(provider);}
    void set_solver_options(SolverOptions options);
    SolverOptions solver_options() const {return solver_options_;}
    Stats stats() const {return stats_;}
    void clear();
private:
    Vec3 gravity_;
    bool ground_;
    std::vector<Body> bodies_;
    std::vector<std::size_t> order_;
    std::vector<Aabb> bounds_;
    Stats stats_{};
    Broadphase broadphase_;
    std::vector<JointDesc> joints_;
    struct CachedContact {Vec3 local_a,local_b,normal,friction;double impulse;};
    using ContactKey=std::pair<BodyId,BodyId>;
    std::map<ContactKey,std::vector<CachedContact>> contact_cache_;
    SolverOptions solver_options_{};
    double cached_dt_{};
    void invalidate_contacts(){contact_cache_.clear();cached_dt_=0;}

};
class FixedClock {
public:
    explicit FixedClock(double timestep=1.0/120.0, unsigned max_steps=16);
    template<class F> unsigned advance(double frame, F&& step) {
        if (!std::isfinite(frame) || frame <= 0) return 0;
        accumulator_ += frame;
        unsigned n=0;
        while (accumulator_ + 1e-12 >= dt_ && n < max_steps_) {
            step(dt_); accumulator_ -= dt_; ++n;
        }
        if (accumulator_ >= dt_) {
            double remainder=std::fmod(accumulator_,dt_);
            dropped_ += accumulator_-remainder; accumulator_=remainder;
        }
        if (accumulator_ < 0) accumulator_=0;
        return n;
    }
    double alpha() const {return accumulator_/dt_;}
    double dropped_seconds() const {return dropped_;}
    void reset() {accumulator_=dropped_=0;}
private:
    double dt_, accumulator_{}, dropped_{};
    unsigned max_steps_;
};
}
