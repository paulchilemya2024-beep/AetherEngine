#pragma once
#include <vector>
#include <cstddef>
namespace aether {
struct alignas(16) Particle {float x,y,z,pad;float vx,vy,vz,temperature;};
static_assert(sizeof(Particle)==32);
std::vector<Particle> make_particles(std::size_t count,unsigned seed=42);
void step_particles(std::vector<Particle>& p,float dt);
float particle_max_error(const std::vector<Particle>& a,const std::vector<Particle>& b);
}
