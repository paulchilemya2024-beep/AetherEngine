#include "aether/particles.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
namespace aether {
std::vector<Particle> make_particles(std::size_t count,unsigned seed){
    if(count==0||count>4000000)throw std::invalid_argument("particle count must be 1..4000000");
    std::mt19937 rng(seed);std::uniform_real_distribution<float> u(-1,1);std::vector<Particle> result(count);
    for(auto& p:result){p={u(rng)*8,u(rng)*6,u(rng)*8,1,u(rng)*2,u(rng)*2,u(rng)*2,(u(rng)+1)*.5f};}
    return result;
}
namespace detail { void step_range(Particle* data,std::size_t count,float dt){
    for(std::size_t i=0;i<count;++i){auto& v=data[i];
        float ax=-.3f*v.x+.4f*v.z,ay=-.3f*v.y,az=-.3f*v.z-.4f*v.x;
        v.vx=(v.vx+ax*dt)*.999f;v.vy=(v.vy+ay*dt)*.999f;v.vz=(v.vz+az*dt)*.999f;
        v.x+=v.vx*dt;v.y+=v.vy*dt;v.z+=v.vz*dt;
        auto bounce=[](float& pos,float& vel){if(pos>12){pos=12;vel=-std::abs(vel)*.85f;}if(pos< -12){pos=-12;vel=std::abs(vel)*.85f;}};
        bounce(v.x,v.vx);bounce(v.y,v.vy);bounce(v.z,v.vz);
    }
}
}
void step_particles(std::vector<Particle>& p,float dt){
    if(!(dt>0&&dt<=.1f))throw std::invalid_argument("invalid particle timestep");
    detail::step_range(p.data(),p.size(),dt);
}
float particle_max_error(const std::vector<Particle>& a,const std::vector<Particle>& b){
    if(a.size()!=b.size())throw std::invalid_argument("size mismatch");
    float result=0;for(std::size_t i=0;i<a.size();++i){
        float d[]={a[i].x-b[i].x,a[i].y-b[i].y,a[i].z-b[i].z,a[i].vx-b[i].vx,a[i].vy-b[i].vy,a[i].vz-b[i].vz,a[i].pad-b[i].pad,a[i].temperature-b[i].temperature};
        for(float e:d){if(!std::isfinite(e))return std::numeric_limits<float>::infinity();result=std::max(result,std::abs(e));}
    }return result;
}
}
