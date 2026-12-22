#include "aether/aether.hpp"
#include "aether/cuda_broadphase.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
using namespace aether;
int main(){
 try{
  CudaBroadphase gpu;std::cout<<gpu.device_name()<<'\n';
  std::mt19937 rng(700);std::uniform_real_distribution<double> pos(-20,20),size(.001,2);
  for(double shift:{0.,-10000000.,100000000.}){
   std::vector<Aabb> b;for(int i=0;i<1500;++i){Vec3 c{pos(rng)+shift,pos(rng),pos(rng)};Vec3 h{size(rng),size(rng),size(rng)};b.push_back({c-h,c+h});}
   b.push_back({{shift,0,0},{shift+1,1,1}});b.push_back({{shift+1,0,0},{shift+2,1,1}});
   if(gpu.candidates(b)!=sweep_candidates(b))throw std::runtime_error("mixed AABB parity failed");
  }
  SafeBroadphase safe([&](const auto& b){return gpu.candidates(b);});
  World a,b;b.set_broadphase([&](const auto& bounds){return safe(bounds);});
  for(int i=0;i<30;++i){BodyDesc d;d.position={double(i%5)*.85-2,.5+double(i/5)*.85,0};d.shape=i%2?Shape::box:Shape::sphere;d.orientation=Quat::axis_angle({0,1,0},.08*i);a.create(d);b.create(d);}
  for(int i=0;i<240;++i){a.step(1./120);b.step(1./120);for(std::size_t j=0;j<a.bodies().size();++j){const auto& x=a.bodies()[j];const auto& y=b.bodies()[j];if(length(x.position-y.position)>1e-10||length(x.velocity-y.velocity)>1e-10||length(x.angular_velocity-y.angular_velocity)>1e-10||std::abs(x.orientation.w-y.orientation.w)+std::abs(x.orientation.x-y.orientation.x)+std::abs(x.orientation.y-y.orientation.y)+std::abs(x.orientation.z-y.orientation.z)>1e-10)throw std::runtime_error("trajectory parity");}}
  if(safe.report().verified!=240||safe.report().fallbacks)throw std::runtime_error("live GPU not verified");
  World arm_cpu,arm_gpu;auto r1=robotics::ArticulatedArm::create(arm_cpu),r2=robotics::ArticulatedArm::create(arm_gpu);
  arm_gpu.set_broadphase([&](const auto& bounds){return safe(bounds);});
  BodyDesc payload;payload.position={1.7,1.85,0};payload.radius=.2;payload.mass=.3;arm_cpu.create(payload);arm_gpu.create(payload);
  r1.target(arm_cpu,.55,-.8);r2.target(arm_gpu,.55,-.8);
  for(int i=0;i<360;++i){
   if(i==180){r1.target(arm_cpu,-.35,.7);r2.target(arm_gpu,-.35,.7);}
   arm_cpu.step(1./120);arm_gpu.step(1./120);
   if(length(r1.tip(arm_cpu)-r2.tip(arm_gpu))>1e-10||std::abs(arm_cpu.hinge_angle(r1.shoulder)-arm_gpu.hinge_angle(r2.shoulder))>1e-10||std::abs(arm_cpu.hinge_angle(r1.elbow)-arm_gpu.hinge_angle(r2.elbow))>1e-10)throw std::runtime_error("robot CUDA trajectory mismatch");
  }
  if(safe.report().verified!=600||safe.report().fallbacks)throw std::runtime_error("robot CUDA not verified");
  CudaBroadphase tiny(1);SafeBroadphase fallback([&](const auto& b){return tiny.candidates(b);});
  std::vector<Aabb> dense(20,{{-1,-1,-1},{1,1,1}});if(fallback(dense)!=sweep_candidates(dense)||fallback.report().fallbacks!=1)throw std::runtime_error("overflow fallback");
  std::cout<<"PASS mixed AABB parity, 240 mixed body + 360 physical arm verified steps, forced overflow fallback\n";
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}

