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
  CudaBroadphase tiny(1);SafeBroadphase fallback([&](const auto& b){return tiny.candidates(b);});
  std::vector<Aabb> dense(20,{{-1,-1,-1},{1,1,1}});if(fallback(dense)!=sweep_candidates(dense)||fallback.report().fallbacks!=1)throw std::runtime_error("overflow fallback");
  std::cout<<"PASS mixed AABB parity, 240 verified world steps, forced overflow fallback\n";
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}

