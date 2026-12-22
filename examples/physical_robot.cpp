#include "aether/aether.hpp"
#include <iomanip>
#include <iostream>
using namespace aether;
int main(){
    World world;
    auto arm=robotics::ArticulatedArm::create(world);
    arm.target(world,.55,-.8);
    for(int step=0;step<600;++step)world.step(1./120);
    auto tip=arm.tip(world);
    auto camera=robotics::depth_scan(world,{.5,4,3},{1,-.5,-3},{0,1,0},12,8,.7,7);
    unsigned hits=0;for(const auto& ray:camera)hits+=ray.hit;
    std::cout<<std::fixed<<std::setprecision(5)
             <<"shoulder_rad="<<world.hinge_angle(arm.shoulder)<<" elbow_rad="<<world.hinge_angle(arm.elbow)
             <<" tip="<<tip.x<<','<<tip.y<<','<<tip.z<<" camera_hits="<<hits<<'/'<<camera.size()<<'\n';
    return finite(tip)&&std::abs(world.hinge_angle(arm.shoulder)-.55)<.07&&
         std::abs(world.hinge_angle(arm.elbow)+.8)<.07&&hits>0?0:1;
}

