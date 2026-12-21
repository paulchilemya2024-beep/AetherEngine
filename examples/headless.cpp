#include <aether/aether.hpp>
#include <iostream>
#include <cmath>
int main(){
    aether::Scene scene;
    aether::BodyDesc ball;ball.position={0,4,0};ball.restitution=.2;
    auto id=scene.create_body("falling ball",ball,{.2,.8,1});
    scene.create_visual("marker",aether::Shape::box,{{2,1,0},{},{.3,.3,.3}},{1,.7,.2});
    for(int i=0;i<480;++i)scene.step(1./120);
    auto items=scene.snapshot();for(const auto& i:items)std::cout<<scene.entity(i.entity).name<<" at "<<i.transform.position.x<<", "<<i.transform.position.y<<", "<<i.transform.position.z<<"\n";
    if(std::abs(scene.transform(id).position.y-.5)>.02)return 1;
    aether::robotics::Arm arm;auto solution=arm.inverse({2,3,1});
    if(!solution.reachable)return 2;
    std::cout<<"Aether "<<aether::version<<" | IK error "<<aether::length(arm.forward(solution.angles).tip-aether::Vec3{2,3,1})<<" m\n";
    return 0;
}
