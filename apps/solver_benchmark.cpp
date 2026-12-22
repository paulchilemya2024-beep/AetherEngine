#include "aether/aether.hpp"
#include <chrono>
#include <iostream>
#include <iomanip>
#include <cstdlib>
#include <vector>
#include <stdexcept>
using namespace aether;
struct Result {double ms{};std::size_t matches{},max_workers{};World world;};
Result run(unsigned pairs,unsigned steps,SolverOptions options){
    World w;w.set_solver_options(options);
    for(unsigned i=0;i<pairs;++i){
        BodyDesc d;d.mass=0;d.shape=Shape::box;d.restitution=0;d.position={double(i%64)*3,0,double(i/64)*3};w.create(d);
        d.mass=1;d.shape=i%2?Shape::box:Shape::sphere;d.position.y=.95;d.orientation=Quat::axis_angle({0,1,0},.1);w.create(d);
    }
    std::size_t matches=0,workers=0;
    auto start=std::chrono::steady_clock::now();
    for(unsigned i=0;i<steps;++i){w.step(1./120);matches+=w.stats().warm_started;workers=std::max(workers,w.stats().narrowphase_workers);}
    double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count()/steps;
    return {ms,matches,workers,std::move(w)};
}
int main(int argc,char** argv){
 try{
    unsigned pairs=argc>1?std::stoul(argv[1]):1000,steps=argc>2?std::stoul(argv[2]):60,workers=argc>3?std::stoul(argv[3]):4;
    if(!pairs||pairs>10000||!steps||steps>10000||workers<1||workers>32)throw std::runtime_error("usage: aether_solver_benchmark [pairs 1..10000] [steps 1..10000] [workers 1..32]");
    std::cout<<"pairs,steps,warm,requested_workers,used_workers,median_ms_per_step,total_warm_matches,parallel_parity\n";
    for(bool warm:{false,true}){
        std::vector<double> s,p;std::size_t matches=0,used=0;
        for(int i=0;i<3;++i){
            Result a,b;
            if(i%2==0){a=run(pairs,steps,{warm,1});b=run(pairs,steps,{warm,workers});}
            else{b=run(pairs,steps,{warm,workers});a=run(pairs,steps,{warm,1});}
            for(unsigned j=0;j<a.world.bodies().size();++j){
                auto& x=a.world.body(j);auto& y=b.world.body(j);
                if(!finite(x.position)||!finite(x.velocity)||!finite(x.angular_velocity)||!finite(x.orientation)||length(x.position-y.position)!=0||length(x.velocity-y.velocity)!=0||length(x.angular_velocity-y.angular_velocity)!=0||x.orientation.w!=y.orientation.w||x.orientation.x!=y.orientation.x||x.orientation.y!=y.orientation.y||x.orientation.z!=y.orientation.z)throw std::runtime_error("serial/parallel state mismatch");
            }
            if(a.matches!=b.matches)throw std::runtime_error("cache mismatch");
            s.push_back(a.ms);p.push_back(b.ms);matches=a.matches;used=std::max(used,b.max_workers);
        }
        std::sort(s.begin(),s.end());std::sort(p.begin(),p.end());
        std::cout<<std::fixed<<std::setprecision(4)<<pairs<<','<<steps<<','<<warm<<",1,1,"<<s[1]<<','<<matches<<",PASS\n";
        std::cout<<pairs<<','<<steps<<','<<warm<<','<<workers<<','<<used<<','<<p[1]<<','<<matches<<",PASS\n";
    }
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}

