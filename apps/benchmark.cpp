#include "aether/world.hpp"
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <random>
#include <iomanip>
using namespace aether;
int main(int argc,char** argv){
    int n=argc>1?std::atoi(argv[1]):1000, steps=argc>2?std::atoi(argv[2]):240;
    if(n<1||n>100000||steps<1||steps>100000){std::cerr<<"usage: aether_benchmark [bodies 1..100000] [steps 1..100000]\n";return 1;}
    World w({0,0,0},false);
    std::mt19937 rng(42);std::uniform_real_distribution<double> u(-1,1);
    double side=std::cbrt(double(n))*2;
    for(int i=0;i<n;++i)w.create({{side*u(rng),side*u(rng),side*u(rng)},{u(rng),u(rng),u(rng)},.5,1,.8});
    std::size_t candidates=0,contacts=0;
    auto start=std::chrono::steady_clock::now();
    for(int i=0;i<steps;++i){w.step(1./120);candidates+=w.stats().candidates;contacts+=w.stats().contacts;}
    double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    std::cout<<"bodies,steps,seconds,ms_per_step,steps_per_second,mean_candidates,mean_contacts\n"<<n<<','<<steps<<','<<std::fixed<<std::setprecision(5)<<elapsed<<','<<elapsed*1000/steps<<','<<steps/elapsed<<','<<double(candidates)/steps<<','<<double(contacts)/steps<<'\n';
}
