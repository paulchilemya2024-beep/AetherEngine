#include <aether/aether.hpp>
#include <iostream>
#include <chrono>
#include <iomanip>
#include <algorithm>
#include <string>
int main(int argc,char** argv){
 try{
    int n=argc>1?std::stoi(argv[1]):1000000,steps=argc>2?std::stoi(argv[2]):120,workers=argc>3?std::stoi(argv[3]):0,reps=argc>4?std::stoi(argv[4]):3;
    if(n<1||n>4000000||steps<1||steps>2000||workers<0||workers>64||reps<1||reps>20)throw std::invalid_argument("usage: aether_cpu_benchmark [count] [steps] [workers 0=auto] [repeats]");
    auto initial=aether::make_particles(n);aether::ParticleExecutor executor(workers);std::vector<double> single,multi;float worst=0;
    using clock=std::chrono::steady_clock;auto warm=initial;executor.step(warm,1.f/120);
    for(int r=0;r<reps;++r){
        auto a=initial,b=initial;
        auto serial=[&](){auto start=clock::now();for(int i=0;i<steps;++i)aether::step_particles(a,1.f/120);single.push_back(std::chrono::duration<double,std::milli>(clock::now()-start).count());};
        auto parallel=[&](){auto start=clock::now();for(int i=0;i<steps;++i)executor.step(b,1.f/120);multi.push_back(std::chrono::duration<double,std::milli>(clock::now()-start).count());};
        if(r%2){parallel();serial();}else{serial();parallel();}
        worst=std::max(worst,aether::particle_max_error(a,b));
    }
    auto median=[](auto v){std::sort(v.begin(),v.end());auto n=v.size();return n%2?v[n/2]:(v[n/2-1]+v[n/2])/2;};
    double s=median(single),m=median(multi);
    std::cout<<std::fixed<<std::setprecision(5)<<"particles,steps,workers,repeats,serial_median_ms,parallel_median_ms,speedup,max_abs_error\n"<<n<<','<<steps<<','<<executor.workers()<<','<<reps<<','<<s<<','<<m<<','<<s/m<<','<<worst<<'\n';
    return worst>.00001f?2:0;
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
