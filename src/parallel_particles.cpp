#include "aether/parallel_particles.hpp"
#include <algorithm>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <stdexcept>
namespace aether::detail {void step_range(Particle* data,std::size_t count,float dt);}
namespace aether {
struct ParticleExecutor::Impl {
    std::mutex lock,call_lock;std::condition_variable start,done;std::vector<std::thread> threads;
    Particle* data{};std::size_t size{},remaining{},generation{};float dt{};bool stopping{};
    explicit Impl(unsigned count){
        threads.reserve(count);
        try{for(unsigned i=0;i<count;++i)threads.emplace_back([this,i,count](){
            std::size_t seen=0;std::unique_lock guard(lock);
            for(;;){
                start.wait(guard,[&]{return stopping||generation!=seen;});if(stopping)return;
                seen=generation;auto first=size*i/count,last=size*(i+1)/count;auto* p=data;auto h=dt;
                guard.unlock();if(last>first)detail::step_range(p+first,last-first,h);guard.lock();
                if(--remaining==0)done.notify_one();
            }
        });}catch(...){shutdown();throw;}
    }
    void shutdown(){
        {std::lock_guard guard(lock);stopping=true;}start.notify_all();
        for(auto& t:threads)if(t.joinable())t.join();
    }
    ~Impl(){shutdown();}
};
ParticleExecutor::ParticleExecutor(unsigned count){
    if(count==0)count=std::clamp(std::thread::hardware_concurrency(),1u,32u);
    if(count>64)throw std::invalid_argument("worker count exceeds 64");
    impl_=std::make_unique<Impl>(count);
}
ParticleExecutor::~ParticleExecutor()=default;
unsigned ParticleExecutor::workers()const{return static_cast<unsigned>(impl_->threads.size());}
void ParticleExecutor::step(std::vector<Particle>& p,float dt){
    if(!(dt>0&&dt<=.1f))throw std::invalid_argument("invalid particle timestep");
    if(p.empty())return;
    std::lock_guard serialize(impl_->call_lock);
    std::unique_lock guard(impl_->lock);impl_->data=p.data();impl_->size=p.size();impl_->dt=dt;
    impl_->remaining=impl_->threads.size();++impl_->generation;impl_->start.notify_all();
    impl_->done.wait(guard,[&]{return impl_->remaining==0;});
}
}
