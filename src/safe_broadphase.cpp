#include "aether/safe_broadphase.hpp"
#include <algorithm>
#include <stdexcept>
namespace aether {
std::vector<CandidatePair> SafeBroadphase::operator()(const std::vector<Aabb>& b){
    std::vector<CandidatePair> ref;bool ready=false;
    if(verify_){ref=sweep_candidates(b);ready=true;}
    try{
        if(!provider_)throw std::runtime_error("accelerator unavailable");
        auto p=provider_(b);
        for(auto& i:p){if(i.a>=b.size()||i.b>=b.size()||i.a==i.b)throw std::runtime_error("bad candidate index");if(i.a>i.b)std::swap(i.a,i.b);}
        std::sort(p.begin(),p.end());p.erase(std::unique(p.begin(),p.end()),p.end());
        p.erase(std::remove_if(p.begin(),p.end(),[&](auto i){return !overlaps(b[i.a],b[i.b]);}),p.end());
        if(verify_&&p!=ref)throw std::runtime_error("CPU/GPU candidate mismatch");
        ++report_.accelerated;if(verify_)++report_.verified;report_.last_error.clear();return p;
    }catch(const std::exception& e){report_.last_error=e.what();++report_.fallbacks;}
    catch(...){report_.last_error="unknown accelerator failure";++report_.fallbacks;}
    if(!ready)ref=sweep_candidates(b);
    return ref;
}
}
