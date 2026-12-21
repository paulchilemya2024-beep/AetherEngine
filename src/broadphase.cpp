#include "aether/broadphase.hpp"
#include <algorithm>
#include <numeric>
#include <limits>
#include <stdexcept>
namespace aether {
bool overlaps(const Aabb& a,const Aabb& b){return a.min.x<=b.max.x&&b.min.x<=a.max.x&&a.min.y<=b.max.y&&b.min.y<=a.max.y&&a.min.z<=b.max.z&&b.min.z<=a.max.z;}
std::vector<CandidatePair> sweep_candidates(const std::vector<Aabb>& bounds){
    if(bounds.size()>std::numeric_limits<std::uint32_t>::max())throw std::invalid_argument("too many bounds");
    std::vector<std::uint32_t> order(bounds.size());std::iota(order.begin(),order.end(),0);
    for(auto b:bounds)if(!finite(b.min)||!finite(b.max)||b.min.x>b.max.x||b.min.y>b.max.y||b.min.z>b.max.z)throw std::invalid_argument("invalid AABB");
    std::sort(order.begin(),order.end(),[&](auto a,auto b){return bounds[a].min.x==bounds[b].min.x?a<b:bounds[a].min.x<bounds[b].min.x;});
    std::vector<CandidatePair> pairs;
    for(std::size_t i=0;i<order.size();++i)for(std::size_t j=i+1;j<order.size();++j){
        auto a=order[i],b=order[j];if(bounds[b].min.x>bounds[a].max.x)break;
        if(overlaps(bounds[a],bounds[b]))pairs.push_back({std::min(a,b),std::max(a,b)});
    }
    std::sort(pairs.begin(),pairs.end());return pairs;
}
}
