#pragma once
#include "aether/math.hpp"
#include <vector>
#include <cstdint>
namespace aether {
struct CandidatePair {std::uint32_t a,b;bool operator==(const CandidatePair&)const=default;bool operator<(const CandidatePair& p)const{return a<p.a||(a==p.a&&b<p.b);}};
bool overlaps(const Aabb& a,const Aabb& b);
std::vector<CandidatePair> sweep_candidates(const std::vector<Aabb>& bounds);
}
