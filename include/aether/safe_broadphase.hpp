#pragma once
#include "aether/broadphase.hpp"
#include <functional>
#include <utility>
#include <string>
namespace aether {
struct BroadphaseReport {std::size_t accelerated{},fallbacks{},verified{};std::string last_error;};
class SafeBroadphase {
public:
 using Provider=std::function<std::vector<CandidatePair>(const std::vector<Aabb>&)>;
 // Default verification is deliberately on. CPU reference cost is included.
 explicit SafeBroadphase(Provider candidate,bool verify=true):provider_(std::move(candidate)),verify_(verify){}
 std::vector<CandidatePair> operator()(const std::vector<Aabb>& bounds);
 const BroadphaseReport& report()const{return report_;}
private:
 Provider provider_;bool verify_;BroadphaseReport report_;
};
}
