#pragma once
#include "aether/broadphase.hpp"
#include <memory>
#include <string>
namespace aether {
// Optional NVIDIA backend. Link Aether::cuda or libaether_cuda.a; not part of CPU archive.
class CudaBroadphase {
public:
 explicit CudaBroadphase(std::size_t max_pairs=8000000);
 ~CudaBroadphase();
 CudaBroadphase(const CudaBroadphase&)=delete;
 CudaBroadphase& operator=(const CudaBroadphase&)=delete;
 std::vector<CandidatePair> candidates(const std::vector<Aabb>& bounds);
 std::string device_name()const;
private:
 struct Impl;std::unique_ptr<Impl> impl_;
};
}
