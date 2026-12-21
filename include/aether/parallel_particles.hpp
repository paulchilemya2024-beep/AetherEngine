#pragma once
#include "aether/particles.hpp"
#include <memory>
namespace aether {
// Persistent CPU workers; one blocking call at a time. Does not own the caller's particle array.
class ParticleExecutor {
public:
    explicit ParticleExecutor(unsigned workers=0);
    ~ParticleExecutor();
    ParticleExecutor(const ParticleExecutor&)=delete;
    ParticleExecutor& operator=(const ParticleExecutor&)=delete;
    unsigned workers()const;
    void step(std::vector<Particle>& particles,float dt);
private:
    struct Impl;std::unique_ptr<Impl> impl_;
};
}
