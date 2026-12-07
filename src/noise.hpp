#pragma once

#include <cstdint>
#include <random>

namespace gimbal {

// Mixes a user seed with a sensor channel id into a well-distributed 64-bit
// engine seed. Every input bit affects the result, unlike `seed * channel`,
// which discards high bits on overflow.
std::uint64_t mix_seed(std::uint64_t seed, std::uint64_t channel);

// Deterministic Gaussian noise source.
//
// The engine's raw 64-bit output is mapped to an open unit interval and passed
// through a Box-Muller transform, so the same seed produces the same sequence
// with any standard library implementation.
class GaussianNoise {
public:
    explicit GaussianNoise(std::uint64_t seed);

    double sample(double sigma);

private:
    double uniform_open01();
    double standard_normal();

    std::mt19937_64 engine_;
    bool has_spare_ = false;
    double spare_ = 0.0;
};

}  // namespace gimbal
