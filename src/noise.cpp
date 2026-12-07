#include "noise.hpp"

#include <algorithm>
#include <cmath>

namespace gimbal {

namespace {
constexpr double kTwoPi = 6.283185307179586476925286766559;

// SplitMix64 finalizer: a bijective 64-bit mixer.
std::uint64_t splitmix64(std::uint64_t value) {
    value = (value ^ (value >> 30)) * 0xBF58476D1CE4E5B9ULL;
    value = (value ^ (value >> 27)) * 0x94D049BB133111EBULL;
    return value ^ (value >> 31);
}
}  // namespace

std::uint64_t mix_seed(std::uint64_t seed, std::uint64_t channel) {
    // Distinct channel offsets are multiples of an odd constant, and the
    // finalizer is bijective, so different channels map to different engine
    // seeds for a given user seed.
    return splitmix64(seed + channel * 0x9E3779B97F4A7C15ULL);
}

GaussianNoise::GaussianNoise(std::uint64_t seed) : engine_(seed) {}

double GaussianNoise::uniform_open01() {
    // 53 random bits give a double in [0, 1) without relying on the
    // implementation-defined std::uniform_real_distribution.
    return static_cast<double>(engine_() >> 11) * 0x1.0p-53;
}

double GaussianNoise::standard_normal() {
    if (has_spare_) {
        has_spare_ = false;
        return spare_;
    }

    // Box-Muller transform on two independent uniforms.
    const double u1 = std::max(uniform_open01(), 1e-300);
    const double u2 = uniform_open01();
    const double radius = std::sqrt(-2.0 * std::log(u1));
    const double angle = kTwoPi * u2;
    spare_ = radius * std::sin(angle);
    has_spare_ = true;
    return radius * std::cos(angle);
}

double GaussianNoise::sample(double sigma) {
    if (!(sigma > 0.0) || !std::isfinite(sigma)) {
        return 0.0;
    }
    return sigma * standard_normal();
}

}  // namespace gimbal
