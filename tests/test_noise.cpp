#include "noise.hpp"
#include "test_framework.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

using gimbal::GaussianNoise;

TEST(noise_same_seed_is_reproducible) {
    GaussianNoise a(1234);
    GaussianNoise b(1234);
    for (int i = 0; i < 100; ++i) {
        CHECK(a.sample(0.7) == b.sample(0.7));
    }
}

TEST(noise_different_seeds_differ) {
    GaussianNoise a(1);
    GaussianNoise b(2);
    bool differs = false;
    for (int i = 0; i < 20; ++i) {
        if (a.sample(1.0) != b.sample(1.0)) {
            differs = true;
        }
    }
    CHECK(differs);
}

TEST(noise_uses_every_seed_bit) {
    // Multiplying the seed by a small channel count used to discard the top
    // bits, making these two seeds collide.
    GaussianNoise low(1);
    GaussianNoise high(std::uint64_t{1} | (std::uint64_t{1} << 63));
    bool differs = false;
    for (int i = 0; i < 20; ++i) {
        if (low.sample(1.0) != high.sample(1.0)) {
            differs = true;
        }
    }
    CHECK(differs);
}

TEST(noise_channels_get_distinct_streams) {
    std::vector<std::vector<double>> streams(4);
    for (std::uint64_t channel = 0; channel < streams.size(); ++channel) {
        GaussianNoise noise(gimbal::mix_seed(42, channel));
        for (int i = 0; i < 16; ++i) {
            streams[channel].push_back(noise.sample(1.0));
        }
    }
    for (std::size_t a = 0; a < streams.size(); ++a) {
        for (std::size_t b = a + 1; b < streams.size(); ++b) {
            CHECK(streams[a] != streams[b]);
        }
    }
}

TEST(noise_zero_sigma_is_zero) {
    GaussianNoise noise(7);
    for (int i = 0; i < 10; ++i) {
        CHECK(noise.sample(0.0) == 0.0);
    }
    CHECK(noise.sample(-1.0) == 0.0);
    CHECK(noise.sample(std::numeric_limits<double>::quiet_NaN()) == 0.0);
    CHECK(noise.sample(std::numeric_limits<double>::infinity()) == 0.0);
}

TEST(noise_mean_and_deviation_match_requested_sigma) {
    GaussianNoise noise(2026);
    constexpr int kSamples = 200000;
    constexpr double kSigma = 1.0;
    double sum = 0.0;
    double sum_squares = 0.0;
    double maximum = 0.0;
    for (int i = 0; i < kSamples; ++i) {
        const double value = noise.sample(kSigma);
        CHECK(std::isfinite(value));
        sum += value;
        sum_squares += value * value;
        maximum = std::max(maximum, std::fabs(value));
    }
    const double mean = sum / kSamples;
    const double variance = sum_squares / kSamples - mean * mean;
    CHECK(std::fabs(mean) < 0.02);
    CHECK(variance > 0.95);
    CHECK(variance < 1.05);
    CHECK(maximum < 6.0);
}
