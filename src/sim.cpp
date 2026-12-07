#include "sim.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "noise.hpp"

namespace gimbal {

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr double kTwoPi = 6.283185307179586476925286766559;

// Hard bounds are checked before any cast or allocation, so an absurd duration
// fails with a clear error instead of aborting on an overflowing conversion or
// a huge allocation.
constexpr std::int64_t kMaxSimulationSteps = 5'000'000;
constexpr std::size_t kMaxLoggedSamples = 1'000'000;

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::invalid_argument(message);
    }
}

bool is_integer_ratio(double numerator, double denominator) {
    const double ratio = numerator / denominator;
    return std::isfinite(ratio) &&
           std::fabs(ratio - std::round(ratio)) < 1e-9;
}

// Converts duration to physics steps. The duration must land exactly on the
// fixed-step grid (a whole number of 1 / physics_hz steps); a partial final
// step is not silently rounded away.
std::int64_t total_steps_for(const SimConfig& config) {
    const double exact_steps = config.duration_s * config.physics_hz;
    require(std::isfinite(exact_steps), "duration * physics rate is not finite");
    require(exact_steps >= 1.0,
            "duration is shorter than one physics step");
    require(exact_steps <= static_cast<double>(kMaxSimulationSteps),
            "duration exceeds the simulation limit of " +
                std::to_string(kMaxSimulationSteps) + " physics steps");

    const double rounded = std::round(exact_steps);
    // The multiplication's own rounding error is far below a nanosecond-scale
    // fraction of a step; a genuinely off-grid duration is rejected.
    const double tolerance = 1e-9;
    require(std::fabs(exact_steps - rounded) <= tolerance,
            "duration must be a whole number of physics steps");
    return static_cast<std::int64_t>(rounded);
}

std::int64_t validate(const SimConfig& config) {
    require(std::isfinite(config.duration_s), "duration must be finite");
    require(config.duration_s > 0.0, "duration must be positive");
    require(std::isfinite(config.physics_hz), "physics rate must be finite");
    require(config.physics_hz > 0.0, "physics rate must be positive");
    require(std::isfinite(config.control_hz), "control rate must be finite");
    require(config.control_hz > 0.0, "control rate must be positive");
    require(std::isfinite(config.log_hz), "log rate must be finite");
    require(config.log_hz > 0.0, "log rate must be positive");
    require(config.control_hz <= config.physics_hz,
            "control rate cannot exceed physics rate");
    require(config.log_hz <= config.physics_hz,
            "log rate cannot exceed physics rate");
    require(is_integer_ratio(config.physics_hz, config.control_hz),
            "physics/control rate ratio must be an integer");
    require(is_integer_ratio(config.physics_hz, config.log_hz),
            "physics/log rate ratio must be an integer");
    require(config.physics_hz / config.control_hz <=
                static_cast<double>(kMaxSimulationSteps),
            "physics/control rate ratio is too large");
    require(config.physics_hz / config.log_hz <=
                static_cast<double>(kMaxSimulationSteps),
            "physics/log rate ratio is too large");
    require(std::isfinite(config.noise_deg), "angle noise must be finite");
    require(config.noise_deg >= 0.0, "angle noise cannot be negative");
    require(std::isfinite(config.noise_rate_dps), "rate noise must be finite");
    require(config.noise_rate_dps >= 0.0, "rate noise cannot be negative");
    require(std::isfinite(config.pan_step_deg), "pan step must be finite");
    require(std::isfinite(config.tilt_step_deg), "tilt step must be finite");
    require(std::isfinite(config.pan_step_time_s), "pan step time must be finite");
    require(std::isfinite(config.tilt_step_time_s), "tilt step time must be finite");

    for (const AxisConfig* axis : {&config.pan_axis, &config.tilt_axis}) {
        require(std::isfinite(axis->inertia) && axis->inertia > 0.0,
                "axis inertia must be finite and positive");
        require(std::isfinite(axis->damping) && axis->damping >= 0.0,
                "axis damping must be finite and non-negative");
        require(std::isfinite(axis->torque_limit) && axis->torque_limit > 0.0,
                "torque limit must be finite and positive");
        require(std::isfinite(axis->torque_rate_limit) &&
                    axis->torque_rate_limit > 0.0,
                "torque rate limit must be finite and positive");
    }
    for (const PidConfig* pid : {&config.pan_pid, &config.tilt_pid}) {
        require(std::isfinite(pid->kp), "PID kp must be finite");
        require(std::isfinite(pid->ki), "PID ki must be finite");
        require(std::isfinite(pid->kd), "PID kd must be finite");
        require(std::isfinite(pid->output_limit) && pid->output_limit > 0.0,
                "PID output limit must be finite and positive");
        require(std::isfinite(pid->integral_limit) && pid->integral_limit >= 0.0,
                "PID integral limit must be finite and non-negative");
        require(std::isfinite(pid->derivative_filter_hz) &&
                    pid->derivative_filter_hz >= 0.0,
                "derivative filter frequency must be finite and non-negative");
    }

    return total_steps_for(config);
}

double reference_deg(Scenario scenario, double time_s, double step_deg,
                     double step_time_s) {
    return scenario == Scenario::Step && time_s >= step_time_s ? step_deg : 0.0;
}

// Equivalent torque produced by platform motion, modelled as a slow sway plus
// a small high-frequency vibration. The three-second envelope represents the
// platform spinning up smoothly from rest, so the trace starts without a
// numerical jolt.
double pan_disturbance_nm(double time_s) {
    const double envelope = 1.0 - std::exp(-time_s / 3.0);
    return envelope * (0.12 * std::sin(kTwoPi * 0.70 * time_s) +
                       0.03 * std::sin(kTwoPi * 1.70 * time_s + 0.4));
}

double tilt_disturbance_nm(double time_s) {
    const double envelope = 1.0 - std::exp(-time_s / 3.0);
    return envelope * (0.03 * std::sin(kTwoPi * 0.45 * time_s + 0.9) +
                       0.012 * std::sin(kTwoPi * 1.20 * time_s));
}

struct ErrorStats {
    double sum_squares = 0.0;
    double peak = 0.0;
};

void add_error(ErrorStats& stats, double error_deg) {
    stats.sum_squares += error_deg * error_deg;
    stats.peak = std::max(stats.peak, std::fabs(error_deg));
}

}  // namespace

SimResult run_simulation(const SimConfig& config) {
    const std::int64_t total_steps = validate(config);

    const double dt = 1.0 / config.physics_hz;
    const std::int64_t control_every = static_cast<std::int64_t>(
        std::llround(config.physics_hz / config.control_hz));
    const std::int64_t log_every = static_cast<std::int64_t>(
        std::llround(config.physics_hz / config.log_hz));

    const std::int64_t log_intervals = total_steps / log_every;
    const bool has_partial_interval = total_steps % log_every != 0;
    const std::size_t sample_count =
        static_cast<std::size_t>(log_intervals) +
        (has_partial_interval ? 1U : 0U) + 1U;
    require(sample_count <= kMaxLoggedSamples,
            "duration/log rate would produce more than " +
                std::to_string(kMaxLoggedSamples) + " samples");

    Axis pan(config.pan_axis);
    Axis tilt(config.tilt_axis);

    PidConfig pan_pid_config = config.pan_pid;
    PidConfig tilt_pid_config = config.tilt_pid;
    // The controller must never ask for more than either its own configured
    // output limit or the actuator limit; the axis still rate-limits delivery.
    const double pan_output_limit =
        std::min(config.pan_pid.output_limit, config.pan_axis.torque_limit);
    const double tilt_output_limit =
        std::min(config.tilt_pid.output_limit, config.tilt_axis.torque_limit);
    pan_pid_config.output_limit = pan_output_limit;
    tilt_pid_config.output_limit = tilt_output_limit;
    pan_pid_config.integral_limit =
        std::min(pan_pid_config.integral_limit, pan_output_limit);
    tilt_pid_config.integral_limit =
        std::min(tilt_pid_config.integral_limit, tilt_output_limit);

    Pid pan_pid(pan_pid_config);
    Pid tilt_pid(tilt_pid_config);

    // Independent, deterministic noise streams per sensor channel. Mixing the
    // seed avoids collisions when seeds differ only in high bits.
    GaussianNoise pan_angle_noise(mix_seed(config.seed, 0));
    GaussianNoise pan_rate_noise(mix_seed(config.seed, 1));
    GaussianNoise tilt_angle_noise(mix_seed(config.seed, 2));
    GaussianNoise tilt_rate_noise(mix_seed(config.seed, 3));

    SimResult result;
    result.samples.reserve(sample_count);

    double pan_torque = 0.0;
    double tilt_torque = 0.0;
    bool pan_saturated = false;
    bool tilt_saturated = false;

    ErrorStats pan_stats;
    ErrorStats tilt_stats;
    double pan_max_torque = 0.0;
    double tilt_max_torque = 0.0;
    std::size_t pan_saturated_steps = 0;
    std::size_t tilt_saturated_steps = 0;

    auto control_at = [&](double time_s) {
        if (!config.enable_control) {
            pan_torque = 0.0;
            tilt_torque = 0.0;
            return;
        }
        const double pan_ref = reference_deg(config.scenario, time_s,
                                            config.pan_step_deg,
                                            config.pan_step_time_s);
        const double tilt_ref = reference_deg(config.scenario, time_s,
                                              config.tilt_step_deg,
                                              config.tilt_step_time_s);

        const double pan_angle_meas =
            pan.angle() + pan_angle_noise.sample(config.noise_deg * kDegToRad);
        const double pan_rate_meas =
            pan.rate() + pan_rate_noise.sample(config.noise_rate_dps * kDegToRad);
        const double tilt_angle_meas =
            tilt.angle() + tilt_angle_noise.sample(config.noise_deg * kDegToRad);
        const double tilt_rate_meas =
            tilt.rate() + tilt_rate_noise.sample(config.noise_rate_dps * kDegToRad);

        pan_torque = pan_pid.update(pan_ref * kDegToRad, pan_angle_meas,
                                    pan_rate_meas, 1.0 / config.control_hz);
        tilt_torque = tilt_pid.update(tilt_ref * kDegToRad, tilt_angle_meas,
                                      tilt_rate_meas, 1.0 / config.control_hz);
    };

    // Summary statistics are accumulated at every physics step, not just when a
    // CSV row is due, so log_hz cannot hide a peak or dilute the RMS.
    auto accumulate = [&](double time_s) {
        const double pan_ref = reference_deg(config.scenario, time_s,
                                            config.pan_step_deg,
                                            config.pan_step_time_s);
        const double tilt_ref = reference_deg(config.scenario, time_s,
                                              config.tilt_step_deg,
                                              config.tilt_step_time_s);
        add_error(pan_stats, pan_ref - pan.angle() * kRadToDeg);
        add_error(tilt_stats, tilt_ref - tilt.angle() * kRadToDeg);
        pan_max_torque =
            std::max(pan_max_torque, std::fabs(pan.applied_torque()));
        tilt_max_torque =
            std::max(tilt_max_torque, std::fabs(tilt.applied_torque()));
        if (pan_saturated) {
            ++pan_saturated_steps;
        }
        if (tilt_saturated) {
            ++tilt_saturated_steps;
        }
    };

    auto record = [&](double time_s) {
        Sample sample;
        sample.time_s = time_s;
        sample.pan_ref_deg = reference_deg(config.scenario, time_s,
                                          config.pan_step_deg,
                                          config.pan_step_time_s);
        sample.pan_angle_deg = pan.angle() * kRadToDeg;
        sample.pan_rate_dps = pan.rate() * kRadToDeg;
        sample.pan_torque_nm = pan.applied_torque();
        sample.pan_saturated = pan_saturated;
        sample.tilt_ref_deg = reference_deg(config.scenario, time_s,
                                           config.tilt_step_deg,
                                           config.tilt_step_time_s);
        sample.tilt_angle_deg = tilt.angle() * kRadToDeg;
        sample.tilt_rate_dps = tilt.rate() * kRadToDeg;
        sample.tilt_torque_nm = tilt.applied_torque();
        sample.tilt_saturated = tilt_saturated;
        result.samples.push_back(sample);
    };

    // Control at t = 0 and the initial state before any integration.
    control_at(0.0);
    accumulate(0.0);
    record(0.0);

    for (std::int64_t i = 0; i < total_steps; ++i) {
        const double time_s = static_cast<double>(i) * dt;
        if (i % control_every == 0 && i > 0) {
            control_at(time_s);
        }

        pan.step(pan_torque, pan_disturbance_nm(time_s), dt);
        tilt.step(tilt_torque, tilt_disturbance_nm(time_s), dt);
        pan_saturated = pan.torque_limited();
        tilt_saturated = tilt.torque_limited();

        const double next_time = static_cast<double>(i + 1) * dt;
        accumulate(next_time);
        if ((i + 1) % log_every == 0) {
            record(next_time);
        }
    }

    // Keep the last partial interval visible when duration * physics_hz is not
    // an exact multiple of the logging interval.
    if (has_partial_interval) {
        record(static_cast<double>(total_steps) * dt);
    }

    const double count = static_cast<double>(total_steps + 1);
    result.summary.samples = result.samples.size();
    result.summary.pan_rms_error_deg = std::sqrt(pan_stats.sum_squares / count);
    result.summary.pan_peak_error_deg = pan_stats.peak;
    result.summary.pan_max_torque_nm = pan_max_torque;
    result.summary.pan_saturated_steps = pan_saturated_steps;
    result.summary.tilt_rms_error_deg = std::sqrt(tilt_stats.sum_squares / count);
    result.summary.tilt_peak_error_deg = tilt_stats.peak;
    result.summary.tilt_max_torque_nm = tilt_max_torque;
    result.summary.tilt_saturated_steps = tilt_saturated_steps;

    return result;
}

}  // namespace gimbal
