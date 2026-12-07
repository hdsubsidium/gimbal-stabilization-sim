#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "gimbal.hpp"
#include "pid.hpp"
#include "sample.hpp"

namespace gimbal {

enum class Scenario {
    Stabilize,  // hold both axes at zero while the base is disturbed
    Step,       // command a pan step, then a tilt step
};

struct SimConfig {
    double duration_s = 8.0;
    double physics_hz = 1000.0;
    double control_hz = 200.0;
    double log_hz = 100.0;
    std::uint64_t seed = 42;

    // One-sigma sensor noise, expressed in the units the sensor reports.
    double noise_deg = 0.05;
    double noise_rate_dps = 0.5;

    Scenario scenario = Scenario::Stabilize;
    bool enable_control = true;

    double pan_step_deg = 10.0;
    double tilt_step_deg = -8.0;
    double pan_step_time_s = 1.0;
    double tilt_step_time_s = 2.0;

    AxisConfig pan_axis{.inertia = 0.025,
                        .damping = 0.02,
                        .torque_limit = 1.5,
                        .torque_rate_limit = 30.0};
    AxisConfig tilt_axis{.inertia = 0.018,
                         .damping = 0.015,
                         .torque_limit = 1.0,
                         .torque_rate_limit = 20.0};
    PidConfig pan_pid{.kp = 6.0,
                      .ki = 8.0,
                      .kd = 0.45,
                      .output_limit = 1.5,
                      .integral_limit = 1.0,
                      .derivative_filter_hz = 20.0};
    PidConfig tilt_pid{.kp = 5.0,
                       .ki = 6.0,
                       .kd = 0.30,
                       .output_limit = 1.0,
                       .integral_limit = 0.8,
                       .derivative_filter_hz = 20.0};
};

struct SimSummary {
    std::size_t samples = 0;  // CSV rows written
    // Error statistics and torque/saturation counts cover every physics step,
    // so they do not depend on log_hz. Saturated counts are step counts.
    double pan_rms_error_deg = 0.0;
    double pan_peak_error_deg = 0.0;
    double pan_max_torque_nm = 0.0;
    std::size_t pan_saturated_steps = 0;
    double tilt_rms_error_deg = 0.0;
    double tilt_peak_error_deg = 0.0;
    double tilt_max_torque_nm = 0.0;
    std::size_t tilt_saturated_steps = 0;
};

struct SimResult {
    std::vector<Sample> samples;
    SimSummary summary;
};

// Runs the fixed-step simulation. Throws std::invalid_argument for commands
// that cannot be simulated: non-finite or non-positive duration, impossible or
// non-finite rates, a sample rate that is not an integer divisor of the physics
// rate, an off-grid duration that is not a whole number of physics steps, or a
// duration beyond the documented step/sample caps.
SimResult run_simulation(const SimConfig& config);

}  // namespace gimbal
