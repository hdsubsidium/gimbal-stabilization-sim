#include "csv.hpp"
#include "sim.hpp"
#include "test_framework.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using gimbal::run_simulation;
using gimbal::Sample;
using gimbal::Scenario;
using gimbal::SimConfig;
using gimbal::SimResult;

namespace {

SimConfig baseline() {
    SimConfig config;
    config.duration_s = 2.0;
    config.seed = 42;
    return config;
}

std::string to_csv(const SimResult& result) {
    std::string out = gimbal::csv_header();
    out.push_back('\n');
    for (const auto& sample : result.samples) {
        out += gimbal::csv_row(sample);
        out.push_back('\n');
    }
    return out;
}

}  // namespace

TEST(simulation_logs_the_configured_duration) {
    SimConfig config = baseline();
    config.duration_s = 1.0;
    config.physics_hz = 1000.0;
    config.log_hz = 100.0;
    const SimResult result = run_simulation(config);

    CHECK(result.samples.size() == 101);
    CHECK(result.summary.samples == 101);
    CHECK_NEAR(result.samples.front().time_s, 0.0, 1e-12);
    CHECK_NEAR(result.samples.back().time_s, 1.0, 1e-12);
    CHECK_NEAR(result.samples[1].time_s - result.samples[0].time_s, 0.01, 1e-12);
}

TEST(simulation_logs_a_final_partial_interval) {
    SimConfig config = baseline();
    config.duration_s = 1.005;
    config.physics_hz = 1000.0;
    config.log_hz = 100.0;
    const SimResult result = run_simulation(config);

    CHECK(result.samples.size() == 102);
    CHECK_NEAR(result.samples.back().time_s, 1.005, 1e-12);
}

TEST(simulation_is_byte_for_byte_repeatable) {
    const SimConfig config = baseline();
    const std::string first = to_csv(run_simulation(config));
    const std::string second = to_csv(run_simulation(config));
    CHECK(first == second);
    CHECK(first.size() > 100);
}

TEST(different_seed_changes_the_trace) {
    SimConfig config = baseline();
    config.duration_s = 1.0;
    config.noise_deg = 0.2;
    config.noise_rate_dps = 1.0;
    const std::string a = to_csv(run_simulation(config));
    config.seed = 43;
    const std::string b = to_csv(run_simulation(config));
    CHECK(a != b);
}

TEST(step_scenario_has_expected_references) {
    SimConfig config = baseline();
    config.scenario = Scenario::Step;
    config.duration_s = 3.0;
    config.pan_step_deg = 12.0;
    config.tilt_step_deg = -6.0;
    config.pan_step_time_s = 1.0;
    config.tilt_step_time_s = 2.0;
    const SimResult result = run_simulation(config);

    for (const auto& sample : result.samples) {
        const double expected_pan = sample.time_s >= 1.0 ? 12.0 : 0.0;
        const double expected_tilt = sample.time_s >= 2.0 ? -6.0 : 0.0;
        CHECK_NEAR(sample.pan_ref_deg, expected_pan, 1e-12);
        CHECK_NEAR(sample.tilt_ref_deg, expected_tilt, 1e-12);
    }
}

TEST(feedback_reduces_pointing_error_against_disturbances) {
    SimConfig config = baseline();
    config.duration_s = 8.0;
    config.scenario = Scenario::Stabilize;

    config.enable_control = false;
    const SimResult open_loop = run_simulation(config);
    config.enable_control = true;
    const SimResult closed_loop = run_simulation(config);

    CHECK(open_loop.summary.pan_rms_error_deg > 1.0);
    CHECK(closed_loop.summary.pan_rms_error_deg <
          0.4 * open_loop.summary.pan_rms_error_deg);
    CHECK(closed_loop.summary.pan_peak_error_deg <
          0.8 * open_loop.summary.pan_peak_error_deg);
    CHECK(closed_loop.summary.tilt_rms_error_deg <
          0.5 * open_loop.summary.tilt_rms_error_deg);
}

TEST(simulation_never_exceeds_actuator_torque_limits) {
    SimConfig config = baseline();
    config.duration_s = 6.0;
    config.pan_axis.torque_limit = 0.6;
    config.tilt_axis.torque_limit = 0.4;
    const SimResult result = run_simulation(config);

    CHECK(!result.samples.empty());
    for (const auto& sample : result.samples) {
        CHECK(std::fabs(sample.pan_torque_nm) <= 0.6 + 1e-12);
        CHECK(std::fabs(sample.tilt_torque_nm) <= 0.4 + 1e-12);
        CHECK(std::isfinite(sample.pan_angle_deg));
        CHECK(std::isfinite(sample.tilt_angle_deg));
    }
}

TEST(simulation_reports_actuator_saturation) {
    SimConfig config = baseline();
    config.duration_s = 4.0;
    config.pan_axis.torque_limit = 0.01;
    config.tilt_axis.torque_limit = 0.01;
    const SimResult result = run_simulation(config);

    CHECK(result.summary.pan_saturated_steps > 0);
    CHECK(result.summary.tilt_saturated_steps > 0);
    bool saw_pan_flag = false;
    for (const auto& sample : result.samples) {
        CHECK(std::fabs(sample.pan_torque_nm) <= 0.01 + 1e-12);
        CHECK(std::fabs(sample.tilt_torque_nm) <= 0.01 + 1e-12);
        saw_pan_flag = saw_pan_flag || sample.pan_saturated;
    }
    CHECK(saw_pan_flag);
}

TEST(invalid_configuration_is_rejected) {
    SimConfig config = baseline();
    config.duration_s = 0.0;
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    config = baseline();
    config.control_hz = 5000.0;  // faster than physics
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    config = baseline();
    config.log_hz = 333.0;  // not an integer divisor of physics_hz
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    config = baseline();
    config.noise_deg = -1.0;
    CHECK_THROWS(run_simulation(config), std::invalid_argument);
}

TEST(huge_and_non_finite_durations_are_rejected_before_allocation) {
    SimConfig config = baseline();
    config.duration_s = 1e12;  // far beyond any sane step count
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    config = baseline();
    config.duration_s = std::numeric_limits<double>::infinity();
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    config = baseline();
    config.duration_s = std::numeric_limits<double>::quiet_NaN();
    CHECK_THROWS(run_simulation(config), std::invalid_argument);
}

TEST(off_grid_and_sub_step_durations_are_rejected) {
    SimConfig config = baseline();
    config.duration_s = 1.0055;  // 1005.5 physics steps at 1 kHz
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    config = baseline();
    config.duration_s = 1e-9;  // much less than one physics step
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    // Exactly one physics step is the smallest legal duration.
    config = baseline();
    config.duration_s = 0.001;
    config.log_hz = 1000.0;
    const SimResult result = run_simulation(config);
    CHECK(result.samples.size() == 2);
    CHECK_NEAR(result.samples.back().time_s, 0.001, 1e-12);
}

TEST(summary_metrics_do_not_depend_on_log_rate) {
    SimConfig config = baseline();
    config.duration_s = 4.0;
    config.log_hz = 1000.0;
    const SimResult dense = run_simulation(config);

    config.log_hz = 10.0;
    const SimResult sparse = run_simulation(config);

    CHECK(dense.samples.size() == 4001);
    CHECK(sparse.samples.size() == 41);
    CHECK_NEAR(dense.summary.pan_rms_error_deg,
               sparse.summary.pan_rms_error_deg, 1e-12);
    CHECK_NEAR(dense.summary.pan_peak_error_deg,
               sparse.summary.pan_peak_error_deg, 1e-12);
    CHECK_NEAR(dense.summary.pan_max_torque_nm,
               sparse.summary.pan_max_torque_nm, 1e-12);
    CHECK(dense.summary.pan_saturated_steps ==
          sparse.summary.pan_saturated_steps);
    CHECK_NEAR(dense.summary.tilt_rms_error_deg,
               sparse.summary.tilt_rms_error_deg, 1e-12);
    CHECK_NEAR(dense.summary.tilt_peak_error_deg,
               sparse.summary.tilt_peak_error_deg, 1e-12);
    CHECK_NEAR(dense.summary.tilt_max_torque_nm,
               sparse.summary.tilt_max_torque_nm, 1e-12);
    CHECK(dense.summary.tilt_saturated_steps ==
          sparse.summary.tilt_saturated_steps);
}

TEST(summary_peak_is_not_limited_to_logged_samples) {
    SimConfig config = baseline();
    config.duration_s = 8.0;
    config.log_hz = 1.0;  // one CSV row per second
    const SimResult result = run_simulation(config);

    double sampled_peak = 0.0;
    for (const auto& sample : result.samples) {
        sampled_peak = std::max(
            sampled_peak,
            std::fabs(sample.pan_ref_deg - sample.pan_angle_deg));
    }
    CHECK(result.summary.pan_peak_error_deg > sampled_peak);
}

TEST(pid_output_limit_below_actuator_limit_is_respected) {
    SimConfig config = baseline();
    config.duration_s = 3.0;
    config.scenario = Scenario::Step;
    config.noise_deg = 0.0;
    config.noise_rate_dps = 0.0;
    config.pan_axis.torque_limit = 1.5;
    config.pan_pid.kp = 1e6;
    config.pan_pid.ki = 0.0;
    config.pan_pid.kd = 0.0;
    config.pan_pid.output_limit = 0.25;
    const SimResult result = run_simulation(config);

    for (const auto& sample : result.samples) {
        CHECK(std::fabs(sample.pan_torque_nm) <= 0.25 + 1e-12);
    }
    CHECK(result.summary.pan_max_torque_nm <= 0.25 + 1e-12);
    CHECK(result.summary.pan_max_torque_nm > 0.24);
}

TEST(pid_output_limit_above_actuator_limit_is_capped_by_actuator) {
    SimConfig config = baseline();
    config.duration_s = 3.0;
    config.scenario = Scenario::Step;
    config.noise_deg = 0.0;
    config.noise_rate_dps = 0.0;
    config.pan_axis.torque_limit = 0.3;
    config.pan_pid.kp = 1e6;
    config.pan_pid.ki = 0.0;
    config.pan_pid.kd = 0.0;
    config.pan_pid.output_limit = 5.0;
    const SimResult result = run_simulation(config);

    for (const auto& sample : result.samples) {
        CHECK(std::fabs(sample.pan_torque_nm) <= 0.3 + 1e-12);
    }
    CHECK(result.summary.pan_max_torque_nm <= 0.3 + 1e-12);
    CHECK(result.summary.pan_max_torque_nm > 0.29);
}

TEST(simulation_uses_the_full_64_bit_seed) {
    SimConfig config = baseline();
    config.duration_s = 1.0;
    config.noise_deg = 0.2;
    config.noise_rate_dps = 1.0;
    config.seed = 1;
    const std::string low_seed = to_csv(run_simulation(config));

    config.seed = std::uint64_t{1} | (std::uint64_t{1} << 63);
    const std::string high_seed = to_csv(run_simulation(config));
    CHECK(low_seed != high_seed);
}

TEST(non_finite_parameters_are_rejected) {
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();

    SimConfig config = baseline();
    config.noise_deg = inf;
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    config = baseline();
    config.noise_rate_dps = nan;
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    config = baseline();
    config.pan_axis.inertia = inf;
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    config = baseline();
    config.pan_axis.torque_limit = inf;
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    config = baseline();
    config.pan_pid.kp = nan;
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    config = baseline();
    config.tilt_pid.output_limit = inf;
    CHECK_THROWS(run_simulation(config), std::invalid_argument);

    config = baseline();
    config.pan_step_deg = inf;
    CHECK_THROWS(run_simulation(config), std::invalid_argument);
}
