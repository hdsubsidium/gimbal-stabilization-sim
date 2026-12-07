#include "pid.hpp"
#include "test_framework.hpp"

using gimbal::Pid;
using gimbal::PidConfig;

namespace {

PidConfig proportional_only(double kp) {
    PidConfig config;
    config.kp = kp;
    config.ki = 0.0;
    config.kd = 0.0;
    config.output_limit = 100.0;
    config.integral_limit = 100.0;
    return config;
}

}  // namespace

TEST(pid_proportional_output_tracks_error) {
    Pid pid(proportional_only(2.0));

    CHECK_NEAR(pid.update(1.0, 0.25, 0.01), 1.5, 1e-12);
    CHECK_NEAR(pid.update(0.0, 0.5, 0.01), -1.0, 1e-12);
}

TEST(pid_output_is_clamped_to_actuator_limit) {
    PidConfig config = proportional_only(100.0);
    config.output_limit = 1.5;
    Pid pid(config);

    CHECK_NEAR(pid.update(1.0, 0.0, 0.01), 1.5, 1e-12);
    CHECK_NEAR(pid.update(-1.0, 0.0, 0.01), -1.5, 1e-12);
}

TEST(pid_accumulates_integral_against_steady_error) {
    PidConfig config = proportional_only(1.0);
    config.ki = 2.0;
    Pid pid(config);

    pid.update(1.0, 0.0, 0.1);
    CHECK_NEAR(pid.integral_term(), 0.2, 1e-12);
    pid.update(1.0, 0.0, 0.1);
    CHECK_NEAR(pid.integral_term(), 0.4, 1e-12);
}

TEST(pid_derivative_opposes_measured_motion) {
    PidConfig config = proportional_only(0.0);
    config.kd = 1.0;
    config.derivative_filter_hz = 0.0;  // filter disabled
    Pid pid(config);

    pid.update(0.0, 0.0, 0.01);
    pid.update(0.0, 0.10, 0.01);

    // Measurement rises by 10 rad/s; the derivative term must brake it.
    CHECK_NEAR(pid.derivative_term(), -10.0, 1e-9);
    CHECK_NEAR(pid.update(0.0, 0.10, 0.01), 0.0, 1e-12);
}

TEST(pid_derivative_does_not_kick_on_setpoint_change) {
    PidConfig config = proportional_only(2.0);
    config.kd = 0.5;
    config.derivative_filter_hz = 0.0;
    Pid pid(config);

    pid.update(0.0, 0.5, 0.01);
    pid.update(0.0, 0.5, 0.01);
    const double before = pid.derivative_term();

    // A setpoint step with a still measurement must not create a derivative
    // spike: derivative acts on the measurement only.
    const double output = pid.update(1.0, 0.5, 0.01);
    CHECK_NEAR(pid.derivative_term(), before, 1e-12);
    CHECK_NEAR(output, 1.0, 1e-12);
}

TEST(pid_derivative_is_low_pass_filtered) {
    PidConfig config = proportional_only(0.0);
    config.kd = 1.0;
    config.derivative_filter_hz = 10.0;
    Pid pid(config);

    pid.update(0.0, 0.0, 0.01);
    pid.update(0.0, 0.10, 0.01);

    const double tau = 1.0 / (2.0 * 3.14159265358979323846 * 10.0);
    const double alpha = 0.01 / (tau + 0.01);
    CHECK_NEAR(pid.derivative_term(), -10.0 * alpha, 1e-9);
}

TEST(pid_anti_windup_stops_integrating_while_saturated) {
    PidConfig config = proportional_only(1.0);
    config.ki = 10.0;
    config.output_limit = 1.0;
    config.integral_limit = 100.0;
    Pid pid(config);

    for (int i = 0; i < 200; ++i) {
        CHECK(pid.update(1.0, 0.0, 0.01) <= 1.0);
    }
    // Kp alone already commands the limit, so the integrator must not keep
    // piling up error while the actuator is pinned.
    CHECK(pid.integral_term() < 0.15);

    // Reversing the error must produce an immediate braking command instead of
    // first unwinding a large integral.
    const double reverse = pid.update(-1.0, 0.0, 0.01);
    CHECK(reverse <= -0.8);
}

TEST(pid_integral_is_clamped) {
    PidConfig config = proportional_only(0.0);
    config.ki = 100.0;
    config.output_limit = 1000.0;
    config.integral_limit = 0.5;
    Pid pid(config);

    for (int i = 0; i < 100; ++i) {
        pid.update(1.0, 0.0, 0.01);
    }
    CHECK_NEAR(pid.integral_term(), 0.5, 1e-12);
}

TEST(pid_uses_supplied_rate_measurement_for_derivative) {
    PidConfig config = proportional_only(0.0);
    config.kd = 1.0;
    config.derivative_filter_hz = 0.0;
    Pid pid(config);

    CHECK_NEAR(pid.update(0.0, 0.0, 5.0, 0.01), -5.0, 1e-12);
    CHECK_NEAR(pid.derivative_term(), -5.0, 1e-12);
}

TEST(pid_reset_clears_state) {
    PidConfig config = proportional_only(1.0);
    config.ki = 1.0;
    config.kd = 1.0;
    config.output_limit = 100.0;
    config.integral_limit = 100.0;
    Pid pid(config);

    pid.update(1.0, 0.0, 0.1);
    pid.update(1.0, 0.5, 0.1);
    CHECK(pid.integral_term() != 0.0);

    pid.reset();
    CHECK_NEAR(pid.integral_term(), 0.0, 1e-12);
    CHECK_NEAR(pid.derivative_term(), 0.0, 1e-12);

    // The first sample after reset establishes the derivative reference, so
    // only proportional and one integral step act on the -0.4 rad error.
    CHECK_NEAR(pid.update(0.0, 0.4, 0.01), -0.404, 1e-12);
    CHECK_NEAR(pid.derivative_term(), 0.0, 1e-12);
}
