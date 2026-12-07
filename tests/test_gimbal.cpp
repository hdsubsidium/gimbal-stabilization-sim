#include "gimbal.hpp"
#include "test_framework.hpp"

#include <cmath>
#include <limits>

using gimbal::Axis;
using gimbal::AxisConfig;
using gimbal::AxisState;

namespace {

AxisConfig ideal_config() {
    AxisConfig config;
    config.inertia = 2.0;
    config.damping = 0.0;
    config.torque_limit = 100.0;
    config.torque_rate_limit = 10000.0;
    return config;
}

}  // namespace

TEST(axis_torque_command_is_bounded) {
    AxisConfig config = ideal_config();
    config.torque_limit = 1.5;
    Axis axis(config);

    axis.step(50.0, 0.0, 0.001);
    CHECK_NEAR(axis.applied_torque(), 1.5, 1e-12);
    CHECK(axis.torque_limited());

    axis.step(-50.0, 0.0, 0.001);
    CHECK_NEAR(axis.applied_torque(), -1.5, 1e-12);
    CHECK(axis.torque_limited());
}

TEST(axis_torque_command_rate_is_limited) {
    AxisConfig config = ideal_config();
    config.torque_limit = 100.0;
    config.torque_rate_limit = 10.0;
    Axis axis(config);

    axis.step(100.0, 0.0, 0.01);
    CHECK_NEAR(axis.applied_torque(), 0.1, 1e-12);
    CHECK(axis.slew_limited());

    axis.step(100.0, 0.0, 0.01);
    CHECK_NEAR(axis.applied_torque(), 0.2, 1e-12);
}

TEST(axis_constant_torque_accelerates_rigid_body) {
    Axis axis(ideal_config());
    const double dt = 0.001;
    for (int i = 0; i < 1000; ++i) {
        axis.step(1.0, 0.0, dt);
    }
    // a = tau / J = 0.5 rad/s^2; after 1 s v = 0.5 rad/s.
    CHECK_NEAR(axis.rate(), 0.5, 1e-9);
    // Semi-implicit Euler: x = a * dt^2 * N(N+1)/2.
    CHECK_NEAR(axis.angle(), 0.25025, 1e-9);
}

TEST(axis_viscous_damping_limits_rate) {
    AxisConfig config = ideal_config();
    config.damping = 0.5;
    Axis axis(config);

    for (int i = 0; i < 100000; ++i) {
        axis.step(1.0, 0.0, 0.001);
    }
    // Steady state: torque = damping * rate.
    CHECK_NEAR(axis.rate(), 2.0, 1e-6);
}

TEST(axis_disturbance_torque_moves_axis) {
    Axis axis(ideal_config());

    for (int i = 0; i < 1000; ++i) {
        axis.step(0.0, 0.2, 0.001);
    }
    CHECK(axis.angle() > 0.0);
    CHECK(axis.rate() > 0.0);
}

TEST(axis_reset_restores_initial_state) {
    AxisConfig config = ideal_config();
    Axis axis(config, AxisState{0.3, -0.2});

    axis.step(5.0, 0.1, 0.001);
    CHECK(axis.angle() != 0.3);

    axis.reset();
    CHECK_NEAR(axis.angle(), 0.3, 1e-12);
    CHECK_NEAR(axis.rate(), -0.2, 1e-12);
    CHECK_NEAR(axis.applied_torque(), 0.0, 1e-12);
}

TEST(axis_non_positive_timestep_is_ignored) {
    Axis axis(ideal_config());
    axis.step(1.0, 0.0, 0.0);
    axis.step(1.0, 0.0, -0.01);
    axis.step(1.0, 0.0, std::numeric_limits<double>::quiet_NaN());
    axis.step(1.0, 0.0, std::numeric_limits<double>::infinity());
    CHECK_NEAR(axis.angle(), 0.0, 1e-12);
    CHECK_NEAR(axis.rate(), 0.0, 1e-12);
    CHECK_NEAR(axis.applied_torque(), 0.0, 1e-12);
}
