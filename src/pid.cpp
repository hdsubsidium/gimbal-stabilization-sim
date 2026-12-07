#include "pid.hpp"

#include <algorithm>

namespace gimbal {

namespace {
constexpr double kTwoPi = 6.283185307179586476925286766559;
}

Pid::Pid(PidConfig config) : config_(config) {}

void Pid::reset() {
    integral_ = 0.0;
    derivative_ = 0.0;
    previous_measurement_ = 0.0;
    has_previous_ = false;
}

double Pid::update(double setpoint, double measurement, double dt) {
    double measurement_rate = 0.0;
    if (dt > 0.0 && has_previous_) {
        measurement_rate = (measurement - previous_measurement_) / dt;
    }
    return update_impl(setpoint, measurement, measurement_rate, dt);
}

double Pid::update(double setpoint, double measurement, double measurement_rate,
                   double dt) {
    return update_impl(setpoint, measurement, measurement_rate, dt);
}

double Pid::update_impl(double setpoint, double measurement, double measurement_rate,
                        double dt) {
    const double error = setpoint - measurement;

    if (dt > 0.0) {
        double alpha = 1.0;
        if (config_.derivative_filter_hz > 0.0) {
            const double tau = 1.0 / (kTwoPi * config_.derivative_filter_hz);
            alpha = dt / (tau + dt);
        }
        const double target = -config_.kd * measurement_rate;
        derivative_ += alpha * (target - derivative_);
    }
    previous_measurement_ = measurement;
    has_previous_ = true;

    const double proportional = config_.kp * error;
    const double unsaturated = proportional + integral_ + derivative_;

    // Conditional integration: freeze the integrator when it would only push
    // an already saturated actuator further into saturation.
    const bool push_high = unsaturated > config_.output_limit && error > 0.0;
    const bool push_low = unsaturated < -config_.output_limit && error < 0.0;
    if (dt > 0.0 && !push_high && !push_low) {
        integral_ += config_.ki * error * dt;
        integral_ = std::clamp(integral_, -config_.integral_limit,
                               config_.integral_limit);
    }

    const double output = proportional + integral_ + derivative_;
    return std::clamp(output, -config_.output_limit, config_.output_limit);
}

}  // namespace gimbal
