#include "gimbal.hpp"

#include <algorithm>
#include <cmath>

namespace gimbal {

Axis::Axis(AxisConfig config, AxisState initial)
    : config_(config), initial_state_(initial), state_(initial) {}

double Axis::step(double torque_command, double disturbance_torque, double dt) {
    if (!(dt > 0.0) || !std::isfinite(dt)) {
        return applied_torque_;
    }

    const double target =
        std::clamp(torque_command, -config_.torque_limit, config_.torque_limit);
    torque_limited_ = std::fabs(torque_command) >= config_.torque_limit;

    const double max_delta = config_.torque_rate_limit * dt;
    const double slew_target =
        std::clamp(target, applied_torque_ - max_delta, applied_torque_ + max_delta);
    slew_limited_ = slew_target != target;

    applied_torque_ = slew_target;
    const double acceleration =
        (applied_torque_ - config_.damping * state_.rate + disturbance_torque) /
        config_.inertia;

    // Semi-implicit Euler: update rate first, then integrate position with the
    // new rate. Stable enough for the small fixed timesteps used here.
    state_.rate += acceleration * dt;
    state_.angle += state_.rate * dt;
    return applied_torque_;
}

void Axis::reset() {
    state_ = initial_state_;
    applied_torque_ = 0.0;
    torque_limited_ = false;
    slew_limited_ = false;
}

}  // namespace gimbal
