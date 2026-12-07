#pragma once

namespace gimbal {

struct AxisConfig {
    double inertia = 0.02;            // kg m^2
    double damping = 0.02;            // N m s/rad
    double torque_limit = 1.5;        // N m
    double torque_rate_limit = 20.0;  // N m/s
};

struct AxisState {
    double angle = 0.0;  // rad
    double rate = 0.0;   // rad/s
};

// One gimbal axis: a rigid rotor driven by a bounded torque actuator.
class Axis {
public:
    explicit Axis(AxisConfig config, AxisState initial = {});

    double step(double torque_command, double disturbance_torque, double dt);

    void reset();

    double angle() const { return state_.angle; }
    double rate() const { return state_.rate; }
    double applied_torque() const { return applied_torque_; }
    bool torque_limited() const { return torque_limited_; }
    bool slew_limited() const { return slew_limited_; }
    const AxisConfig& config() const { return config_; }

private:
    AxisConfig config_;
    AxisState initial_state_;
    AxisState state_;
    double applied_torque_ = 0.0;
    bool torque_limited_ = false;
    bool slew_limited_ = false;
};

}  // namespace gimbal
