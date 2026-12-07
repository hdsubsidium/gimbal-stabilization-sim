#pragma once

namespace gimbal {

struct PidConfig {
    double kp = 0.0;
    double ki = 0.0;
    double kd = 0.0;
    double output_limit = 1.0;
    double integral_limit = 1.0;
    double derivative_filter_hz = 20.0;
};

class Pid {
public:
    explicit Pid(PidConfig config);

    void reset();
    double update(double setpoint, double measurement, double dt);
    double update(double setpoint, double measurement, double measurement_rate,
                  double dt);

    double integral_term() const { return integral_; }
    double derivative_term() const { return derivative_; }
    const PidConfig& config() const { return config_; }

private:
    double update_impl(double setpoint, double measurement, double measurement_rate,
                       double dt);

    PidConfig config_;
    double integral_ = 0.0;
    double derivative_ = 0.0;
    double previous_measurement_ = 0.0;
    bool has_previous_ = false;
};

}  // namespace gimbal
