#pragma once

namespace gimbal {

// One logged simulation sample. Angles are degrees and torques newton-metres,
// which keeps the CSV readable without losing the simulator's SI internals.
struct Sample {
    double time_s = 0.0;
    double pan_ref_deg = 0.0;
    double pan_angle_deg = 0.0;
    double pan_rate_dps = 0.0;
    double pan_torque_nm = 0.0;
    bool pan_saturated = false;
    double tilt_ref_deg = 0.0;
    double tilt_angle_deg = 0.0;
    double tilt_rate_dps = 0.0;
    double tilt_torque_nm = 0.0;
    bool tilt_saturated = false;
};

}  // namespace gimbal
