#include "csv.hpp"

#include <iomanip>
#include <locale>
#include <sstream>

namespace gimbal {

std::string csv_header() {
    return "time_s,pan_ref_deg,pan_angle_deg,pan_rate_dps,pan_torque_nm,"
           "pan_saturated,tilt_ref_deg,tilt_angle_deg,tilt_rate_dps,"
           "tilt_torque_nm,tilt_saturated";
}

std::string csv_row(const Sample& sample) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::fixed << std::setprecision(6) << sample.time_s << ','
        << sample.pan_ref_deg << ',' << sample.pan_angle_deg << ','
        << sample.pan_rate_dps << ',' << sample.pan_torque_nm << ','
        << (sample.pan_saturated ? 1 : 0) << ',' << sample.tilt_ref_deg << ','
        << sample.tilt_angle_deg << ',' << sample.tilt_rate_dps << ','
        << sample.tilt_torque_nm << ',' << (sample.tilt_saturated ? 1 : 0);
    return out.str();
}

}  // namespace gimbal
