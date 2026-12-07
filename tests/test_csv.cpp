#include "csv.hpp"
#include "test_framework.hpp"

#include <string>
#include <vector>

using gimbal::Sample;

namespace {

std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> fields;
    std::string current;
    for (const char c : line) {
        if (c == ',') {
            fields.push_back(current);
            current.clear();
        } else {
            current.push_back(c);
        }
    }
    fields.push_back(current);
    return fields;
}

Sample sample() {
    Sample s;
    s.time_s = 0.25;
    s.pan_ref_deg = 10.0;
    s.pan_angle_deg = 9.5;
    s.pan_rate_dps = -0.75;
    s.pan_torque_nm = 0.125;
    s.pan_saturated = true;
    s.tilt_ref_deg = -8.0;
    s.tilt_angle_deg = -7.25;
    s.tilt_rate_dps = 0.5;
    s.tilt_torque_nm = -0.25;
    s.tilt_saturated = false;
    return s;
}

}  // namespace

TEST(csv_header_lists_every_column) {
    const std::string header = gimbal::csv_header();
    CHECK(header ==
          "time_s,pan_ref_deg,pan_angle_deg,pan_rate_dps,pan_torque_nm,"
          "pan_saturated,tilt_ref_deg,tilt_angle_deg,tilt_rate_dps,"
          "tilt_torque_nm,tilt_saturated");
    CHECK(split_csv(header).size() == 11);
}

TEST(csv_row_is_fixed_precision_and_parseable) {
    const std::string row = gimbal::csv_row(sample());
    const auto fields = split_csv(row);
    CHECK(fields.size() == 11);
    CHECK(fields[0] == "0.250000");
    CHECK(fields[1] == "10.000000");
    CHECK(fields[2] == "9.500000");
    CHECK(fields[3] == "-0.750000");
    CHECK(fields[4] == "0.125000");
    CHECK(fields[5] == "1");
    CHECK(fields[6] == "-8.000000");
    CHECK(fields[10] == "0");
}

TEST(csv_rows_do_not_depend_on_stream_state) {
    const Sample s = sample();
    const std::string first = gimbal::csv_row(s);
    const std::string second = gimbal::csv_row(s);
    CHECK(first == second);
    CHECK(first.find('\n') == std::string::npos);
}
