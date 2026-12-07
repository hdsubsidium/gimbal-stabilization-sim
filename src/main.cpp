#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>

#include "csv.hpp"
#include "sim.hpp"

namespace {

struct Options {
    gimbal::SimConfig simulation;
    std::string output = "-";
    bool quiet = false;
};

void print_usage(std::ostream& out) {
    out << "Usage: gimbal_sim [options]\n"
           "\n"
           "Educational 2-axis camera gimbal stabilization simulator.\n"
           "Writes a deterministic CSV trace to stdout unless --output is given.\n"
           "\n"
           "Options:\n"
           "  --duration SEC        simulated time, whole physics steps (default 8)\n"
           "  --seed N              noise seed, unsigned 64-bit (default 42)\n"
           "  --physics-hz HZ       physics integration rate (default 1000)\n"
           "  --control-hz HZ       PID update rate (default 200)\n"
           "  --log-hz HZ           CSV sample rate (default 100)\n"
           "  --noise-deg DEG       angle sensor noise, 1 sigma (default 0.05)\n"
           "  --noise-rate-dps DPS  gyro noise, 1 sigma (default 0.5)\n"
           "  --scenario NAME       stabilize or step (default stabilize)\n"
           "  --open-loop           disable feedback, for comparison\n"
           "  --output PATH         CSV path, or - for stdout (default -)\n"
           "  --quiet               suppress the summary on stderr\n"
           "  --help                show this help\n";
}

[[noreturn]] void usage_error(const std::string& message) {
    std::cerr << "error: " << message << "\n\n";
    print_usage(std::cerr);
    std::exit(2);
}

double parse_double(const std::string& text, const std::string& option) {
    std::size_t consumed = 0;
    double value = 0.0;
    try {
        value = std::stod(text, &consumed);
    } catch (const std::exception&) {
        usage_error("invalid number '" + text + "' for " + option);
    }
    if (consumed != text.size() || !std::isfinite(value)) {
        usage_error("invalid number '" + text + "' for " + option);
    }
    return value;
}

std::uint64_t parse_seed(const std::string& text) {
    if (text.empty() || !std::isdigit(static_cast<unsigned char>(text.front()))) {
        usage_error("invalid seed '" + text + "'");
    }
    std::size_t consumed = 0;
    unsigned long long value = 0;
    try {
        value = std::stoull(text, &consumed);
    } catch (const std::exception&) {
        usage_error("invalid seed '" + text + "'");
    }
    if (consumed != text.size()) {
        usage_error("invalid seed '" + text + "'");
    }
    return static_cast<std::uint64_t>(value);
}

gimbal::Scenario parse_scenario(const std::string& text) {
    if (text == "stabilize") {
        return gimbal::Scenario::Stabilize;
    }
    if (text == "step") {
        return gimbal::Scenario::Step;
    }
    usage_error("unknown scenario '" + text + "' (use stabilize or step)");
}

const char* scenario_name(gimbal::Scenario scenario) {
    return scenario == gimbal::Scenario::Step ? "step" : "stabilize";
}

void print_summary(const Options& options, const gimbal::SimResult& result,
                   std::ostream& out) {
    std::ostringstream buf;
    buf.imbue(std::locale::classic());
    buf << "scenario=" << scenario_name(options.simulation.scenario)
        << " seed=" << options.simulation.seed
        << " samples=" << result.summary.samples << " duration=" << std::fixed
        << std::setprecision(3) << options.simulation.duration_s << "s\n";
    buf << std::fixed << std::setprecision(4);
    buf << "pan : rms=" << result.summary.pan_rms_error_deg
        << " deg peak=" << result.summary.pan_peak_error_deg
        << " deg max_torque=" << result.summary.pan_max_torque_nm
        << " Nm saturated=" << result.summary.pan_saturated_steps << " steps\n";
    buf << "tilt: rms=" << result.summary.tilt_rms_error_deg
        << " deg peak=" << result.summary.tilt_peak_error_deg
        << " deg max_torque=" << result.summary.tilt_max_torque_nm
        << " Nm saturated=" << result.summary.tilt_saturated_steps << " steps\n";
    out << buf.str();
}

}  // namespace

int main(int argc, char** argv) {
    Options options;

    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        auto next_value = [&](const std::string& option) -> std::string {
            if (i + 1 >= argc) {
                usage_error("missing value for " + option);
            }
            ++i;
            return argv[i];
        };

        if (argument == "--help" || argument == "-h") {
            print_usage(std::cout);
            return 0;
        } else if (argument == "--duration") {
            options.simulation.duration_s = parse_double(next_value(argument), argument);
        } else if (argument == "--seed") {
            options.simulation.seed = parse_seed(next_value(argument));
        } else if (argument == "--physics-hz") {
            options.simulation.physics_hz = parse_double(next_value(argument), argument);
        } else if (argument == "--control-hz") {
            options.simulation.control_hz = parse_double(next_value(argument), argument);
        } else if (argument == "--log-hz") {
            options.simulation.log_hz = parse_double(next_value(argument), argument);
        } else if (argument == "--noise-deg") {
            options.simulation.noise_deg = parse_double(next_value(argument), argument);
        } else if (argument == "--noise-rate-dps") {
            options.simulation.noise_rate_dps =
                parse_double(next_value(argument), argument);
        } else if (argument == "--scenario") {
            options.simulation.scenario = parse_scenario(next_value(argument));
        } else if (argument == "--open-loop") {
            options.simulation.enable_control = false;
        } else if (argument == "--output") {
            options.output = next_value(argument);
        } else if (argument == "--quiet") {
            options.quiet = true;
        } else {
            usage_error("unknown option '" + argument + "'");
        }
    }

    gimbal::SimResult result;
    try {
        result = gimbal::run_simulation(options.simulation);
    } catch (const std::invalid_argument& error) {
        std::cerr << "error: " << error.what() << "\n";
        return 2;
    }

    std::ofstream file;
    std::ostream* out = &std::cout;
    if (options.output != "-") {
        file.open(options.output, std::ios::out | std::ios::trunc);
        if (!file) {
            std::cerr << "error: cannot open '" << options.output << "' for writing\n";
            return 1;
        }
        out = &file;
    }

    *out << gimbal::csv_header() << '\n';
    for (const auto& sample : result.samples) {
        *out << gimbal::csv_row(sample) << '\n';
    }
    out->flush();
    if (!*out) {
        std::cerr << "error: failed while writing CSV output\n";
        return 1;
    }

    if (!options.quiet) {
        print_summary(options, result, std::cerr);
    }
    return 0;
}
