#pragma once

#include <string>

#include "sample.hpp"

namespace gimbal {

std::string csv_header();
std::string csv_row(const Sample& sample);

}  // namespace gimbal
