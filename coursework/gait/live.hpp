#pragma once

#include "recording.hpp"

namespace gait
{
void capture_live(const fs::path &directory, const std::string &participant, double seconds, bool record,
                  bool guided = false, const std::string &belt = {}, bool treadmill = false);
}
