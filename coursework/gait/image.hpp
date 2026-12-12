#pragma once

#include "recording.hpp"

namespace gait
{
struct Mark
{
    double x, y;
    bool left;
    bool metric;
    bool contact = false;
};

void save_jpeg(const fs::path &path, const rs2::video_frame &rgb, const std::vector<Mark> &marks = {});
}
