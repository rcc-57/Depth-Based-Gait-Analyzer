#pragma once

#include "recording.hpp"

namespace gait
{
struct Pair
{
    size_t color_index, depth_index;
    double color_ms, depth_ms;
};

struct Pairing
{
    std::vector<Pair> pairs;
    std::array<size_t, 2> invalid{}, duplicates{}, unmatched{}, missing_numbers{}, in_interval{};
    std::optional<rs2_timestamp_domain> clock;
    double first_ms = 0, start_s = 0, end_s = 0, tolerance_ms = 0;
    size_t expected = 0;
};

Pairing pair_frames(const Recording &recording, double start_s = 0,
                    std::optional<double> end_s = std::nullopt);
}
