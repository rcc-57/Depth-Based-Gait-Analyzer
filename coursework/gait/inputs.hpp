// License: Apache 2.0. See LICENSE file in root directory.
// Copyright(c) 2026 RealSense, Inc. All Rights Reserved.
#pragma once
#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <stdexcept>

namespace gait
{
inline std::optional<double> decimal(std::string text)
{
    std::replace(text.begin(), text.end(), ',', '.');
    if (text.empty() || text.find_first_not_of("0123456789.") != std::string::npos)
        return {};
    try
    {
        size_t used;
        double v = std::stod(text, &used);
        if (used == text.size() && std::isfinite(v))
            return v;
    }
    catch (const std::exception &) {}
    return {};
}

inline double belt_speed(const std::string &text)
{
    auto kmh = decimal(text);
    if (!kmh || *kmh / 3.6 <= 0)
        throw std::invalid_argument("Укажите положительную скорость полотна в км/ч или оставьте поле пустым");
    return *kmh / 3.6;
}
}
