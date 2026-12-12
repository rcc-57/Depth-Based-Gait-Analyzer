#pragma once

#include "metrics.hpp"
#include "pairing.hpp"

#include <nlohmann/json.hpp>

namespace gait
{
using Json = nlohmann::json;

struct AnalysisOptions
{
    fs::path python, model, floor_path, manual_path;
    std::string participant = "P001";
    bool walking_interval = false;
    size_t overlay_step = 3;
};

void validate_participant(const std::string &code);
void write_json(const fs::path &path, const Json &json);
Json run_analysis(const fs::path &source, const fs::path &output, const Recording &recording,
                  const Pairing &pairing, const AnalysisOptions &options);
void calibrate(const fs::path &source, const fs::path &output, double time_s,
               const std::array<float, 6> &pixels);
}
