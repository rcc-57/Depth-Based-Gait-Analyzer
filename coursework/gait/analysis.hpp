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
    WalkingProtocol protocol;
    std::string belt_input, setup, window_method;
    std::string pose_probe, pose_region = "full";
    bool steady = false;
    bool ankle_events = true;
    size_t overlay_step = 3;
};

inline bool same_camera(const Json &cal,const Json &trial)
{
    for (auto key:{"serial","color_profile","depth_profile"})
        if (!cal.contains(key) || !trial.contains(key) || cal.at(key)!=trial.at(key)) return false;
    return !cal.at("serial").empty();
}

void validate_participant(const std::string &code);
void write_json(const fs::path &path, const Json &json);
Json run_analysis(const fs::path &source, const fs::path &output, const Recording &recording,
                  const Pairing &pairing, const AnalysisOptions &options);
Json review(const Recording &, const Pairing &, size_t preview_step);
void fit_belt(const fs::path &,const fs::path &,const std::array<double,8> &pixels, const fs::path &check);
Json direction_checks(const std::vector<std::vector<Contact>> &passes,double fps);
Json summarize_walks(const std::vector<Json> &reports);
void fit_corridor(const fs::path &source, const fs::path &out, const std::array<float,6> &pixels);
void calibrate(const fs::path &source, const fs::path &output, double time_s,
               const std::array<float, 6> &pixels);
}
