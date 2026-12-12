#pragma once

#include <librealsense2/rs.hpp>

#include <array>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace gait
{
namespace fs = std::filesystem;
constexpr int color = 0;
constexpr int depth = 1;

struct Stamp
{
    uint64_t number;
    double ms;
    rs2_timestamp_domain domain;
    bool valid;
    float depth_units;
};

struct Recording
{
    std::array<std::vector<Stamp>, 2> frames;
    std::array<std::optional<int64_t>, 2> stored;
    std::array<int, 2> fps{};
    std::array<rs2_intrinsics, 2> intrinsics{};
    std::array<int, 2> stream_index{};
    rs2_extrinsics depth_to_color{};
    std::string name, firmware, usb;
    double duration_s = 0;
};

using OnFrame = std::function<void(int stream, size_t index, const rs2::video_frame &, const Stamp &)>;
Stamp describe_frame(int stream, const rs2::video_frame &frame, const rs2_intrinsics &intrinsics);
Recording read_recording(const fs::path &path, const OnFrame &on_frame = {}, bool check_db = true);
std::string info(const rs2::device &device, rs2_camera_info key);
std::string domain_name(rs2_timestamp_domain domain);
}
