#pragma once

#include "recording.hpp"

#include <optional>

namespace gait
{
struct Landmark2D
{
    float x, y, visibility, presence;
};

struct Detection
{
    uint32_t people = 0;
    std::array<Landmark2D, 33> points{};
};

class PoseBackend
{
public:
    PoseBackend(const fs::path &python, const fs::path &worker, const fs::path &model,
                const std::string &region, const fs::path &audit);
    ~PoseBackend();
    PoseBackend(const PoseBackend &) = delete;
    PoseBackend &operator=(const PoseBackend &) = delete;
    Detection detect(const rs2::video_frame &rgb, double relative_ms);
    const std::string &version() const { return version_; }

private:
    int connection_ = -1;
    pid_t worker_ = -1;
    int64_t previous_ms_ = -1;
    std::string version_;

    void close() noexcept;
    void receive(void *buffer, size_t count);
    void send(const void *buffer, size_t count);
};
}
