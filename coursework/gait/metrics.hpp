#pragma once

#include "geometry.hpp"

namespace gait
{
constexpr size_t joint_count = 10;
constexpr std::array<int, joint_count> landmark_ids{23,24,25,26,27,28,29,30,31,32};
constexpr std::array<const char *, joint_count> joint_names{
    "left_hip","right_hip","left_knee","right_knee","left_ankle","right_ankle",
    "left_heel","right_heel","left_foot_index","right_foot_index"};

struct PoseSample
{
    double time_s;
    uint64_t frame;
    std::array<std::optional<Vec3>, joint_count> points{};
};

struct WalkingProtocol
{
    bool treadmill = false;
    std::optional<double> belt_m_s;
};

struct Contact
{
    double time_s;
    uint64_t frame;
    int side; // 0 left, 1 right
    std::optional<double> along_m;
};

struct Metrics
{
    std::optional<double> cadence, step_time, stride_time, step_length, stride_length, speed,
        time_asymmetry, length_asymmetry;
    std::array<std::vector<double>, 2> step_times, step_lengths;
    std::vector<double> stride_times, stride_lengths;
};

struct Agreement
{
    size_t reference = 0, predicted = 0, matched = 0;
    std::optional<double> precision, recall, timing_mae_s, cadence_error,
        step_time_mae_s, stride_time_mae_s;
};

std::vector<PoseSample> smooth(const std::vector<PoseSample> &input);
std::vector<Contact> detect_contacts(const std::vector<PoseSample> &track, const Floor &floor,
                                     std::string &reason, std::optional<double> &speed,
                                     const WalkingProtocol &protocol = {});
Metrics measure(const std::vector<Contact> &contacts, std::optional<double> speed = {});
Agreement compare_contacts(const std::vector<Contact> &reference, const std::vector<Contact> &predicted);
}
