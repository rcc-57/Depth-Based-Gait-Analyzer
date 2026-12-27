#pragma once

#include "geometry.hpp"

namespace gait
{
constexpr size_t joint_count = 10;
constexpr std::array<int, joint_count> landmark_ids{23,24,25,26,27,28,29,30,31,32};
constexpr std::array<const char *, joint_count> joint_names{
    "left_hip","right_hip","left_knee","right_knee","left_ankle","right_ankle",
    "left_heel","right_heel","left_foot_index","right_foot_index"};

struct FootFlow { double outer_m, center_m, similarity; };

// Mean absolute RGB differences to the previous exposure, in 8-bit levels.
struct FootMotion
{
    double forefoot, medial;
    double lateral = 0., lateral_core = 0.;
    std::optional<FootFlow> flow{};
};

struct PoseSample
{
    double time_s;
    uint64_t frame;
    std::array<std::optional<Vec3>, joint_count> points{};
    std::array<std::optional<FootMotion>, 2> motion{};
    std::array<std::optional<double>, 2> sole_edge_m{};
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
    // time_s may be between exposures. frame is the nearest RGB image.
    bool rgb_refined = false;
    bool prior_lead = false;
    bool lateral_refined = false;
    double phase_shift_s = 0.;
    size_t support_samples = 0;
    double support_spread_m = 0.;
    std::optional<double> sole_m{};
    size_t sole_samples = 0;
    double sole_spread_m = 0.;
    bool consensus_refined = false, pause_refined = false;
};

struct Displacement
{
    std::optional<double> heel, sole, selected;
    bool use_sole = false, stride_constrained = false;
    double edge_weight = 0.;
};
Displacement displacement(const Contact &prior, const Contact &now);
std::vector<Displacement> step_displacements(const std::vector<Contact> &contacts);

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
std::optional<double> step_mean(const std::vector<double> &values);
std::optional<double> step_asymmetry(const std::array<std::vector<double>,2> &sides);
// Frontal overground recordings. A forward ankle excursion is a proxy for
// initial contact. Estimate location separately, once the heel has settled.
std::vector<Contact> detect_ankle_contacts(const std::vector<PoseSample> &track, const Floor &floor,
                                           std::string &reason, std::optional<double> &speed,
                                           std::optional<double> corridor_m = {},
                                           const std::vector<PoseSample> &support_context = {});
Metrics measure(const std::vector<Contact> &contacts, std::optional<double> speed = {});
Agreement compare_contacts(const std::vector<Contact> &reference, const std::vector<Contact> &predicted);
}
