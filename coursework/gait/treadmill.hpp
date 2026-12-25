// License: Apache 2.0. See LICENSE file in root directory.
// Copyright(c) 2026 RealSense, Inc. All Rights Reserved.
#pragma once
#include "analysis.hpp"

namespace gait
{
using Pixels = std::array<std::optional<double>,joint_count>;
struct Treadmill
{
    Json fits=Json::array(), candidates=Json::array(), trace=Json::array();
    std::vector<Contact> contacts;
    std::optional<double> cadence;
    std::string reason, frequency_reason, method;
};
Treadmill treadmill_analysis(const std::vector<PoseSample> &,const std::vector<Pixels> &,
                              const std::optional<Floor> &,const AnalysisOptions &,bool multiple);
}
