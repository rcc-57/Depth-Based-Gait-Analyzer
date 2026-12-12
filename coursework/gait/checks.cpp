#include "metrics.hpp"
#include "pairing.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace gait;

namespace
{
void require(bool condition, const char *description)
{
    if (!condition)
        throw std::runtime_error(description);
}

bool near(std::optional<double> value,double expected)
{
    return value && std::abs(*value-expected) < 1e-8;
}

void check_pairs()
{
    Recording recording;
    recording.fps = {30,30};
    auto frame = [](uint64_t number,double ms, bool valid = true) {
        return Stamp{number,ms,RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME,valid,0.001f};
    };
    recording.frames[color] = {frame(1,1000),frame(2,1033),frame(3,1066),frame(4,1100),frame(5,1133,false),frame(6,1233)};
    recording.frames[depth] = {frame(0,967),frame(1,1001),frame(2,1034),frame(2,1034),frame(3,1065),frame(4,1101)};
    auto pair = pair_frames(recording);
    require(pair.pairs.size() == 4 && pair.pairs.front().depth_index == 1, "one-to-one minimum offset");
    require(pair.duplicates[depth] == 1 && pair.invalid[color] == 1, "duplicate and invalid samples");
    require(pair.unmatched[color] == 1 && pair.unmatched[depth] == 1 && pair.missing_numbers[color] == 1, "unmatched and number gap");
    require(pair.expected == 8, "window includes expected samples, not decoded count");
    auto trimmed = pair_frames(recording,0.04,0.11);
    require(trimmed.pairs.size() == 2, "explicit common interval");

    recording.frames[depth][1].domain = RS2_TIMESTAMP_DOMAIN_HARDWARE_CLOCK;
    require(!pair_frames(recording).clock, "mixed domains rejected");
    recording.frames[depth].clear();
    require(pair_frames(recording).pairs.empty(), "missing depth rejected");

    // A nearest greedy choice would give the only match for color frame 2 to color frame 1.
    recording.frames[color] = {frame(1,1033),frame(2,1065)};
    recording.frames[depth] = {frame(1,1000),frame(2,1035)};
    require(pair_frames(recording).pairs.size() == 2, "maximize matching before minimizing skew");
    std::cout << "synthetic pairing: deterministic, duplicates, gaps, interval, mixed clocks, absent depth\n";
}

void check_metrics()
{
    const std::vector<Contact> manual{{0,1,0,0.0},{0.5,2,1,0.3},{1.0,3,0,0.6},{1.5,4,1,0.9},{2.0,5,0,1.2}};
    const auto metrics = measure(manual,0.6);
    require(near(metrics.cadence,120) && near(metrics.step_time,0.5) && near(metrics.stride_time,1.0), "temporal arithmetic");
    require(near(metrics.speed,0.6) && near(metrics.step_length,0.3) && near(metrics.stride_length,0.6), "spatial arithmetic");
    require(near(metrics.time_asymmetry,0) && near(metrics.length_asymmetry,0), "symmetry arithmetic");
    auto different = manual;
    different.front().along_m.reset();
    require(!measure(different).step_length, "missing spatial value is not averaged away");
    different = manual;
    different[2].side = 1;
    require(!measure(different).cadence, "same side rejected");
    different = manual;
    different[2].time_s = 1.49;
    require(!measure(different).cadence, "irregular interval rejected");
    require(!measure({manual[0],manual[1]}).cadence, "fewer than three contacts rejected");

    different = manual;
    different[0].time_s += 0.05;
    different[1].time_s += 0.15;
    different.erase(different.begin()+2);
    different.push_back({2.25,8,1,{}});
    const auto comparison = compare_contacts(manual,different);
    require(comparison.matched == 4 && near(comparison.precision,0.8) && near(comparison.recall,0.8), "side/time one to one");
    require(near(comparison.timing_mae_s,0.05) && near(comparison.step_time_mae_s,0.05), "matched timing error");
    require(!comparison.cadence_error, "invalid estimated cadence remains unavailable");
    require(near(compare_contacts(manual,manual).cadence_error,0), "cadence comparison");
    std::cout << "synthetic metrics: 120 steps/min, 0.5 s step, 1 s stride, 0.3 m step, 0.6 m stride, 0.6 m/s\n";
}

void check_detector()
{
    const Floor floor{{0,0,0},{1,0,0},{0,1,0},{0,0,1}};
    std::vector<PoseSample> samples;
    for (uint64_t i = 0; i <= 151; ++i)
    {
        const double time = i/30.;
        PoseSample pose{time,i};
        pose.points[0] = Vec3{0.6*time,0.10,1.0};
        pose.points[1] = Vec3{0.6*time,-0.10,1.0};
        for (int side : {0,1})
        {
            const auto mod = (i+(side == 0 ? 15 : 0)) % 30;
            const double height = mod >= 24 ? 0.12 : 0.015;
            pose.points[6+side] = Vec3{0.6*time,0,height};
            pose.points[8+side] = Vec3{0.6*time+0.12,0,height+0.01};
        }
        samples.push_back(pose);
    }
    std::string reason;
    std::optional<double> speed;
    auto contacts = detect_contacts(smooth(samples),floor,reason,speed);
    require(reason.empty() && contacts.size()==10 && near(measure(contacts,speed).cadence,120),
            "detector reconstructs alternating synthetic contacts");
    require(near(speed,0.6),"known synthetic speed");
    for (size_t i = 40; i < 47; ++i)
        samples[i].points[6].reset();
    require(!smooth(samples)[42].points[6], "filter preserves missing data");
    reason.clear();
    speed.reset();
    require(detect_contacts(smooth(samples),floor,reason,speed).empty() && !reason.empty(), "trajectory gap rejects events");
    for (auto &sample : samples)
        sample.points[0] = sample.points[1] = Vec3{0,0,1};
    reason.clear();
    speed.reset();
    require(detect_contacts(samples,floor,reason,speed).empty() && !speed, "stationary periods rejected");
    std::cout << "synthetic detector: 10 contacts, insufficient foot track and stationary input guarded\n";
}
}

int main()
{
    try
    {
        check_pairs();
        check_metrics();
        check_detector();
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
