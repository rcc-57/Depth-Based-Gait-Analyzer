#include "metrics.hpp"
#include "inputs.hpp"
#include "treadmill.hpp"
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

void check_treadmill()
{
    for (auto bad:{"","   ","-3","nan","inf","0","3.4,5","1 km/h","0x2"})
    {
        bool refused=false;
        try { belt_speed(bad); } catch (const std::invalid_argument &) { refused=true; }
        require(refused,"invalid explicit belt speed");
    }
    require(near(belt_speed("3,6"),1) && near(belt_speed("3.6"),1),"decimal and SI conversion");
    Json source={{"serial","A"},{"color_profile",30},{"depth_profile",30}},other=source;
    other["serial"]="B";
    require(!same_camera(source,other) && same_camera(source,source),"stale calibration rejected");
    other=source; other["depth_profile"]=15;
    require(!same_camera(source,other),"profile change");
    Floor plane{{0,0,0},{1,0,0},{0,1,0},{0,0,1}};
    std::vector<PoseSample> poses;
    std::vector<Pixels> projected;
    for (int i=0;i<300;++i)
    {
        if (i==32 || i==173) continue;
        double t=i/30.;
        PoseSample pose{t,static_cast<uint64_t>(i)};
        Pixels pixel;
        for (int s:{0,1})
        {
            double phase=2*M_PI*t+s*M_PI;
            double x=.24*std::cos(phase);
            double z=std::sin(phase)<0?.10:.01;
            pose.points[s]=Vec3{0,0,1};
            pose.points[8+s]=Vec3{x+.12,0,z};
            pose.points[4+s]=Vec3{x,0,z+.1};
            pixel[s]=500;
            pixel[8+s]=500+300*(x+.12);
            pixel[4+s]=500+300*x;
        }
        poses.push_back(pose);
        projected.push_back(pixel);
    }
    AnalysisOptions options;
    options.protocol.treadmill=true;
    options.steady=true;
    options.setup="confirmed";
    auto calc=[&]{return treadmill_analysis(poses,projected,plane,options,false);};
    auto base=calc();
    require(near(base.cadence,120) && base.contacts.size()>=15 && near(measure(base.contacts).cadence,120)
        && !measure(base.contacts).step_length,"heel loss, dropped frames, timing without speed");
    options.protocol.belt_m_s=belt_speed("3,6");
    auto moving=calc();
    require(moving.cadence==base.cadence && moving.contacts.size()==base.contacts.size() &&
        near(measure(moving.contacts).step_length,.5) && near(measure(moving.contacts).stride_length,1) &&
        !measure(moving.contacts).speed,"single positive belt correction, no independent speed");
    options.protocol.belt_m_s=2;
    require(near(measure(calc().contacts).cadence,120) && near(measure(calc().contacts).step_length,1),"speed invariance");
    auto image=treadmill_analysis(poses,projected,{},options,false);
    require(near(image.cadence,120) && image.contacts.empty(),"projected rhythm only");
    require(!treadmill_analysis(poses,projected,plane,options,true).cadence,"multiple people");
    plane.along.x=-1;
    require(calc().contacts.empty(),"reversed forward axis");
    plane.along.x=1;
    options.setup="diagnostic";
    require(calc().contacts.empty(),"unconfirmed setup");
    options.setup="confirmed";
    options.steady=false;
    require(calc().contacts.empty(),"available window is not verified walking");
    options.steady=true;
    poses[6].points[8].reset();
    for (size_t i=116;i<124;++i) poses[i].points[8].reset();
    auto gap=calc();
    require(gap.trace[6]["L_filled"]==true && gap.trace[119]["L_filled"]==false &&
        gap.contacts.size()>=3 && (gap.contacts.front().frame>124 || gap.contacts.back().frame<116),
        "one hole flagged and long break splits contact runs");
    for (size_t i=0;i<poses.size();++i)
        for (int j:{4,8})
        {
            projected[i][j+1]=projected[i][j];
            poses[i].points[j+1]=poses[i].points[j];
        }
    require(!calc().cadence && calc().contacts.empty(),"side confusion rejected");
    for (auto &row:projected) row=projected.front();
    for (auto &p:poses) p.points=poses.front().points;
    require(!calc().cadence && calc().contacts.empty(),"stillness");
    std::cout<<"treadmill input, geometry, breaks, projections and speed invariance passed\n";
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
    auto treadmill = samples;
    for (auto &sample : treadmill)
        for (auto &point : sample.points)
            if (point)
                point->x -= 0.6 * sample.time_s;
    const auto timed = detect_contacts(treadmill,floor,reason,speed,{true,{}});
    const auto temporal = measure(timed,speed);
    require(!speed && reason.empty() && near(temporal.cadence,120) && !temporal.step_length &&
            !temporal.stride_length,"treadmill timing with unknown speed");
    const auto moving = detect_contacts(treadmill,floor,reason,speed,{true,0.6});
    const auto distances = measure(moving,speed);
    require(!speed && near(distances.step_length,0.3) && near(distances.stride_length,0.6),
            "belt displacement corrects contact coordinates without inventing measured speed");
    for (auto &sample : treadmill)
        for (int j = 6; j < 10; ++j)
            sample.points[j]->z = 0.015;
    require(detect_contacts(treadmill,floor,reason,speed,{true,0.6}).empty() && !reason.empty(),
            "a still person on the treadmill has no steps");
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
        check_treadmill();
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
