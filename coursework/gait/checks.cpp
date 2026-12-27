#include "metrics.hpp"
#include "inputs.hpp"
#include "treadmill.hpp"
#include "pairing.hpp"

#include <cmath>
#include <iostream>
#include <sstream>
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

void check_depth_profile()
{
    const std::string points="0 1 4\n0 1 2\n0.7 1 2\n";
    std::istringstream legacy(points), adjusted(points+"inverse_depth_offset 0.025\n");
    require(parse_floor(legacy).inverse_depth_offset==0 && correct_depth(4.,0.)==4.,"legacy depth unchanged");
    auto f=parse_floor(adjusted);
    require(near(correct_depth(4.,f.inverse_depth_offset),4./1.1) &&
            near(correct_depth(2.,f.inverse_depth_offset),2./1.05),"inverse depth profile");
    for (auto tail:{"inverse_depth_offset","inverse_depth_offset -0.5","inverse_depth_offset nan",
                    "inverse_depth_offset 0.02 extra","invalid 0.02"})
    {
        std::istringstream in(points+tail);
        bool failed=false;
        try { parse_floor(in); } catch(const std::runtime_error &) {failed=true;}
        require(failed,"reject malformed correction");
    }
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
    // Vary time and length independently. This tests the arithmetic after
    // detection, without attributing model precision to the camera.
    for (bool unequal_time:{false,true})
        for (bool unequal_length:{false,true})
        {
            std::vector<Contact> events{{0,0,0,0.}};
            uint64_t frame=0;
            double position=0.;
            for (int step=1;step<=10;++step)
            {
                const int side=step%2;
                frame+=unequal_time ? (side ? 21 : 15) : 18;
                position+=unequal_length ? (side ? .7 : .5) : .6;
                events.push_back({frame/30.,frame,side,position});
            }
            const auto m=measure(events);
            require(near(m.cadence,100) && near(m.step_time,.6) && near(m.step_length,.6) &&
                    near(m.time_asymmetry,unequal_time ? 100./3 : 0.) &&
                    near(m.length_asymmetry,unequal_length ? 100./3 : 0.),
                    "independent time and length asymmetry on eleven contacts");
            for (int side:{0,1})
            {
                require(m.step_times[side].size()==5 && m.step_lengths[side].size()==5 &&
                        near(step_mean(m.step_times[side]),unequal_time ? (side ? .7 : .5) : .6) &&
                        near(step_mean(m.step_lengths[side]),unequal_length ? (side ? .7 : .5) : .6),
                        "step belongs to the side ending the interval");
            }
        }
    const std::vector<Contact> manual{{0,1,0,0.0},{0.5,2,1,0.3},{1.0,3,0,0.6},{1.5,4,1,0.9},{2.0,5,0,1.2}};
    const auto metrics = measure(manual,0.6);
    require(near(metrics.cadence,120) && near(metrics.step_time,0.5) && near(metrics.stride_time,1.0), "temporal arithmetic");
    require(near(metrics.speed,0.6) && near(metrics.step_length,0.3) && near(metrics.stride_length,0.6), "spatial arithmetic");
    require(near(metrics.time_asymmetry,0) && near(metrics.length_asymmetry,0), "symmetry arithmetic");
    auto shoe=manual;
    for (auto &e:shoe) e.sole_m=*e.along_m+.20;
    shoe[1].along_m=.38;
    shoe[2].sole_m=.81;
    const auto steps=step_displacements(shoe);
    require(steps[1].stride_constrained && steps[2].stride_constrained &&
            near(*steps[1].selected+*steps[2].selected,.60) && !steps[3].use_sole,
            "opposite residuals conserve a measured same-foot stride");
    auto mixed=shoe[1];
    mixed.along_m=.35;
    auto blend=displacement(shoe[0],mixed);
    require(near(blend.edge_weight,16./27) && near(blend.selected,.35-.05*16./27),
            "interpolate squared disagreement between the two plateau tolerances");
    auto tight=std::vector<Contact>(shoe.begin(),shoe.begin()+3);
    for (auto &e:tight) { e.sole_samples=4; e.sole_spread_m=.01; e.support_spread_m=.04; }
    tight[1].along_m=.32; tight[2].sole_m=.80;
    require(near(step_displacements(tight)[1].selected,.30),"consistent stride and stable sole");
    tight[1].sole_spread_m=.05;
    require(near(step_displacements(tight)[1].selected,.32),"no split with unstable edge");
    auto lost=shoe;
    lost[1].sole_m.reset();
    require(near(displacement(lost[0],lost[1]).selected,.38),"no cross-landmark subtraction");
    lost[1].along_m.reset();
    require(!measure(lost).step_length,"edge cannot replace an absent support");
    auto end=shoe[2]; end.along_m=.71;
    require(near(displacement(manual[0],end).selected,.71) &&
            near(displacement(shoe[0],end).selected,.61),"edge displacement requires two observed edges");
    require(direction_checks({shoe,shoe},30)["length"]["status"]=="position_sensitive",
            "conflicting length witnesses suppress a direction claim");
    require(direction_checks({manual,manual},30)["length"]["status"]=="missing_edge",
            "no spatial validation without an optical witness");
    auto shortPass=std::vector<Contact>(manual.begin(),manual.begin()+3);
    require(direction_checks({shortPass},30)["time"]["status"]=="insufficient_steps",
            "one interval per side is descriptive only");
    auto late=shortPass;
    late[1].time_s=.61;
    auto early=shortPass;
    early[1].time_s=.46;
    require(direction_checks({late,early},30)["time"]["status"]=="pass_sensitive" &&
            direction_checks({late,late},30)["time"]["stable"]==true &&
            direction_checks({shortPass,shortPass},30)["time"]["status"]=="frame_sensitive",
            "timing checks separate single-frame and leave-one-pass-out sensitivity");
    auto swapped=late;
    for (auto &e:swapped) e.side=1-e.side;
    auto order=direction_checks({late,late,late,swapped},30)["time"];
    require(order["status"]=="order_sensitive" && order["stable"]==false &&
            order["by_first_contact"]["L"]["passes"]==3 &&
            order["by_first_contact"]["R"]["passes"]==1 &&
            order["leave_one_out"]["max"].get<double>()<0.,
            "first-contact reversal can survive individual pass omissions");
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

void check_series()
{
    Json pass={{"session_id","walk1"},{"source","1.db3"},{"participant","TEST"},{"analysis_id","a"},
        {"algorithm_version","test"},{"reason",""},{"status","experimental_metrics"},{"usable_ratio",.95},
        {"quality",{{"frames_multiple_people",0}}},
        {"settings",{{"walking_mode","overground"},{"walking_interval",true},{"floor",Json::object()},
            {"calibration",{{"mode","overground"},{"sha256","same"}}},{"model_sha256","model"},
            {"mediapipe","test"},{"profile_fps",{30,30}},{"event_origin_ms",100.0}}}};
    for (int i=0;i<3;++i)
        pass["contacts"].push_back({{"side",i==1?"R":"L"},{"time_s",i==0?0.0:i==1?.7:1.2},
                                     {"frame",i},{"along_m",i==0?0.0:i==1?.5:1.2}});
    auto other=pass;
    other["session_id"]="walk2"; other["source"]="2.db3"; other["settings"]["event_origin_ms"]=20000.;
    auto rejected=other;
    rejected["session_id"]="walk3"; rejected["source"]="3.db3"; rejected["settings"]["event_origin_ms"]=40000.;
    rejected["status"]="insufficient"; rejected["reason"]="gap"; rejected["contacts"]=Json::array();
    auto result=summarize_walks({pass,other,rejected});
    auto t=result.at("step_time_s"),l=result.at("step_length_m");
    require(result.at("accepted")==2 && result.at("total")==3 && result.at("spatial")==2,"series retains refusals");
    require(t["L"]["n"]==2 && t["R"]["n"]==2 && near(t["L"]["mean"].get<double>(),.5) &&
            near(t["R"]["mean"].get<double>(),.7) && near(t["asymmetry_pct"].get<double>(),100./3),
            "no inter-pass step, correct time and side");
    require(near(l["L"]["mean"].get<double>(),.7) && near(l["R"]["mean"].get<double>(),.5),
            "no inter-pass displacement");
    require(summarize_walks({pass})["step_length_m"]["asymmetry_pct"].is_null(),"short pass has no asymmetry");
    require(summarize_walks({rejected})["step_time_s"]["L"]["mean"].is_null(),"refusals do not produce zero");
    auto optical=pass;
    optical["settings"]["contact_method"]="ankle_consensus_v7";
    for (auto &e:optical["contacts"])
    {
        e["sole_m"]=.2+.6*e["frame"].get<int>();
        e["sole_samples"]=4;
        e["sole_spread_m"]=.01;
        e["support_spread_m"]=.04;
    }
    optical["contacts"][1]["along_m"]=.62;
    require(near(summarize_walks({optical})["step_length_m"]["R"]["mean"].get<double>(),.6),
            "series must recover optical support quality when splitting a stride");
    auto missing=other;
    missing["contacts"][1]["along_m"]=nullptr;
    require(near(t["single_frame_bound_s"].get<double>(),1./30.) &&
            t["single_frame_stable"]==true,"one contact affects both step means");
    auto reverse=other;
    reverse["contacts"][1]["time_s"]=.5;
    require(summarize_walks({pass,reverse})["step_time_s"]["single_frame_stable"]==false,
            "direction near zero is not stable at the camera frame rate");
    auto partial=summarize_walks({pass,missing});
    require(partial["spatial"]==1 && partial["step_length_m"]["asymmetry_pct"].is_null() &&
            !partial["step_time_s"]["asymmetry_pct"].is_null(),"separate spatial validity");
    auto refuses=[&](Json invalid) {
        try { summarize_walks({pass,invalid}); } catch (const std::runtime_error &) { return true; }
        return false;
    };
    require(refuses(pass),"no duplicate recordings");
    auto legacy=pass, current=other;
    legacy["algorithm_version"]="0.5.0";
    current["algorithm_version"]="0.6.0";
    legacy["settings"]["contact_method"]="ankle_heel_v2";
    current["settings"]["contact_method"]="ankle_heel_v3";
    auto mixed=[&] {
        try { summarize_walks({legacy,current}); } catch (const std::runtime_error &) { return true; }
        return false;
    };
    require(mixed(),"no mixed releases");
    legacy["algorithm_version"]="0.6.0";
    require(mixed(),"no v2/v3 mix even within a release");
    legacy["settings"]["contact_method"]="ankle_heel_v3";
    require(!mixed(),"same v3 method accepted");
    legacy["algorithm_version"]="0.5.0";
    require(mixed(),"no version mix even with identical method");
    auto bad=other; bad["settings"]["pose_region"]="center"; require(refuses(bad),"no mixed pose regions");
    bad=other; bad["settings"]["pose_region"]="full";
    require(!refuses(bad),"legacy full-frame reports remain compatible");
    bad=other; bad["settings"]["contact_method"]="ankle_peak_v1"; require(refuses(bad),"no mixed contact methods");
    bad=other; bad["participant"]="OTHER"; require(refuses(bad),"no mixed participants");
    bad=other; bad["settings"]["calibration"]["sha256"]="different"; require(refuses(bad),"no mixed setup");
    bad=other; bad["settings"]["walking_mode"]="treadmill"; require(refuses(bad),"no treadmill passes");
    std::cout<<"two short walks: four steps, one refusal, no boundary step, duplicates and mixed setups rejected\n";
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

void check_ankle_events()
{
    const Floor floor{{0,0,0},{1,0,0},{0,1,0},{0,0,1}};
    std::vector<PoseSample> samples;
    for (uint64_t i=0;i<91;++i)
    {
        double t=i/30.;
        PoseSample pose{t,i};
        pose.points[0]=pose.points[1]=Vec3{t,0,1};
        for (int side:{0,1})
        {
            // Alternating forward peaks every 15 frames. During stance the
            // heel is stationary and the hip keeps moving forward.
            int phase=(i+15*side+15)%30-15;
            double lead=.25-std::abs(phase)/30.;
            pose.points[4+side]=Vec3{t+lead,0,.1};
            pose.points[6+side]=Vec3{t+lead-.05,0,.07};
            pose.points[8+side]=Vec3{t+lead+.15,0,.04};
        }
        samples.push_back(pose);
    }
    std::string reason;
    std::optional<double> speed;
    auto run=[&](const std::vector<PoseSample> &s){return detect_ankle_contacts(s,floor,reason,speed);};
    auto peaks=run(samples);
    require(peaks.size()==5 && peaks.front().frame==15 && peaks.back().frame==75 &&
            peaks.front().side==1 && reason.empty(),"ankle peaks ignore clipped boundaries");
    auto stats=measure(peaks);
    require(near(stats.step_time,.5) && near(stats.step_length,.5) && near(stats.cadence,120),
            "ankle timing and stable heel positions");
    auto visible=samples;
    for (auto &p:visible)
        for (int j:{0,1}) p.sole_edge_m[j]=p.points[6+j]->x+.22;
    auto located=run(visible);
    require(located.front().sole_samples>=3 && near(located.front().sole_m,*peaks[0].along_m+.22),
            "stable silhouette agrees across exposures");
    // Trimming the end should leave the last support intact when only
    // the support detector has access to the continuous observation tail.
    auto trimmedTail=std::vector<PoseSample>(visible.begin(),visible.begin()+83);
    auto restored=detect_ankle_contacts(trimmedTail,floor,reason,speed,{},visible);
    auto shortWindow=run(trimmedTail);
    require(restored.size()==shortWindow.size() && restored.size()==located.size() &&
            near(restored.back().time_s,shortWindow.back().time_s) &&
            restored.back().sole_samples==located.back().sole_samples &&
            restored.back().sole_samples>shortWindow.back().sole_samples,
            "context completes the last plateau without extending event detection");
    auto bounded=detect_ankle_contacts(visible,floor,reason,speed,1.0);
    require(bounded.size()==5 && bounded[0].sole_m && !bounded[1].sole_m &&
            near(bounded[1].along_m,*peaks[1].along_m),"no edge extrapolation outside AB");
    for (size_t j=18;j<=24;j+=2) visible[j].sole_edge_m[1].reset();
    require(!run(visible).front().sole_m,"fragmented optical support cannot be pooled");
    // A trough in the frame differences is timed between the two exposures.
    // The ankle signal alone must not create a contact under overlap.
    auto overlap=samples;
    overlap[15].points[4]->x=overlap[15].time_s+.20;
    auto has_initial=[](const auto &events) {
        return !events.empty() && events.front().side==1 && events.front().time_s<.75;
    };
    require(!has_initial(run(overlap)),"weak peak requires RGB confirmation");
    for (auto &p:overlap) p.motion[1]=FootMotion{16,16};
    require(!has_initial(run(overlap)),"flat RGB sequence cannot support overlap");
    overlap[15].motion[1]=FootMotion{6,6};
    overlap[16].motion[1]=FootMotion{16,10};
    auto rgb=run(overlap);
    require(rgb.size()==5 && reason.empty() && rgb[0].rgb_refined && rgb[0].prior_lead &&
            rgb[0].frame==15 && near(rgb[0].time_s,(14.5+3./14)/30.) &&
            !rgb[1].rgb_refined && near(rgb[1].time_s,1.),
            "subframe RGB timing and independent fallback on the opposite side");
    // The inner edge is weak and one interval late. The outer patch
    // and its core bracket the exposure at frame 15.
    auto edge=overlap;
    for (auto &sample:edge) sample.motion[1]=FootMotion{16,16,16,16};
    edge[15].motion[1]=FootMotion{4,16,6,12};
    edge[16].motion[1]=FootMotion{16,12,12,6};
    auto conflict=run(edge);
    require(conflict.size()==5 && conflict[0].lateral_refined &&
            conflict[0].frame==15 && near(conflict[0].time_s,15./30.) &&
            conflict[0].along_m==rgb[0].along_m,
            "two outer scales resolve weak inner timing without moving the stance");
    auto flipped=edge;
    for (auto &p:flipped)
    {
        for (size_t j=0;j<joint_count;j+=2) std::swap(p.points[j],p.points[j+1]);
        std::swap(p.motion[0],p.motion[1]);
    }
    auto opposite=run(flipped);
    require(opposite.size()==5 && opposite[0].lateral_refined && opposite[0].side==0 &&
            near(opposite[0].time_s,conflict[0].time_s),"outer patch selection is symmetric");
    auto fallback=edge;
    for (auto &sample:fallback) sample.motion[1]->lateral_core=16;
    auto broad=run(fallback);
    require(broad.size()==5 && !broad[0].lateral_refined && near(broad[0].time_s,14.5/30.),
            "one outer cue alone cannot replace the broad estimate");
    fallback[16].motion[1]->lateral_core=6;
    fallback[17].motion[1]->lateral_core=10;
    auto separated=run(fallback);
    require(separated.size()==5 && !separated[0].lateral_refined &&
            near(separated[0].time_s,14.5/30.),"inconsistent outer scales keep broad timing");
    edge[16].motion[1]->medial=8;
    auto strong=run(edge);
    require(strong.size()==5 && !strong[0].lateral_refined && near(strong[0].time_s,15.5/30.),
            "well defined inner timing is preserved");
    edge[15].motion[1]->medial=12;
    edge[16].motion[1]->medial=14;
    auto same=run(edge);
    require(same.size()==5 && !same[0].lateral_refined && near(same[0].time_s,(14.5+1./6)/30.),
            "weak inner dip inside broad interval still refines timing");
    // A second phase is confirmed only when both moving patches
    // and the change in correlation agree. The reference minimum is
    // between exposures 14 and 15, with acceleration between 17 and 18.
    auto descent=overlap;
    for (size_t j=0;j<descent.size();++j)
        descent[j].motion[1]->flow=FootFlow{j>=18?.018:0.,j>=18?.020:0.,j>=18?.46:.96};
    auto phased=run(descent);
    require(phased.size()==5 && phased[0].phase_shift_s>0 &&
            near(phased.front().time_s,16.5/30.) && phased.front().support_samples>=3,
            "consensus of two velocity changes and appearance identifies lowering");
    auto dropout=descent;
    dropout[17].motion[1]->flow.reset();
    auto oldTiming=run(dropout);
    require(oldTiming.size()==5 && oldTiming[0].phase_shift_s==0. &&
            near(oldTiming[0].time_s,rgb[0].time_s),"incomplete motion window keeps baseline timing");
    auto conflicting=descent;
    for (size_t j=0;j<conflicting.size();++j) conflicting[j].motion[1]->flow->outer_m=j>=15?.018:0.;
    auto ignored=run(conflicting);
    require(ignored.size()==5 && !ignored[0].phase_shift_s,"disagreement between patch motions blocks shift");
    // Two close phases. The inner valley is late by a frame. Every
    // other area and both velocities must confirm the earlier interval.
    auto pause=overlap;
    for (size_t j=0;j<pause.size();++j)
    {
        const double v=j==15 ? 4. : j==14 ? 8. : 16.;
        pause[j].motion[1]=FootMotion{v,v,v,v,
            FootFlow{j>=16?.018:0.,j>=16?.020:0.,j>=16?.46:.96}};
    }
    auto endPause=run(pause);
    require(endPause.size()==5 && endPause.front().pause_refined && near(endPause.front().time_s,15./30.),
            "quiet pair ends before the coherent forefoot descent");
    pause[14].motion[1]->flow->outer_m=.009;
    require(!run(pause).front().pause_refined,"one moving region prevents a pause adjustment");
    auto adjacent=overlap;
    for (size_t j=0;j<adjacent.size();++j)
        adjacent[j].motion[1]=FootMotion{j==15?4.:16.,j==16?4.:16.,j==15?4.:16.,j==15?4.:16.,
            FootFlow{j>=16?.018:0.,j>=16?.020:0.,j>=16?.46:.96}};
    auto agreed=run(adjacent);
    require(agreed.size()==5 && agreed[0].consensus_refined && near(agreed[0].time_s,(14.5+1./7)/30.),
            "an isolated medial minimum cannot override agreement among remaining regions");
    adjacent[15].motion[1]->flow.reset();
    require(!run(adjacent)[0].consensus_refined,"insufficient texture preserves the prior estimate");
    auto uncertain=overlap;
    uncertain[14].motion[1].reset();
    require(!has_initial(run(uncertain)),"missing motion sample blocks overlap exception");
    uncertain=overlap;
    uncertain[13].points[4]->x=uncertain[13].points[5]->x;
    require(!has_initial(run(uncertain)),"one isolated lead frame does not confirm overlap");
    uncertain=overlap;
    uncertain[15].points[4]->x=uncertain[15].points[5]->x+.01;
    require(!has_initial(run(uncertain)),"reversed ankle order cannot be rescued");
    uncertain=overlap;
    uncertain[15].points[7].reset();
    require(!has_initial(run(uncertain)),"no RGB event on a missing heel");
    auto mirrored=overlap;
    for (auto &p:mirrored)
    {
        for (size_t j=0;j<joint_count;j+=2) std::swap(p.points[j],p.points[j+1]);
        std::swap(p.motion[0],p.motion[1]);
    }
    auto left=run(mirrored);
    require(left.size()==5 && left[0].side==0 && left[0].prior_lead &&
            near(left[0].time_s,rgb[0].time_s),"mirrored input preserves contact time");
    auto with_gap=[&](size_t first,size_t last,size_t joint) {
        auto copy=samples;
        for (size_t i=first;i<=last;++i) copy[i].points[joint].reset();
        return copy;
    };
    auto rejects=[&](const std::vector<PoseSample> &track) {
        auto events=run(track);
        return !reason.empty() && !measure(events).cadence;
    };
    const auto trailing=with_gap(13,17,6);
    auto observed=run(trailing);
    require(observed.size()==peaks.size() && reason.empty() && near(measure(observed).cadence,120),
            "brief loss of trailing heel preserves cadence");
    for (size_t j=0;j<observed.size();++j)
        require(observed[j].frame==peaks[j].frame && observed[j].side==peaks[j].side &&
                trailing.at(observed[j].frame).points[6+observed[j].side].has_value(),
                "unchanged contacts on observed heels only");
    require(rejects(with_gap(13,17,7)),"leading heel missing");
    require(rejects(with_gap(13,17,4)),"ankle missing");
    require(rejects(with_gap(13,17,8)),"toe missing");
    require(rejects(with_gap(12,19,6)),"trailing heel gap too long");
    auto lost=trailing;
    lost[15].points[5].reset();
    require(rejects(lost),"opposite ankle missing during heel gap");
    lost=trailing;
    lost.erase(lost.begin()+15);
    require(rejects(lost),"frame discontinuity during heel gap");
    lost=trailing;
    for (size_t j=43;j<=47;++j) lost[j].points[6].reset();
    require(rejects(lost),"trailing gaps never count toward coverage");
    auto short_end=samples;
    short_end.resize(79);
    auto partial=measure(run(short_end));
    require(near(partial.cadence,120) && !partial.step_length,"no step length from clipped stance");
    auto gap=samples;
    for (size_t j=20;j<26;++j) gap[j].points[6].reset();
    require(run(gap).empty() && !reason.empty(),"heel gap blocks ankle detector");
    auto clipped=samples;
    for (size_t j=87;j<clipped.size();++j) clipped[j].points[6].reset();
    auto retained=run(clipped);
    require(retained.size()==5 && reason.empty() && near(measure(retained).step_length,.5),
            "brief loss of opposite heel after last stance retains observed steps");
    for (size_t j=84;j<87;++j) clipped[j].points[6].reset();
    require(run(clipped).empty() && !reason.empty(),"long trailing loss rejected");
    auto delayed=samples;
    // Move the ankle peak two frames past the heel transition.
    for (size_t j=38;j<=54;++j)
        delayed[j].points[5]->x=delayed[j].time_s+.25-std::abs(static_cast<int>(j)-47)/30.;
    auto corrected=run(delayed);
    require(corrected.size()==5 && corrected[2].frame==45 && near(measure(corrected).step_length,.5),
            "heel transition corrects a delayed ankle maximum");
    auto noisy=samples;
    noisy[50].points[7]->x+=.25;
    auto bad_location=measure(run(noisy));
    require(near(bad_location.cadence,120) && !bad_location.step_length,
            "unstable stance cannot supply a spatial estimate");
    auto drift=samples;
    for (int j=48;j<=54;++j) drift[j].points[9]->x+=(j-48)*.05;
    require(!measure(run(drift)).step_length,"moving toe blocks an apparent heel plateau");
    auto settled=samples;
    settled[48].points[7]->x-=.11;
    auto stable=run(settled);
    require(stable.size()==5 && stable[2].support_samples>=3 &&
            near(measure(stable).step_length,.5),"short roll followed by a stationary foot has a valid plateau");
    auto floating=samples;
    for (auto &s:floating) s.points[6]->z=s.points[7]->z=.25;
    require(run(floating).empty() && !reason.empty(),"airborne heel excluded");
    auto still=samples;
    for (auto &s:still) s.points[0]=s.points[1]=Vec3{0,0,1};
    require(run(still).empty() && !reason.empty() && !speed,"no cadence when stationary");
    auto missing=samples;
    missing[45].points[4].reset();
    require(!measure(run(missing)).cadence && !reason.empty(),"missing middle peak is not filled in");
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
        check_depth_profile();
        check_pairs();
        check_metrics();
        check_series();
        check_detector();
        check_ankle_events();
        check_treadmill();
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
