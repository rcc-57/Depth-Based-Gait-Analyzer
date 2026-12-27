// Phase sensitivity of the overground detector on the symmetric synthetic
// gait from drawings/model_check.cpp. No camera, pose model or patient data.
#include "metrics.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>

using namespace gait;

static PoseSample frame(int i)
{
    PoseSample p{i/30.,static_cast<uint64_t>(i)};
    for (int s : {0,1})
    {
        const double y=s ? -.1 : .1;
        p.points[s]=Vec3{p.time_s,y,1};
        const int rel=i-15-s*18;
        const int cycle=int(std::floor(rel/36.));
        const double swing=std::max(0.,(rel-36*cycle-22)/14.);
        const double x=.8+1.2*(cycle+swing*swing*(3-2*swing))+s*.60;
        const double z=.015+.12*std::sin(3.141592653589793*swing);
        p.points[6+s]=Vec3{x,y,z};
        p.points[8+s]=Vec3{x+.18,y,z+.01};
    }
    return p;
}

int main()
{
    const Floor floor{{0,0,0},{1,0,0},{0,1,0},{0,0,1}};
    std::cout<<"window_m,phase_frame,contacts,steps_L,steps_R,cadence_available,asymmetry_available\n";
    for (int frames:{54,60,66,90})
    {
        int with_cadence=0,with_asymmetry=0;
        for (int phase=0;phase<36;++phase)
        {
            std::vector<PoseSample> samples;
            for (int i=phase;i<=phase+frames;++i) samples.push_back(frame(i));
            std::string reason;
            std::optional<double> speed;
            auto events=detect_contacts(smooth(samples),floor,reason,speed);
            auto m=measure(events,speed);
            if (!speed || std::abs(*speed-1)>1e-8 ||
                (m.cadence && std::abs(*m.cadence-100)>1e-8) ||
                (m.step_length && std::abs(*m.step_length-.6)>1e-8) ||
                (m.time_asymmetry && std::abs(*m.time_asymmetry)>1e-8) ||
                (m.length_asymmetry && std::abs(*m.length_asymmetry)>1e-8) ||
                m.cadence.has_value()!=(events.size()>=3) ||
                m.time_asymmetry.has_value()!=(events.size()>=5)) return 1;
            with_cadence+=bool(m.cadence);
            with_asymmetry+=bool(m.time_asymmetry);
            std::cout<<frames/30.<<','<<phase<<','<<events.size()<<','<<m.step_times[0].size()
                     <<','<<m.step_times[1].size()<<','<<bool(m.cadence)<<','<<bool(m.time_asymmetry)<<'\n';
        }
        // A change in the published phase table requires reviewing the experimental text.
        if (with_cadence!=(frames==54?30:36) || with_asymmetry!=(frames==90?30:0)) return 1;
    }
}
