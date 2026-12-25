// Synthetic trajectories for the overground processing module. No camera or pose inference.
#include "metrics.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
using namespace gait;

struct Case {
    const char* name;
    int right_frames;
    double right_length, height_offset;
    bool gap;
};

int main() {
    // A prescribed 36-frame cycle at 30 Hz, with 1.20 m of forward travel.
    // 11 contacts L R ... L give five step intervals on each side.
    const Floor floor{{0,0,0},{1,0,0},{0,1,0},{0,0,1}};
    std::cout << "case,contacts,matched,mae_s,cadence,time_L_s,time_R_s,length_L_m,length_R_m,time_asym_pct,length_asym_pct,reason\n";
    for (const Case c : {Case{"symmetric",18,.60,0,false}, Case{"time",21,.60,0,false},
                         Case{"length",18,.70,0,false}, Case{"both",21,.70,0,false},
                         Case{"offset_25mm",18,.60,.025,false}, Case{"gap_5_frames",18,.60,0,true}}) {
        std::vector<PoseSample> samples;
        std::vector<Contact> truth;
        for (int k=0;k<=10;k++) {
            const int s=k%2, frame=15+36*(k/2)+s*c.right_frames;
            truth.push_back({frame/30., uint64_t(frame), s, .8+1.2*(k/2)+s*c.right_length});
        }
        for (int i=0;i<=203;i++) {
            PoseSample p{i/30.,uint64_t(i)};
            for (int s : {0,1}) {
                const double y=s ? -.1 : .1;
                p.points[s]=Vec3{p.time_s,y,1};
                const int rel=i-15-s*c.right_frames;
                const int cycle=int(std::floor(rel/36.));
                const double swing=std::max(0.,(rel-36*cycle-22)/14.);
                const double x=.8+1.2*(cycle+swing*swing*(3-2*swing))+s*c.right_length;
                const double z=.015+.12*std::sin(3.141592653589793*swing)+c.height_offset;
                if (!(c.gap && s==0 && i>=90 && i<95)) p.points[6+s]=Vec3{x,y,z};
                p.points[8+s]=Vec3{x+.18,y,z+.01};
            }
            samples.push_back(p);
        }
        std::string reason;
        std::optional<double> speed;
        auto found=detect_contacts(smooth(samples),floor,reason,speed);
        auto m=measure(found,speed);
        auto a=compare_contacts(truth,found);
        std::cout << c.name << ',' << found.size() << ',' << a.matched << std::fixed << std::setprecision(4);
        auto field=[](std::optional<double> x){std::cout << ','; if(x) std::cout << *x;};
        field(a.timing_mae_s); field(m.cadence);
        for (const auto& pair : {m.step_times,m.step_lengths})
            for (const auto& side:pair) {
                double sum=0;
                for (double v:side) sum+=v;
                field(side.empty()?std::optional<double>{}:std::optional<double>{sum/side.size()});
            }
        field(m.time_asymmetry); field(m.length_asymmetry);
        std::cout << ",\"" << reason << "\"\n";
    }
}
