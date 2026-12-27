#include "metrics.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace gait
{
namespace
{
constexpr double max_gap_s = 0.12;
constexpr double lift_m = 0.07;
constexpr double support_m = 0.035;

double median(double a, double b, double c)
{
    return a + b + c - std::min({a,b,c}) - std::max({a,b,c});
}

}

std::optional<double> step_mean(const std::vector<double> &values)
{
    if (values.empty())
        return {};
    return std::accumulate(values.begin(), values.end(), 0.) / values.size();
}

std::optional<double> step_asymmetry(const std::array<std::vector<double>, 2> &sides)
{
    const auto left = step_mean(sides[0]), right = step_mean(sides[1]);
    if (sides[0].size() < 2 || sides[1].size() < 2 || !left || !right || *left + *right <= 0)
        return {};
    return 200 * std::abs(*right - *left) / (*right + *left);
}

namespace
{
std::optional<double> combined(const std::array<std::vector<double>, 2> &sides)
{
    const size_t count = sides[0].size() + sides[1].size();
    if (!count)
        return {};
    return (std::accumulate(sides[0].begin(), sides[0].end(), 0.) +
            std::accumulate(sides[1].begin(), sides[1].end(), 0.)) / count;
}

bool alternating(const std::vector<Contact> &contacts)
{
    if (contacts.size() < 3)
        return false;
    double shortest = 2., longest = 0.;
    for (size_t i = 0; i < contacts.size(); ++i)
    {
        const auto &contact = contacts[i];
        if (!std::isfinite(contact.time_s) || contact.side < 0 || contact.side > 1)
            return false;
        if (i == 0)
            continue;
        const double dt = contact.time_s - contacts[i-1].time_s;
        if (contact.side == contacts[i-1].side || dt < 0.20 || dt > 2.0)
            return false;
        shortest = std::min(shortest, dt);
        longest = std::max(longest, dt);
    }
    return longest <= 2.2 * shortest;
}

std::optional<Vec3> foot(const PoseSample &sample, int side, const Floor &floor)
{
    const auto &heel = sample.points[6 + side];
    const auto &toe = sample.points[8 + side];
    if (!heel || !toe)
        return {};
    const auto a = floor.coordinates(*heel), b = floor.coordinates(*toe);
    return a.z <= b.z ? a : b;
}

std::optional<Vec3> pelvis(const PoseSample &sample, const Floor &floor)
{
    if (!sample.points[0] || !sample.points[1])
        return {};
    return floor.coordinates((*sample.points[0] + *sample.points[1]) * 0.5);
}

bool straight_pass(const std::vector<PoseSample> &track, const Floor &floor, std::optional<double> &speed)
{
    if (track.size() < 15)
        return false;
    std::vector<std::pair<double, Vec3>> center;
    for (const auto &sample : track)
        if (const auto point = pelvis(sample, floor))
            center.emplace_back(sample.time_s, *point);
    if (center.size() < track.size() * 0.9 ||
        center.front().first - track.front().time_s > max_gap_s ||
        track.back().time_s - center.back().first > max_gap_s)
        return false;

    const auto [started, origin] = center.front();
    const auto [ended, destination] = center.back();
    const double displacement = destination.x - origin.x;
    const double elapsed = ended - started;
    if (elapsed < 0.5 || displacement < 0.35 || displacement/elapsed < 0.2)
        return false;

    size_t window = 0;
    for (size_t i = 1; i < center.size(); ++i)
    {
        const auto [time, point] = center[i];
        if (time - center[i-1].first > max_gap_s ||
            std::abs(point.y-origin.y) > std::max(0.25, displacement * 0.25))
            return false;
        if (time - center[window].first >= 0.50)
        {
            // Gate each half-second window against stationary segments and reversals.
            if (point.x - center[window].second.x < 0.045)
                return false;
            window = i;
        }
    }
    speed = displacement / elapsed;
    return true;
}
}

std::vector<PoseSample> smooth(const std::vector<PoseSample> &input)
{
    auto filtered = input;
    for (size_t i = 1; i+1 < input.size(); ++i)
    {
        if (input[i].time_s - input[i-1].time_s > 0.05 ||
            input[i+1].time_s - input[i].time_s > 0.05)
            continue;
        for (size_t k = 0; k < joint_count; ++k)
        {
            const auto &a = input[i-1].points[k], &b = input[i].points[k], &c = input[i+1].points[k];
            if (a && b && c)
                filtered[i].points[k] = Vec3{median(a->x,b->x,c->x), median(a->y,b->y,c->y),
                                             median(a->z,b->z,c->z)};
        }
    }
    return filtered;
}

std::vector<Contact> detect_contacts(const std::vector<PoseSample> &track, const Floor &floor,
                                     std::string &reason, std::optional<double> &speed,
                                     const WalkingProtocol &protocol)
{
    speed.reset();
    reason.clear();
    if (!protocol.treadmill && !straight_pass(track, floor, speed))
    {
        reason = "Движение таза не подтверждает непрерывный прямолинейный проход";
        return {};
    }

    std::vector<Contact> contacts;
    for (int side : {0, 1})
    {
        bool lifted = false;
        std::optional<double> previous, last_contact;
        std::optional<Contact> candidate;
        size_t valid = 0;
        bool has_gap = false;
        for (const auto &sample : track)
        {
            const auto point = foot(sample, side, floor);
            if (!point || point->z < -0.07)
            {
                candidate.reset();
                continue;
            }
            if ((previous && sample.time_s - *previous > max_gap_s) ||
                (!previous && sample.time_s - track.front().time_s > max_gap_s))
            {
                lifted = false;
                candidate.reset();
                has_gap = true;
            }
            previous = sample.time_s;
            ++valid;
            if (point->z >= lift_m)
            {
                lifted = true;
                candidate.reset();
            }
            else if (lifted && point->z <= support_m && (!last_contact || sample.time_s - *last_contact >= 0.36))
            {
                if (candidate && sample.time_s - candidate->time_s <= 0.065)
                {
                    contacts.push_back(*candidate);
                    last_contact = candidate->time_s;
                    candidate.reset();
                    lifted = false;
                }
                else
                    candidate = Contact{sample.time_s, sample.frame, side, point->x};
            }
            else
                candidate.reset();
        }
        if (has_gap || !previous || track.back().time_s - *previous > max_gap_s ||
            valid < track.size() * 0.9)
        {
            reason = "Недостаточно непрерывных измерений пятки и носка";
            return {};
        }
    }
    std::stable_sort(contacts.begin(), contacts.end(),
                     [](const auto &a, const auto &b) { return a.time_s < b.time_s; });
    if (!alternating(contacts))
        reason = "Недостаточно последовательных чередующихся контактов";
    if (protocol.treadmill)
    {
        // The belt moves opposite to the forward axis. Transform contact
        // locations into belt coordinates before taking spatial differences.
        for (auto &contact : contacts)
        {
            if (protocol.belt_m_s && contact.along_m)
                *contact.along_m += *protocol.belt_m_s * (contact.time_s - track.front().time_s);
            else
                contact.along_m.reset();
        }
    }
    return contacts;
}

namespace
{
// Fit x(t) = position + speed * min(t - contact, 0) to measured heel
// coordinates. Only visible frames are admissible breakpoints. Keep the
// ankle estimate if the transition is ambiguous or the window is clipped.
struct HeelFit
{
    size_t index;
    double position;
    double mse;
};

bool near_floor(const PoseSample &s, int side, const Floor &floor)
{
    if (!s.points[6+side] || !s.points[8+side]) return false;
    const auto h=floor.coordinates(*s.points[6+side]);
    const auto t=floor.coordinates(*s.points[8+side]);
    return h.z>=-.07 && h.z<=.15 && t.z>=-.07 && t.z<=.10;
}

std::optional<HeelFit> heel_transition(const std::vector<PoseSample> &track, const Floor &floor,
                                       int side, size_t a, size_t peak, size_t b)
{
    if (peak-a<5 || b-peak<5) return {};
    std::vector<double> x;
    for (size_t j=a;j<=b;++j)
    {
        if (!track[j].points[6+side] || (j>a && track[j].time_s-track[j-1].time_s>.05)) return {};
        x.push_back(floor.coordinates(*track[j].points[6+side]).x);
    }
    const double n=x.size();
    std::optional<HeelFit> best;
    for (size_t c=a+3;c+3<=b;++c)
    {
        const auto &s=track[c];
        if (std::abs(s.time_s-track[peak].time_s)>.15) continue;
        double u=0., uu=0., y=0., uy=0.;
        for (size_t j=a;j<=b;++j)
        {
            const double dt=std::min(0.,track[j].time_s-s.time_s);
            u+=dt;
            uu+=dt*dt;
            y+=x[j-a];
            uy+=dt*x[j-a];
        }
        const double denom=n*uu-u*u;
        if (denom<=0.) continue;
        const double v=(n*uy-u*y)/denom;
        const double pos=(y-v*u)/n;
        if (v*(s.time_s-track[a].time_s)<.10) continue;
        double mse=0.;
        for (size_t j=a;j<=b;++j)
        {
            const double d=x[j-a]-pos-v*std::min(0.,track[j].time_s-s.time_s);
            mse+=d*d/n;
        }
        if (!best || mse<best->mse) best=HeelFit{c,pos,mse};
    }
    if (!best || best->mse>.05*.05 || !near_floor(track[best->index],side,floor)) return {};
    const auto &s=track[best->index];
    if (!s.points[5-side] || floor.coordinates(*s.points[4+side]).x-
        floor.coordinates(*s.points[5-side]).x<.10) return {};
    return best;
}

struct MotionMinimum
{
    size_t nearest, interval_end;
    double time, prominence;
};

// Each difference measures motion over an interval, so its timestamp is
// the midpoint of the two exposures. Look for deceleration followed by
// forefoot descent. A flat trace or a missing frame supplies no timing cue.
std::optional<MotionMinimum> motion_minimum(const std::vector<PoseSample> &track, int side,
                                            size_t peak, double FootMotion::*region,
                                            std::optional<double> coarse={})
{
    std::optional<MotionMinimum> best;
    const size_t first=peak>8 ? peak-4 : 4;
    for (size_t j=first;j<=peak+4 && j+3<track.size();++j)
    {
        std::array<double,7> y{};
        bool complete=true;
        for (size_t k=j-3;k<=j+3;++k)
        {
            const auto &m=track[k].motion[side];
            const double dt=track[k].time_s-track[k-1].time_s;
            if (!m || dt<.02 || dt>.05 || track[k].frame!=track[k-1].frame+1)
            {
                complete=false;
                break;
            }
            y[k-(j-3)]=(*m).*region;
        }
        if (!complete || y[3]>y[2] || y[3]>y[4]) continue;
        const double prominence=.5*std::min(y[0]+y[1],y[5]+y[6])-y[3];
        const double curvature=y[2]+y[4]-2*y[3];
        if (prominence<2. || curvature<.01 || (best && prominence<=best->prominence)) continue;
        // Parabolic interpolation is bounded by the two actual exposures.
        const double fraction=.5+.5*(y[2]-y[4])/curvature;
        const double time=track[j-1].time_s+fraction*(track[j].time_s-track[j-1].time_s);
        if (std::abs(time-track[peak].time_s)>.15 || (coarse && std::abs(time-*coarse)>.05)) continue;
        best=MotionMinimum{fraction<.5 ? j-1 : j,j,time,prominence};
    }
    return best;
}

// Onset of rapid forefoot lowering. The two vertical displacement
// signals and loss of image correlation are sampled at exposure pairs.
// The onset is the midpoint of the pair preceding maximum acceleration.
std::optional<double> descent_onset(const std::vector<PoseSample> &track,int side,
                                    const MotionMinimum &base, bool &consensus, bool &pause)
{
    const size_t i=base.nearest;
    if (i<4 || i+5>=track.size()) return {};
    const double period=(track[i+2].time_s-track[i-2].time_s)/4;
    if (period<.025 || period>.045) return {};
    std::array<std::array<double,9>,3> y{};
    for (size_t j=0;j<9;++j)
    {
        const size_t n=i-3+j;
        const auto &m=track[n].motion[side];
        const double dt=track[n].time_s-track[n-1].time_s;
        if (!m || !m->flow || track[n].frame!=track[n-1].frame+1 ||
            std::abs(dt-period)>.2*period) return {};
        y[0][j]=m->flow->outer_m*period/dt;
        y[1][j]=m->flow->center_m*period/dt;
        y[2][j]=-m->flow->similarity;
    }
    std::array<double,4> estimates{base.time};
    for (size_t signal=0;signal<3;++signal)
    {
        std::array<double,8> change{};
        for (size_t j=0;j<8;++j) change[j]=y[signal][j+1]-y[signal][j];
        if (signal==2)
        {
            const auto raw=change;
            for (size_t j=1;j<=6;++j) change[j]=.25*(raw[j-1]+2*raw[j]+raw[j+1]);
        }
        const auto j=std::max_element(change.begin()+2,change.begin()+6)-change.begin();
        const double curvature=2*change[j]-change[j-1]-change[j+1];
        if (change[j]<(signal==2 ? .015 : .004) || curvature<=1e-6 ||
            change[j]<change[j-1] || change[j]<change[j+1]) return {};
        const double offset=.5*(change[j+1]-change[j-1])/curvature;
        const size_t n=i-3+j;
        estimates[signal+1]=.5*(track[n-1].time_s+track[n].time_s)+period*offset;
    }
    auto bounds=std::minmax_element(estimates.begin()+1,estimates.end());
    const double center=(estimates[1]+estimates[2]+estimates[3])/3;
    if (*bounds.second-*bounds.first>period || std::abs(center-base.time)>2*period) return {};
    if (std::abs(center-base.time)<=period)
    {
        // Two quiet displacement intervals can form a flat minimum.
        // Prefer the last stationary exposure only if both patches start
        // descending together and all three acceleration cues localize
        // the transition within half an exposure of this boundary.
        const double end=track[i+1].time_s;
        if (end-base.time>.5*period && end-base.time<=period+1e-8 &&
            *bounds.first>=end-.5*period-1e-8 && *bounds.second<=end+.5*period+1e-8 &&
            std::abs(y[0][3])<=.004 && std::abs(y[0][4])<=.004 &&
            std::abs(y[1][3])<=.004 && std::abs(y[1][4])<=.004 &&
            y[0][5]>.010 && y[1][5]>.010)
        {
            pause=true;
            return end;
        }
        // A medial patch can lock onto a second minimum (shoe overlap or
        // shadow). Require evidence independent of the chosen minimum.
        const auto wide=motion_minimum(track,side,i,&FootMotion::forefoot,base.time);
        const auto outer=motion_minimum(track,side,i,&FootMotion::lateral,base.time);
        const auto core=motion_minimum(track,side,i,&FootMotion::lateral_core,base.time);
        if (!wide || !outer || !core) return {};
        const double sign=center>base.time ? 1. : -1.;
        for (double t:{wide->time,outer->time,core->time})
            if (sign*(t-base.time)<=.5*period) return {};
        for (size_t j=1;j<=3;++j) if (sign*(estimates[j]-base.time)<=0.) return {};
        std::array<double,6> cues{wide->time,outer->time,core->time,
                                  estimates[1],estimates[2],estimates[3]};
        const auto range=std::minmax_element(cues.begin(),cues.end());
        if (*range.second-*range.first>period) return {};
        // Retain one vote for the original minimum. These cues share
        // image data; their count is not a statistical confidence score.
        consensus=true;
        return std::accumulate(cues.begin(),cues.end(),base.time)/7.;
    }
    std::sort(estimates.begin(),estimates.end());
    return .5*(estimates[1]+estimates[2]);
}

struct Support
{
    std::optional<double> position;
    size_t count=0;
    double spread=0.;
};

// The heel may still roll forward immediately after initial contact.
// Find a continuous plateau in BOTH landmarks without mixing toe and
// heel coordinates or filling occlusions. Keep the heel as the reference.
Support stable_support(const std::vector<PoseSample> &track,const Floor &floor,
                       int side,double time)
{
    struct Observation { size_t index; double heel,toe; };
    std::vector<Observation> points;
    for (size_t i=0;i<track.size();++i)
    {
        const auto &s=track[i];
        const double dt=s.time_s-time;
        if (dt<.10-1e-8) continue;
        if (dt>.30+1e-8) break;
        if (!near_floor(s,side,floor)) continue;
        points.push_back({i,floor.coordinates(*s.points[6+side]).x,
                            floor.coordinates(*s.points[8+side]).x});
    }
    if (points.size()<3) return {};
    const auto limits=std::minmax_element(points.begin(),points.end(),
        [](const auto &a,const auto &b){return a.heel<b.heel;});
    if (limits.second->heel-limits.first->heel>.15) return {};
    Support best;
    for (size_t a=0;a<points.size();++a)
    {
        double lo=points[a].heel,hi=lo,front=points[a].toe,rear=front;
        for (size_t b=a;b<points.size();++b)
        {
            const auto &p=points[b];
            if (b>a && (p.index!=points[b-1].index+1 ||
                track[p.index].frame!=track[p.index-1].frame+1 ||
                track[p.index].time_s-track[p.index-1].time_s>.05)) break;
            lo=std::min(lo,p.heel); hi=std::max(hi,p.heel);
            front=std::max(front,p.toe); rear=std::min(rear,p.toe);
            const double span=std::max(hi-lo,front-rear);
            if (span>.06) break;
            const size_t count=b-a+1;
            if (count<3 || count*2<points.size() || count<best.count ||
                (count==best.count && span>=best.spread)) continue;
            std::vector<double> x;
            for (size_t j=a;j<=b;++j) x.push_back(points[j].heel);
            std::sort(x.begin(),x.end());
            best={.5*(x[count/2]+x[(count-1)/2]),count,span};
        }
    }
    return best;
}

// A sole edge is useful only after rollover. Do not mix frames
// across gaps, extrapolate missing points, or substitute it for a missing heel.
Support settled_edge(const std::vector<PoseSample> &track,const Floor &floor,int side,double time)
{
    Support best;
    for (size_t i=0;i<track.size();++i)
    {
        if (track[i].time_s<time+.10-1e-8) continue;
        if (track[i].time_s>time+.30+1e-8) break;
        std::vector<double> x;
        for (size_t j=i;j<track.size() && track[j].time_s<=time+.30+1e-8;++j)
        {
            const auto &s=track[j];
            if (!s.sole_edge_m[side] || !near_floor(s,side,floor) ||
                (j>i && (s.frame!=track[j-1].frame+1 || s.time_s-track[j-1].time_s>.05))) break;
            x.insert(std::lower_bound(x.begin(),x.end(),*s.sole_edge_m[side]),*s.sole_edge_m[side]);
            const double span=x.back()-x.front();
            if (span>.03) break;
            const size_t n=x.size();
            if (n>=3 && (n>best.count || (n==best.count && span<best.spread)))
                best={.5*(x[n/2]+x[(n-1)/2]),n,span};
        }
    }
    return best;
}

bool recent_lead(const std::vector<PoseSample> &track, const Floor &floor, size_t i, int side)
{
    int consecutive=0;
    for (size_t j=i;j>0 && track[i].time_s-track[j-1].time_s<=.11;--j)
    {
        const auto &s=track[j-1];
        if (track[j].frame!=s.frame+1 || track[j].time_s-s.time_s>.05 ||
            !s.points[4+side] || !s.points[5-side]) break;
        const double lead=floor.coordinates(*s.points[4+side]).x-floor.coordinates(*s.points[5-side]).x;
        consecutive=lead>=.10 ? consecutive+1 : 0;
        if (consecutive==2) return true;
    }
    return false;
}
}

// Frontal overground recordings. A forward ankle excursion is a proxy for
// initial contact. Estimate location separately, once the heel has settled.
std::vector<Contact> detect_ankle_contacts(const std::vector<PoseSample> &track, const Floor &floor,
                                           std::string &reason, std::optional<double> &speed,
                                           std::optional<double> corridor_m,
                                           const std::vector<PoseSample> &support_context)
{
    // Extra frames may complete an existing support, never create events,
    // modify timing, change pass eligibility or enter the speed estimate.
    const auto &support_track=support_context.empty() ? track : support_context;
    speed.reset();
    reason.clear();
    if (!straight_pass(track,floor,speed))
    {
        reason="Движение таза не подтверждает непрерывный прямолинейный проход";
        return {};
    }
    std::vector<Contact> contacts;
    for (int side : {0,1})
    {
        std::vector<std::optional<double>> forward(track.size());
        size_t valid=0;
        double previous=track.front().time_s;
        bool trailing_only=true;
        for (size_t i=0;i<track.size();++i)
        {
            const auto &s=track[i];
            auto hip=pelvis(s,floor);
            if (hip && s.points[4+side])
                forward[i]=floor.coordinates(*s.points[4+side]).x-hip->x;
            const auto foot_position=foot(s,side,floor);
            // A missing trailing heel cannot supply an initial contact here.
            // Exempt only a bounded gap with both ankles, the pelvis and the
            // ipsilateral toe visible on EVERY missing frame. Do not count
            // these frames towards coverage or reconstruct the heel.
            if (!forward[i] || !foot_position || foot_position->z < -.07)
            {
                const bool trailing=forward[i] && *forward[i]<0. &&
                    !s.points[6+side] && s.points[8+side] && s.points[5-side] &&
                    floor.coordinates(*s.points[4+side]).x < floor.coordinates(*s.points[5-side]).x &&
                    floor.coordinates(*s.points[8+side]).z >= -.07;
                trailing_only=trailing_only && trailing && i>0 &&
                    s.time_s-track[i-1].time_s<=.05;
                continue;
            }
            const bool bounded=valid>0 && trailing_only && i>0 &&
                s.time_s-track[i-1].time_s<=.05 && s.time_s-previous<=.25;
            trailing_only=true;
            if (s.time_s-previous>max_gap_s && !bounded)
            {
                reason="Разрыв измерений стопы внутри участка";
                return {};
            }
            previous=s.time_s;
            ++valid;
        }
        // Tolerate a short loss at the end only. A missing terminal event
        // remains possible and must be checked against the reference.
        if (valid < track.size()*.90 || track.back().time_s-previous>=.20)
        {
            reason="Недостаточно непрерывных измерений голеностопа, пятки и носка";
            return {};
        }
        size_t a=0, b=0;
        for (size_t i=0;i<track.size();++i)
        {
            const auto &s=track[i];
            while (a<i && s.time_s-track[a].time_s>.25) ++a;
            while (b+1<track.size() && track[b+1].time_s-s.time_s<=.25) ++b;
            if (s.time_s-track[a].time_s<.09 || std::min(previous,track[b].time_s)-s.time_s<.09 ||
                !forward[i] || !s.points[5-side] || !s.points[6+side] || !s.points[8+side]) continue;
            const auto heel=floor.coordinates(*s.points[6+side]);
            const auto toe=floor.coordinates(*s.points[8+side]);
            const auto lead=floor.coordinates(*s.points[4+side]).x-floor.coordinates(*s.points[5-side]).x;
            if (lead<=0. || heel.z<-.07 || heel.z>.15 || toe.z<-.07 || toe.z>.10) continue;
            if (lead<.10 && !recent_lead(track,floor,i,side)) continue;
            double before=*forward[i], after=before;
            bool peak=true;
            for (size_t j=a;j<=b;++j)
            {
                if (!forward[j] || (j>a && track[j].time_s-track[j-1].time_s>max_gap_s) ||
                    *forward[j]>*forward[i] || (j<i && *forward[j]==*forward[i]))
                {
                    peak=false;
                    break;
                }
                if (j<i) before=std::min(before,*forward[j]);
                if (j>i) after=std::min(after,*forward[j]);
            }
            if (!peak || *forward[i]-std::max(before,after)<.06) continue;

            auto optical=motion_minimum(track,side,i,&FootMotion::forefoot);
            bool lateral=false;
            if (optical)
            {
                if (auto inner=motion_minimum(track,side,i,&FootMotion::medial,optical->time))
                {
                    // A weak dip on the inner edge can belong to an adjacent
                    // exposure interval. Require stronger support on two
                    // scales of the outer edge, or keep the broad estimate.
                    if (inner->interval_end==optical->interval_end ||
                        inner->prominence*2.>=optical->prominence)
                        optical=inner;
                    else
                    {
                        const auto outer=motion_minimum(track,side,i,&FootMotion::lateral,optical->time);
                        const auto core=motion_minimum(track,side,i,&FootMotion::lateral_core,optical->time);
                        const size_t j=optical->interval_end;
                        const double period=track[j].time_s-track[j-1].time_s;
                        if (outer && core && std::min(outer->prominence,core->prominence)>inner->prominence &&
                            std::abs(outer->time-core->time)<=period)
                        {
                            optical->time=.5*(outer->time+core->time);
                            const auto end=std::lower_bound(track.begin(),track.end(),optical->time,
                                [](const PoseSample &p,double t) { return p.time_s<t; });
                            const size_t n=end-track.begin();
                            optical->nearest=(n && optical->time-track[n-1].time_s<track[n].time_s-optical->time)
                                ? n-1 : n;
                            lateral=true;
                        }
                    }
                }
                const auto &p=track[optical->nearest];
                if (!near_floor(p,side,floor) || !p.points[4+side] || !p.points[5-side] ||
                    floor.coordinates(*p.points[4+side]).x<=floor.coordinates(*p.points[5-side]).x)
                    optical.reset();
            }
            // Partial overlap at the peak requires independent RGB support.
            if (lead<.10 && !optical) continue;
            const auto fit=heel_transition(track,floor,side,a,i,b);
            const auto &anchor=track[fit ? fit->index : i];
            double time=optical ? optical->time : anchor.time_s;
            auto frame=optical ? track[optical->nearest].frame : anchor.frame;
            double shift=0.;
            bool consensus=false, pause=false;
            if (optical)
            {
                if (auto onset=descent_onset(track,side,*optical,consensus,pause))
                {
                    const auto closest=std::min_element(track.begin(),track.end(),[&](const auto &x,const auto &y){
                        return std::abs(x.time_s-*onset)<std::abs(y.time_s-*onset);
                    });
                    if (std::abs(*onset-s.time_s)<=.15 && near_floor(*closest,side,floor) &&
                        closest->points[4+side] && closest->points[5-side] &&
                        floor.coordinates(*closest->points[4+side]).x>floor.coordinates(*closest->points[5-side]).x)
                    {
                        shift=*onset-time;
                        time=*onset;
                        frame=closest->frame;
                    }
                }
            }
            const auto support=stable_support(support_track,floor,side,time);
            auto edge=settled_edge(support_track,floor,side,time);
            if (!support.position || !edge.position || *edge.position-*support.position<.04 ||
                *edge.position-*support.position>.40) edge={};
            // The optical scale is calibrated on AB. Keep both support
            // windows within its extent, allowing for their plateau spans.
            if (edge.position && corridor_m &&
                (*support.position<.06 || *edge.position+.03>*corridor_m)) edge={};
            contacts.push_back({time,frame,side,support.position,optical.has_value(),lead<.10,
                                lateral && optical.has_value(),shift,support.count,support.spread,
                                edge.position,edge.count,edge.spread,consensus && shift!=0.,pause && shift!=0.});
        }
    }
    std::stable_sort(contacts.begin(),contacts.end(),
        [](const Contact &l,const Contact &r) { return l.time_s<r.time_s; });
    if (!alternating(contacts))
        reason="Недостаточно последовательных чередующихся контактов";
    return contacts;
}

Displacement displacement(const Contact &prior, const Contact &now)
{
    Displacement out;
    if (!now.along_m || !prior.along_m || *now.along_m<=*prior.along_m) return out;
    out.selected=out.heel=*now.along_m-*prior.along_m;
    if (!prior.sole_m || !now.sole_m || *now.sole_m<=*prior.sole_m) return out;
    out.sole=*now.sole_m-*prior.sole_m;
    // Blend displacements, never positions of different landmarks.
    // Ramp in squared disagreement between the two plateau tolerances.
    // Reject a gross mismatch as a possible background edge.
    const double gap=std::abs(*out.sole-*out.heel);
    if (gap<=.20)
    {
        out.edge_weight=std::clamp((gap*gap-.03*.03)/(.06*.06-.03*.03),0.,1.);
        out.selected=*out.heel+out.edge_weight*(*out.sole-*out.heel);
        out.use_sole=out.edge_weight>0.;
    }
    return out;
}

std::vector<Displacement> step_displacements(const std::vector<Contact> &contacts)
{
    std::vector<Displacement> steps(contacts.size());
    for (size_t j=1;j<contacts.size();++j)
        steps[j]=displacement(contacts[j-1],contacts[j]);
    // If just the shared middle heel is inconsistent, the two differences
    // have opposite errors. Preserve the same-foot heel stride when both
    // witnesses agree on it; use the edge only for the split within it.
    for (size_t j=2;j<contacts.size();++j)
    {
        auto &a=steps[j-1], &b=steps[j];
        if (!a.sole || !b.sole || a.stride_constrained ||
            contacts[j-2].side!=contacts[j].side) continue;
        const double da=*a.sole-*a.heel, db=*b.sole-*b.heel;
        if (da*db>=0. || std::max(std::abs(da),std::abs(db))>.20) continue;
        const double stride=*a.heel+*b.heel, check=*a.sole+*b.sole;
        // For small residuals require agreement within 1 cm on the
        // whole stride and a tighter edge plateau at every support.
        const bool strong=a.edge_weight==1. && b.edge_weight==1.;
        if (std::abs(stride-check)>(strong ? .03 : .01)) continue;
        if (!strong && !std::all_of(contacts.begin()+j-2,contacts.begin()+j+1,
            [](const Contact &c){return c.sole_samples>=3 && c.sole_spread_m<c.support_spread_m;}))
            continue;
        a.edge_weight=b.edge_weight=1.;
        a.use_sole=b.use_sole=true;
        a.selected=stride*(*a.sole/check);
        b.selected=stride-*a.selected;
        a.stride_constrained=b.stride_constrained=true;
    }
    return steps;
}

Metrics measure(const std::vector<Contact> &contacts, std::optional<double> speed)
{
    Metrics out;
    out.speed = speed;
    if (!alternating(contacts))
        return out;

    const auto steps=step_displacements(contacts);
    out.cadence = 60. * (contacts.size()-1) / (contacts.back().time_s-contacts.front().time_s);
    for (size_t i = 1; i < contacts.size(); ++i)
    {
        const auto &now = contacts[i], &prior = contacts[i-1];
        out.step_times[now.side].push_back(now.time_s-prior.time_s);
        const auto &step=steps[i];
        if (step.selected) out.step_lengths[now.side].push_back(*step.selected);
        if (i >= 2)
        {
            const auto &same = contacts[i-2];
            out.stride_times.push_back(now.time_s-same.time_s);
            const auto &previous=steps[i-1];
            if (previous.selected && step.selected)
                out.stride_lengths.push_back(*previous.selected+*step.selected);
            else if (!now.sole_m && !same.sole_m && now.along_m && same.along_m && *now.along_m > *same.along_m)
                out.stride_lengths.push_back(*now.along_m-*same.along_m);
        }
    }
    out.step_time = combined(out.step_times);
    out.stride_time = step_mean(out.stride_times);
    if (out.step_lengths[0].size() + out.step_lengths[1].size() == contacts.size()-1)
    {
        out.step_length = combined(out.step_lengths);
        out.length_asymmetry = step_asymmetry(out.step_lengths);
    }
    if (out.stride_lengths.size() == contacts.size()-2)
        out.stride_length = step_mean(out.stride_lengths);
    out.time_asymmetry = step_asymmetry(out.step_times);
    return out;
}

Agreement compare_contacts(const std::vector<Contact> &reference, const std::vector<Contact> &predicted)
{
    struct Match { size_t count = 0; double error = 0; char action = 0; };
    const size_t width = predicted.size()+1;
    std::vector<Match> table((reference.size()+1)*width);
    auto at = [&](size_t i, size_t j) -> Match & { return table[i * width + j]; };
    auto better = [](const Match &a, const Match &b) {
        return a.count > b.count || (a.count == b.count && a.error < b.error);
    };
    for (size_t i = 1; i <= reference.size(); ++i)
        for (size_t j = 1; j <= predicted.size(); ++j)
        {
            Match skip_reference = at(i-1,j), skip_prediction = at(i,j-1);
            skip_reference.action = 'r';
            skip_prediction.action = 'p';
            auto &best = at(i,j);
            best = better(skip_prediction, skip_reference) ? skip_prediction : skip_reference;
            const double error = std::abs(reference[i-1].time_s - predicted[j-1].time_s);
            if (reference[i-1].side == predicted[j-1].side && error <= 0.15 + 1e-9)
            {
                const auto previous = at(i-1,j-1);
                const Match match{previous.count+1, previous.error+error, 'm'};
                if (better(match, best))
                    best = match;
            }
        }

    Agreement out;
    out.reference = reference.size();
    out.predicted = predicted.size();
    const auto &solution = at(out.reference,out.predicted);
    out.matched = solution.count;
    if (!predicted.empty())
        out.precision = static_cast<double>(solution.count)/predicted.size();
    if (!reference.empty())
        out.recall = static_cast<double>(solution.count)/reference.size();
    if (solution.count)
        out.timing_mae_s = solution.error / solution.count;
    const auto manual = measure(reference), automatic = measure(predicted);
    if (manual.cadence && automatic.cadence)
        out.cadence_error = std::abs(*manual.cadence - *automatic.cadence);

    std::vector<std::pair<size_t,size_t>> sequence;
    size_t i = out.reference, j = out.predicted;
    while (i && j)
    {
        const auto action = at(i,j).action;
        if (action == 'm')
            sequence.emplace_back(--i,--j);
        else if (action == 'r')
            --i;
        else
            --j;
    }
    std::reverse(sequence.begin(),sequence.end());
    std::vector<double> step_errors, stride_errors;
    for (size_t k = 1; k < sequence.size(); ++k)
    {
        const auto r = sequence[k].first, p = sequence[k].second;
        const auto [r0,p0] = sequence[k-1];
        auto elapsed_error = [&](size_t left, size_t right) {
            return std::abs((reference[r].time_s-reference[left].time_s) -
                            (predicted[p].time_s-predicted[right].time_s));
        };
        if (r == r0+1 && p == p0+1 && reference[r].side != reference[r0].side)
            step_errors.push_back(elapsed_error(r0,p0));
        if (k >= 2)
        {
            const auto [r1,p1] = sequence[k-2];
            if (r == r1+2 && p == p1+2 && r0 == r1+1 && p0 == p1+1 &&
                reference[r].side == reference[r1].side && reference[r].side != reference[r0].side)
                stride_errors.push_back(elapsed_error(r1,p1));
        }
    }
    out.step_time_mae_s = step_mean(step_errors);
    out.stride_time_mae_s = step_mean(stride_errors);
    return out;
}
}
