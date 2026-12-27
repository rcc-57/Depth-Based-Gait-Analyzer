#include "analysis.hpp"
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace gait
{
// Stress tests of the sign of mean L minus mean R. Keep the raw numbers
// available for audit. Passing these tests is not a clinical confidence level.
Json direction_checks(const std::vector<std::vector<Contact>> &passes,double fps)
{
    struct Sum
    {
        std::array<double,2> x{}, uncertainty{};
        std::array<size_t,2> n{};
        bool complete=true;
    };
    auto assess=[&](bool spatial)->Json {
        std::vector<Sum> groups;
        Sum all;
        // A position-dependent error in a short corridor may masquerade
        // as a side effect. Compare both orders without reweighting data.
        std::array<double,2> ordered{};
        std::array<size_t,2> counts{};
        for (const auto &pass:passes)
        {
            auto m=measure(pass);
            if (!m.cadence || (spatial && !m.step_length)) continue;
            Sum group;
            const auto steps=step_displacements(pass);
            for (size_t j=1;j<pass.size();++j)
            {
                const auto &a=pass[j-1], &b=pass[j];
                const int side=b.side;
                ++group.n[side];
                if (!spatial) group.x[side]+=b.time_s-a.time_s;
                else
                {
                    const auto &step=steps[j];
                    group.x[side]+=*step.selected;
                    if (!step.sole) group.complete=false;
                    else
                    {
                        const double span=step.edge_weight*(a.sole_spread_m+b.sole_spread_m)+
                            (1.-step.edge_weight)*(a.support_spread_m+b.support_spread_m);
                        group.uncertainty[side]+=std::max(.5*span,std::abs(*step.heel-*step.sole)+std::abs(*step.selected-*step.sole)*(step.stride_constrained ? 1. : 0.));
                    }
                }
            }
            if (pass.size()==3)
            {
                const int first=pass.front().side;
                ordered[first]+=group.x[0]-group.x[1];
                ++counts[first];
            }
            groups.push_back(group);
            all.complete=all.complete && group.complete;
            for (int i:{0,1})
            {
                all.n[i]+=group.n[i];
                all.x[i]+=group.x[i];
                all.uncertainty[i]+=group.uncertainty[i];
            }
        }
        Json out={{"stable",false},{"passes",groups.size()},{"status","insufficient_steps"}};
        if (!all.n[0] || !all.n[1]) return out;
        const double delta=all.x[0]/all.n[0]-all.x[1]/all.n[1];
        out["difference"]=delta;
        bool opposite=false;
        if (counts[0]+counts[1]==groups.size())
        {
            for (int i:{0,1})
            {
                auto &record=out["by_first_contact"][i?"R":"L"];
                record["passes"]=counts[i];
                if (counts[i]) record["difference"]=ordered[i]/counts[i];
            }
            opposite=counts[0] && counts[1] && ordered[0]*ordered[1]<=0.;
            out["both_orders"]=counts[0]>0 && counts[1]>0;
        }
        if (groups.size()>=2)
        {
            std::vector<double> omitted;
            for (const auto &g:groups)
            {
                if (g.n[0]==all.n[0] || g.n[1]==all.n[1]) break;
                omitted.push_back((all.x[0]-g.x[0])/(all.n[0]-g.n[0])-
                                  (all.x[1]-g.x[1])/(all.n[1]-g.n[1]));
            }
            if (omitted.size()==groups.size())
            {
                const auto bounds=std::minmax_element(omitted.begin(),omitted.end());
                out["leave_one_out"]={{"min",*bounds.first},{"max",*bounds.second}};
            }
        }
        if (!spatial && !(fps>0.)) { out["status"]="missing_fps"; return out; }
        const double limit=spatial ? all.uncertainty[0]/all.n[0]+all.uncertainty[1]/all.n[1] :
                                     (1./all.n[0]+1./all.n[1])/fps;
        if (all.complete) out["sensitivity"]=limit;
        if (std::min(all.n[0],all.n[1])<2) return out;
        if (!all.complete) { out["status"]="missing_edge"; return out; }
        if (std::abs(delta)<=limit+1e-9)
        {
            out["status"]=spatial ? "position_sensitive" : "frame_sensitive";
            return out;
        }
        if (groups.size()<2) { out["status"]="single_pass"; return out; }
        out["status"]="pass_sensitive";
        if (!out.contains("leave_one_out") ||
            out["leave_one_out"]["min"].get<double>()*delta<=0. ||
            out["leave_one_out"]["max"].get<double>()*delta<=0.) return out;
        if (opposite) { out["status"]="order_sensitive"; return out; }
        out["stable"]=true;
        out["status"]="stable_in_tests";
        return out;
    };
    return {{"time",assess(false)},{"length",assess(true)}};
}

// Coordinates and timestamps restart between recordings.
Json summarize_walks(const std::vector<Json> &reports)
{
    if (reports.empty()) throw std::runtime_error("Выберите результаты проходов");
    std::set<std::string> sessions, sources;
    std::set<double> starts;
    Json baseline, rows=Json::array();
    std::array<std::vector<double>,2> times, lengths;
    std::vector<std::vector<Contact>> included;
    size_t accepted=0, spatial=0;
    for (const auto &report:reports)
    {
        const auto &s=report.at("settings");
        if (s.at("walking_mode")!="overground" || s.at("walking_interval")!=true ||
            !s.at("floor").is_object() || !s.contains("calibration") ||
            s.at("calibration").value("mode","")!="overground")
            throw std::runtime_error("Для серии нужны результаты проходов по полу с общей калибровкой A, B, C и границами");
        const auto session=report.at("session_id").get<std::string>();
        if (session.empty() || !sessions.insert(session).second ||
            !sources.insert(report.at("source").get<std::string>()).second ||
            !starts.insert(s.at("event_origin_ms").get<double>()).second)
            throw std::runtime_error("Одна запись выбрана несколько раз. Оставьте одну обработку каждого прохода");
        Json key={{"participant",report.at("participant")},{"algorithm_version",report.at("algorithm_version")},
                  {"floor",s.at("floor")},{"calibration",s.at("calibration")},{"model_sha256",s.at("model_sha256")},
                  {"contact_method",s.value("contact_method","height")},
                  {"pose_region",s.value("pose_region","full")},{"profile_fps",s.at("profile_fps")},{"mediapipe",s.at("mediapipe")}};
        if (baseline.is_null()) baseline=key;
        if (baseline.at("algorithm_version")!=key.at("algorithm_version") ||
            baseline.at("contact_method")!=key.at("contact_method"))
            throw std::runtime_error("Разные версии программы или методы определения контакта. Обработайте все проходы одной версией с одинаковыми настройками");
        if (baseline!=key) throw std::runtime_error("Различаются участники, калибровки, области распознавания или версии обработки");
        Json row={{"session_id",session},{"analysis_id",report.at("analysis_id")},
                  {"contacts",report.at("contacts").size()},{"usable_ratio",report.at("usable_ratio")},
                  {"reason",report.at("reason")},{"included",false},{"lengths_included",false}};
        const auto &quality=report.at("quality");
        if (quality.contains("strong_support"))
        {
            row["strong_support"]=quality.at("strong_support");
            row["support_min_frames"]=quality.at("support_min_frames");
        }
        if (report.at("status")=="experimental_metrics" && report.at("reason")=="" &&
            report.at("usable_ratio").get<double>()>=.90 && report.at("quality").at("frames_multiple_people")==0)
        {
            std::vector<Contact> pass;
            for (const auto &e:report.at("contacts"))
            {
                if (e.at("side")!="L" && e.at("side")!="R") throw std::runtime_error("Не указана сторона контакта");
                std::optional<double> x;
                if (e.at("along_m").is_number()) x=e.at("along_m").get<double>();
                pass.push_back({e.at("time_s").get<double>(),e.at("frame").get<uint64_t>(),e.at("side")=="L"?0:1,x});
                auto &c=pass.back();
                if (s.value("contact_method","")=="ankle_consensus_v7")
                {
                    if (e.contains("sole_m") && e.at("sole_m").is_number())
                        c.sole_m=e.at("sole_m").get<double>();
                    c.sole_samples=e.value("sole_samples",size_t{0});
                    for (auto item:{std::pair{"support_spread_m",&c.support_spread_m},
                                    std::pair{"sole_spread_m",&c.sole_spread_m}})
                        if (e.contains(item.first) && e.at(item.first).is_number())
                            *item.second=e.at(item.first).get<double>();
                }
            }
            const auto m=measure(pass);
            included.push_back(pass);
            if (!m.cadence) throw std::runtime_error("Контакты не согласуются с результатом прохода");
            ++accepted;
            row["included"]=true;
            row["lengths_included"]=m.step_length.has_value();
            if (m.step_length) ++spatial;
            for (int i:{0,1})
            {
                times[i].insert(times[i].end(),m.step_times[i].begin(),m.step_times[i].end());
                if (m.step_length) lengths[i].insert(lengths[i].end(),m.step_lengths[i].begin(),m.step_lengths[i].end());
            }
        }
        else if (row["reason"]=="") row["reason"]="Не пройдена проверка качества прохода";
        rows.push_back(row);
    }
    auto summarize=[](const auto &values){
        Json stats={{"asymmetry_pct",nullptr}};
        for (int i:{0,1})
        {
            const auto &v=values[i];
            const char *side=i?"R":"L";
            stats[side]={{"n",v.size()},{"mean",nullptr},{"values",v}};
            if (!v.empty()) stats[side]["mean"]=*step_mean(v);
        }
        if (auto asym=step_asymmetry(values)) stats["asymmetry_pct"]=*asym;
        return stats;
    };
    Json timing=summarize(times);
    // An interior event lengthens one interval and shortens the other.
    // This is a deterministic one-event stress test, not a confidence interval.
    if (!timing["asymmetry_pct"].is_null() && baseline["profile_fps"].is_array() &&
        !baseline["profile_fps"].empty() && baseline["profile_fps"][0].is_number())
    {
        const double fps=baseline["profile_fps"][0].get<double>();
        if (fps>0)
        {
            const double bound=(1./times[0].size()+1./times[1].size())/fps;
            const double delta=*step_mean(times[0])-*step_mean(times[1]);
            timing["single_frame_bound_s"]=bound;
            timing["single_frame_stable"]=std::abs(delta)>bound+1e-9;
        }
    }
    const auto &rates=baseline.at("profile_fps");
    double rate=rates.is_array() && !rates.empty() && rates[0].is_number() ? rates[0].get<double>() : 0.;
    return {{"direction_checks",direction_checks(included,rate)},{"participant",baseline.at("participant")},{"settings",baseline},{"passes",rows},
            {"total",rows.size()},{"accepted",accepted},{"spatial",spatial},
            {"step_time_s",timing},{"step_length_m",summarize(lengths)}};
}
}
