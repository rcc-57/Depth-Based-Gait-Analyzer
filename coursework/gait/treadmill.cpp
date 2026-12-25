// License: Apache 2.0. See LICENSE file in root directory.
// Copyright(c) 2026 RealSense, Inc. All Rights Reserved.
#include "treadmill.hpp"
#include <algorithm>
#include <cmath>

namespace gait
{
namespace
{
using Value=std::optional<double>;
using Series=std::vector<Value>;
struct Fit
{
    int joint;
    double frequency=0, score=0, rival=0, amplitude=0, span=0, correlation=0;
    size_t count=0;
    bool valid=false;
};

// Least squares at observed times only, including a floating intercept.
Fit rhythm(const std::vector<PoseSample> &poses,const std::vector<Pixels> &x,int joint,double minimum)
{
    Fit fit{joint};
    std::vector<double> t,y;
    double l=0,r=0,ll=0,rr=0,lr=0;
    // Fit only the longest contiguous observation block. Never invent samples for the fit.
    size_t first=0,last=0,begin=0,previous=0,best=0,count=0;
    for (size_t i=0;i<x.size();++i)
    {
        const auto &p=x[i];
        if (!p[joint] || !p[joint+1] || !p[0] || !p[1]) continue;
        if (!count || poses[i].time_s-poses[previous].time_s>.35) { begin=i; count=0; }
        previous=i;
        if (++count>best) { best=count; first=begin; last=i; }
    }
    for (size_t i=first;i<=last;++i)
    {
        const auto &p=x[i];
        if (!p[joint] || !p[joint+1] || !p[0] || !p[1]) continue;
        double hip=(*p[0]+*p[1])*.5, a=*p[joint]-hip,b=*p[joint+1]-hip;
        t.push_back(poses[i].time_s);
        y.push_back(a-b);
        l+=a;r+=b;ll+=a*a;rr+=b*b;lr+=a*b;
    }
    fit.count=t.size();
    if (t.empty()) return fit;
    fit.span=t.back()-t.front();
    double n=t.size();
    if (n<.65*x.size() || n<90 || fit.span<4) return fit;
    double var=ll+rr-2*lr-(l-r)*(l-r)/n;
    if (var<=0 || ll<=l*l/n || rr<=r*r/n) return fit;
    fit.correlation=(lr-l*r/n)/std::sqrt((ll-l*l/n)*(rr-r*r/n));
    for (auto &v:y) v-=(l-r)/n;
    std::vector<std::pair<double,double>> spectrum;
    for (int k=200;k<=3000;k+=2)
    {
        double f=k*.001, s=0,c=0,ss=0,cc=0,sc=0,sy=0,cy=0;
        for (size_t j=0;j<t.size();++j)
        {
            double phase=2*M_PI*f*t[j], a=std::sin(phase), b=std::cos(phase);
            s+=a;c+=b;ss+=a*a;cc+=b*b;sc+=a*b;sy+=a*y[j];cy+=b*y[j];
        }
        ss-=s*s/n;cc-=c*c/n;sc-=s*c/n;
        double det=ss*cc-sc*sc;
        if (det<=1e-8) continue;
        double u=(sy*cc-cy*sc)/det,v=(cy*ss-sy*sc)/det;
        double score=(sy*u+cy*v)/var;
        spectrum.emplace_back(f,score);
        if (score>fit.score)
        {
            fit.score=score;fit.frequency=f;fit.amplitude=std::hypot(u,v);
        }
    }
    for (auto [f,score]:spectrum)
        if (std::abs(f-fit.frequency)>1/fit.span) fit.rival=std::max(fit.rival,score);
    fit.valid=fit.frequency>=.4 && fit.frequency<=1.5 && fit.span*fit.frequency>=4 &&
        fit.score>=.65 && fit.rival<.5*fit.score && fit.amplitude>=minimum && fit.correlation<-.35;
    return fit;
}

Value median(std::vector<double> v)
{
    if (v.empty()) return {};
    std::sort(v.begin(),v.end());
    return v[v.size()/2];
}

struct Foot
{
    Series raw, x, height, ankle;
    std::vector<bool> filled;
};
}

Treadmill treadmill_analysis(const std::vector<PoseSample> &poses,const std::vector<Pixels> &pixels,
                              const std::optional<Floor> &floor,const AnalysisOptions &options,bool multiple)
{
    Treadmill out;
    auto n=poses.size();
    if (multiple || n<3)
    {
        out.reason=out.frequency_reason=multiple ? "Несколько людей в участке. Выберите участок с одним человеком" :
            "Слишком короткий участок";
        return out;
    }
    std::vector<Pixels> metric(n);
    std::vector<double> orientation,forward;
    for (size_t i=0;i<n;++i)
    {
        for (size_t j=0;j<joint_count;++j)
            if (floor && poses[i].points[j]) metric[i][j]=floor->coordinates(*poses[i].points[j]).x;
        for (int s:{0,1})
        {
            if (pixels[i][8+s] && pixels[i][4+s]) orientation.push_back(*pixels[i][8+s]-*pixels[i][4+s]);
            if (metric[i][8+s] && metric[i][4+s]) forward.push_back(*metric[i][8+s]-*metric[i][4+s]);
        }
    }
    bool confirmed=floor && options.setup=="confirmed";
    double direction=median(orientation).value_or(0);
    bool side_view=orientation.size()>=n*.7 && std::abs(direction)>=12;
    bool reversed=floor && ((side_view && floor->along.x*direction<0) || median(forward).value_or(0)<.04);
    bool used3d=false;
    for (bool spatial:{true,false})
    {
        if (spatial && !floor) continue;
        std::vector<Fit> good;
        for (int j:{8,4,6})
        {
            auto f=rhythm(poses,spatial?metric:pixels,j,spatial?.16:45.);
            out.fits.push_back({{"joint",joint_names[j]+5},{"axis",spatial?"along_m":"u_px"},
                {"n",f.count},{"span_s",f.span},{"hz",f.frequency},{"r2",f.score},{"rival_r2",f.rival},
                {"amplitude",f.amplitude},{"correlation",f.correlation},{"valid",f.valid}});
            if (f.valid) good.push_back(f);
        }
        if (good.size()<2 || out.cadence || (spatial && (!confirmed || reversed)) ||
            (!spatial && !side_view)) continue;
        auto [lo,hi]=std::minmax_element(good.begin(),good.end(),[](auto a,auto b){return a.frequency<b.frequency;});
        if (hi->frequency-lo->frequency>.04) continue;
        out.cadence=120*good.front().frequency;
        out.method=spatial?"3D L−R":"RGB L−R";
        used3d=spatial;
    }
    if (!out.cadence)
        out.frequency_reason=side_view?"Недостаточно циклов или нет согласия двух противофазных сигналов":
            "Слабая проекция стоп. Нужен косой ракурс или надёжная калибровка";
    if (!confirmed) out.reason="Выберите и подтвердите плоскость этой установки";
    else if (reversed) out.reason="Ось направлена против стоп. Повторите CAL";
    else if (!options.steady) out.reason="Проверьте участок и подтвердите равномерность ходьбы";
    else if (!used3d) out.reason="Нет согласованного ритма в 3D. Проверьте ось и глубину";
    const auto &coords=used3d?metric:pixels;
    const double sign=used3d || direction>=0?1:-1;
    auto time=[&](size_t i){return poses[i].time_s;};
    Foot feet[2];
    for (int s:{0,1})
    {
        auto &f=feet[s];
        for (size_t i=0;i<n;++i)
        {
            const auto &v=coords[i];
            auto relative=[&](int j)->Value {
                if (!v[j+s] || !v[0] || !v[1]) return {};
                return sign*(*v[j+s]-(*v[0]+*v[1])*.5);
            };
            f.raw.push_back(relative(8));
            f.ankle.push_back(relative(4));
            f.height.push_back(floor && poses[i].points[8+s] ?
                Value(floor->coordinates(*poses[i].points[8+s]).z):Value{});
        }
        f.x=f.raw;
        f.filled.resize(n);
        for (size_t i=1;i+1<n;++i)
            if (!f.raw[i] && f.raw[i-1] && f.raw[i+1] && time(i+1)-time(i-1)<=.08)
            {
                double w=(time(i)-time(i-1))/(time(i+1)-time(i-1));
                f.x[i]=(1-w)* *f.raw[i-1]+w* *f.raw[i+1];
                f.filled[i]=true;
            }
    }
    size_t segment=0;
    std::vector<std::vector<size_t>> runs;
    std::optional<size_t> previous;
    for (size_t i=0;i<n;++i)
    {
        if ((i && time(i)-time(i-1)>.08) || !feet[0].x[i] || !feet[1].x[i]) ++segment;
        Json row={{"s",time(i)},{"frame",poses[i].frame},{"segment",segment}};
        for (int s:{0,1})
        {
            auto &f=feet[s];
            std::string key=s?"R":"L";
            auto val=[](Value v){return v?Json(*v):Json(nullptr);};
            row[key]=val(f.raw[i]);
            row[key+"_height_m"]=val(f.height[i]);
            row[key+"_ankle"]=val(f.ankle[i]);
            row[key+"_filled"]=f.filled[i];
            if (!f.raw[i] || !i || i+1==n || !f.x[i-1] || !f.x[i+1] ||
                *f.x[i]<=*f.x[i-1] || *f.x[i]<*f.x[i+1]) continue;
            std::vector<double> before,after,high,low,ankle_pre,ankle_post;
            bool broken=false;
            for (size_t j=i>10?i-10:0;j<std::min(n,i+11);++j)
            {
                double dt=time(j)-time(i);
                if (std::abs(dt)>.23) continue;
                if (!f.x[j] || (j && time(j)-time(j-1)>.08)) broken=true;
                if (std::abs(dt)>=.10 && f.x[j])
                {
                    (dt<0?before:after).push_back(*f.x[j]);
                    if (f.ankle[j]) (dt<0?ankle_pre:ankle_post).push_back(*f.ankle[j]);
                }
                if (f.height[j] && std::abs(dt)>.06)
                    (dt<0?high:low).push_back(*f.height[j]);
            }
            double delta=used3d?.035:6;
            std::string why;
            if (broken || before.size()<3 || after.size()<3) why="Разрыв или край участка";
            else if (!feet[1-s].raw[i] || *f.raw[i]-*feet[1-s].raw[i]<delta*3) why="Сторона не подтверждена";
            else if (*f.x[i]-*median(before)<delta || *f.x[i]-*median(after)<delta)
                why="Нет устойчивой смены скорости";
            else if (!floor) why=out.reason;
            else if (!f.ankle[i] || ankle_pre.size()<2 || ankle_post.size()<2 ||
                *f.ankle[i]-*median(ankle_pre)<(used3d?.015:3) || *f.ankle[i]-*median(ankle_post)<(used3d?.015:3))
                why="Голеностоп не подтверждает разворот";
            else if (high.size()<3 || low.size()<3 || *median(high)-*median(low)<.025 ||
                     std::abs(*median(low))>.04) why="Высота не подтверждает переход к опоре";
            else if (!out.reason.empty()) why=out.reason;
            size_t k=out.candidates.size();
            out.candidates.push_back({{"s",time(i)},{"frame",poses[i].frame},{"side",key},{"segment",segment},
                {"accepted",false},{"reason",why.empty()?"Вне непрерывной серии":why},
                {"before",val(median(before))},{"after",val(median(after))},
                {"height_before_m",val(median(high))},{"height_after_m",val(median(low))}});
            if (!why.empty()) continue;
            double step=60/ *out.cadence,dt=previous?time(i)-time(*previous):0;
            if (!previous || dt<std::max(.20,.68*step) || dt>1.32*step ||
                out.candidates[runs.back().back()]["side"]==key ||
                out.candidates[runs.back().back()]["segment"]!=segment) runs.emplace_back();
            runs.back().push_back(k);
            previous=i;
        }
        out.trace.push_back(row);
    }
    auto best=std::max_element(runs.begin(),runs.end(),[](auto &a,auto &b){return a.size()<b.size();});
    if (best==runs.end() || best->size()<3)
    {
        if (out.reason.empty()) out.reason="Нет трёх чередующихся контактов с подтверждением высоты и скорости. Проверьте кадры";
        return out;
    }
    for (auto k:*best)
    {
        auto &c=out.candidates[k];
        int side=c["side"]=="L"?0:1;
        double t=c["s"];
        auto i=std::lower_bound(poses.begin(),poses.end(),t,[](auto &p,double t){return p.time_s<t;})-poses.begin();
        Value along;
        if (options.protocol.belt_m_s) along=*metric[i][8+side]+*options.protocol.belt_m_s*(t-time(0));
        c["accepted"]=true;c["reason"]="";
        out.contacts.push_back({t,poses[i].frame,side,along});
    }
    return out;
}
}
