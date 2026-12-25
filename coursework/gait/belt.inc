// License: Apache 2.0. See LICENSE file in root directory.
// Copyright(c) 2026 RealSense, Inc. All Rights Reserved.
// Included inside namespace gait to share the verified pair decoder.
Json review(const Recording &r,const Pairing &full,size_t step)
{
    size_t first=0,last=0;
    for (size_t i=0,begin=0; i<full.pairs.size(); ++i)
    {
        if (i && full.pairs[i].color_ms-full.pairs[i-1].color_ms>120) begin=i;
        if (i-begin>last-first) { first=begin; last=i; }
    }
    const auto &a=full.pairs[first], &b=full.pairs[last];
    double start=std::floor(std::max(0.,std::min(a.color_ms,a.depth_ms)-full.first_ms))/1000;
    double end=std::ceil(std::max(b.color_ms,b.depth_ms)-full.first_ms)/1000;
    if (last-first<2) { start=0; end=full.end_s; }
    auto selected=pair_frames(r,start,end);
    Json frames=Json::array();
    if (step)
        for (size_t i=0; i<r.frames[color].size(); i+=step)
        {
            const auto &f=r.frames[color][i];
            if (f.valid) frames.push_back({{"s",(f.ms-full.first_ms)/1000},{"frame",f.number},
                {"path","preview/"+std::to_string(i)+".jpg"}});
        }
    return {{"start",start},{"end",end},{"extent",full.end_s},{"paired",full.pairs.size()},
        {"expected",full.expected},{"selected",selected.pairs.size()},{"target",selected.expected},
        {"width",r.intrinsics[color].width},{"height",r.intrinsics[color].height},
        {"fps_ok",r.fps[color]==30 && r.fps[depth]==30},{"overlays",frames}};
}

static Json session_info(const fs::path &source)
{
    std::ifstream file(source.parent_path()/"session.json");
    Json data=Json::object();
    if (file) file>>data;
    return data;
}

static double quantile(std::vector<double> values, double q)
{
    auto it=values.begin()+static_cast<size_t>(q*(values.size()-1));
    std::nth_element(values.begin(),it,values.end());
    return *it;
}

// Robust regression of Y against X and Z on a nearly horizontal surface.
static Floor regress(const std::vector<Vec3> &points)
{
    Vec3 center{};
    for (auto v:points) center=center+v;
    center=center*(1./points.size());
    double xx=0,xz=0,zz=0,xy=0,zy=0;
    for (auto p:points)
    {
        auto v=p-center;
        xx+=v.x*v.x; xz+=v.x*v.z; zz+=v.z*v.z; xy+=v.x*v.y; zy+=v.z*v.y;
    }
    double det=xx*zz-xz*xz;
    if (det<1e-8) throw std::runtime_error("Область слишком узкая");
    return make_floor(center,center+Vec3{1,(xy*zz-zy*xz)/det,0},center+Vec3{0,(zy*xx-xy*xz)/det,1});
}

void fit_belt(const fs::path &source,const fs::path &out,const std::array<double,8> &p,const fs::path &check)
{
    auto r=read_recording(source);
    auto pairs=pair_frames(r);
    const auto &rgb=r.intrinsics[color];
    if (pairs.pairs.size()<12) throw std::runtime_error("Недостаточно пар пустого полотна");
    std::vector<Pair> chosen;
    for (int i=1;i<=9;++i) chosen.push_back(pairs.pairs[i*pairs.pairs.size()/10]);
    DepthToColor align(r);
    std::vector<Vec3> cloud;
    std::vector<int> column;
    std::vector<Mark> marks;
    double winding=0;
    for (int k=0;k<8;k+=2)
    {
        int j=(k+2)%8,l=(k+4)%8;
        double area=(p[j]-p[k])*(p[l+1]-p[j+1])-(p[j+1]-p[k+1])*(p[l]-p[j]);
        if (p[k]<0 || p[k]>=rgb.width || p[k+1]<0 || p[k+1]>=rgb.height ||
            std::abs(area)<150 || (k && area*winding<=0))
            throw std::runtime_error("Выберите четыре угла внутри ленты по периметру");
        winding=area;
        for(int i=0;i<30;++i)
            marks.push_back({p[k]+(p[j]-p[k])*i/30,p[k+1]+(p[j+1]-p[k+1])*i/30,k==0,true,k==0 && i==29});
    }
    if (!fs::create_directory(out)) throw std::runtime_error("Выберите новый каталог");
    for_pairs(source,r,chosen,[&](size_t index,const rs2::video_frame &frame,const rs2::depth_frame &z){
        if (index==4) save_jpeg(out/"belt.jpg",frame,marks);
        align.update(z);
        size_t count=cloud.size();
        for (int i=0;i<=24;++i)
            for (int j=0;j<=10;++j)
            {
                double u=i/24.,v=j/10.;
                auto at=[&](int k){ return (1-v)*((1-u)*p[k]+u*p[k+2])+v*((1-u)*p[k+6]+u*p[k+4]); };
                if (auto xyz=align.sample(at(0),at(1)))
                {
                    cloud.push_back(*xyz);
                    column.push_back(i);
                }
            }
        if (cloud.size()-count<140) throw std::runtime_error("Недостаточно глубины внутри ленты");
    });
    auto inliers=cloud;
    for (int iteration=0;iteration<5;++iteration)
    {
        auto plane=regress(inliers);
        std::vector<double> errors;
        for (auto v:cloud) errors.push_back(plane.coordinates(v).z);
        auto med=quantile(errors,.5);
        for (auto &x:errors) x=std::abs(x-med);
        double cutoff=std::clamp(3.5*quantile(errors,.5),.008,.025);
        inliers.clear();
        for (size_t i=0;i<cloud.size();++i)
            if (errors[i]<=cutoff) inliers.push_back(cloud[i]);
        if (inliers.size()<cloud.size()*.65) throw std::runtime_error("Слишком много выбросов. Исключите борта и пол");
    }
    auto fit=regress(inliers);
    Vec3 ends[2]{};
    int count[2]{};
    std::vector<double> errors;
    for (size_t i=0;i<cloud.size();++i)
    {
        double h=fit.coordinates(cloud[i]).z;
        errors.push_back(std::abs(h));
        if (std::abs(h)>.025 || (column[i]>2 && column[i]<22)) continue;
        int k=column[i]>2;
        ends[k]=ends[k]+cloud[i]-fit.up*h;
        ++count[k];
    }
    if (!count[0] || !count[1] || quantile(errors,.5)>.012 || fit.up.y>-.7)
        throw std::runtime_error("Проверьте положение камеры и выделение ленты");
    auto axis=ends[1]*(1./count[1])-ends[0]*(1./count[0]);
    auto plane=make_floor(fit.origin,fit.origin+axis,
        fit.origin+(std::abs(axis.x)>std::abs(axis.z)?fit.lateral:fit.along));
    std::ofstream txt(out/"plane.txt");
    txt.exceptions(std::ios::badbit|std::ios::failbit);
    for (auto v:{plane.origin,plane.origin+plane.along,plane.origin+plane.lateral})
        txt<<std::setprecision(12)<<v.x<<" "<<v.y<<" "<<v.z<<"\n";
    txt.close();
    Json data={{"cal",fs::absolute(source).string()},{"roi",p},{"frames",chosen.size()},
        {"scale_m",r.frames[depth][chosen[0].depth_index].depth_units},{"points",cloud.size()},
        {"inliers",inliers.size()},{"median_mm",1000*quantile(errors,.5)},{"p95_mm",1000*quantile(errors,.95)},
        {"up",point_json(plane.up)},{"forward",point_json(plane.along)},{"sha256",model_sha256(out/"plane.txt")}};
    if (!check.empty())
    {
        auto old=read_floor(check);
        errors.clear();
        for (auto v:cloud) errors.push_back(std::abs(old.coordinates(v).z));
        data["import_check"]={{"median_mm",1000*quantile(errors,.5)},{"p95_mm",1000*quantile(errors,.95)},
            {"axis_dot",dot(old.along,plane.along)},{"normal_dot",dot(old.up,plane.up)}};
    }
    write_json(out/"calibration.json",data);
}
