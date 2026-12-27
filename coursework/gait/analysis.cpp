#include "analysis.hpp"
#include "treadmill.hpp"
#include "image.hpp"
#include "pose.hpp"

#include <CommonCrypto/CommonDigest.h>
#include <librealsense2/rsutil.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <stdexcept>

namespace gait
{
namespace
{
constexpr double confidence = 0.60;

struct Joint
{
    std::optional<Landmark2D> rgb;
    std::optional<Vec3> xyz;
    const char *quality = "no_detection";
};

struct Row
{
    PoseSample pose;
    std::array<Joint, joint_count> joints;
};

// Match the current patch against the previous exposure. NCC discounts
// changes in mean brightness. Use the same physical search radius at each Z.
std::optional<FootFlow> track_forefoot(const rs2::video_frame &prev, const rs2::video_frame &now,
                                      int u,int v,int inward,double scale)
{
    const int p=std::lround(.07*scale), w=std::abs(inward), h=std::lround(.04*scale);
    const int r=std::lround(.06*scale);
    const int half=std::max(2*p,r+w);
    if (p<2 || p>40 || u-half<0 || u+half>now.get_width() || v-half<0 || v+half>now.get_height())
        return {};
    const int stride=2*half;
    auto gray=[&](const rs2::video_frame &frame) {
        std::vector<int> patch(stride*stride);
        for (int j=0;j<stride;++j)
        {
            auto line=static_cast<const uint8_t *>(frame.get_data())+
                (v-half+j)*frame.get_stride_in_bytes()+3*(u-half);
            for (int i=0;i<stride;++i,line+=3)
                patch[j*stride+i]=(4899*line[0]+9617*line[1]+1868*line[2]+8192)>>14;
        }
        return patch;
    };
    const auto a=gray(now), b=gray(prev);
    auto match=[&](int offset,int rx,int ry,bool search)->std::optional<double> {
        const int start=(half-ry)*stride+half+offset-rx;
        const double n=4*rx*ry;
        int sa=0,saa=0;
        for (int j=0;j<2*ry;++j)
            for (int i=0;i<2*rx;++i)
            {
                const int x=a[start+j*stride+i];
                sa+=x; saa+=x*x;
            }
        const double va=saa-sa*(sa/n);
        if (va<n*16.) return {}; // no texture
        auto corr=[&](int dx,int dy) {
            int sb=0,sbb=0,sab=0;
            for (int j=0;j<2*ry;++j)
            {
                const int *x=a.data()+start+j*stride;
                const int *y=b.data()+start+(j+dy)*stride+dx;
                for (int i=0;i<2*rx;++i)
                {
                    sb+=y[i]; sbb+=y[i]*y[i]; sab+=x[i]*y[i];
                }
            }
            const double vb=sbb-sb*(sb/n);
            return vb<n*16. ? -1. : (sab-sa*(sb/n))/std::sqrt(va*vb);
        };
        if (!search) return corr(0,0);
        int bx=0,by=0;
        double best=-1.;
        for (int y=-p;y<=p;++y)
            for (int x=-p;x<=p;++x)
            {
                const double c=corr(x,y);
                if (c>best) { best=c; bx=x; by=y; }
            }
        if (best<.60 || std::abs(by)==p || std::abs(bx)==p) return {};
        const double l=corr(bx,by-1), rr=corr(bx,by+1);
        const double curvature=2*best-l-rr;
        if (curvature<1e-5) return {};
        return (-by-.5*(rr-l)/curvature)/scale;
    };
    const auto outer=match(-inward,w,p,true), center=match(0,w,h,true);
    const auto similarity=match(inward,r,p,false);
    if (!outer || !center || !similarity) return {};
    return FootFlow{*outer,*center,*similarity};
}

// Use the very same pixels in consecutive exposures, without compensating
// for foot motion. Scale the patches by the measured toe depth. For a
// subject approaching the camera, the left foot is on the image right.
std::optional<FootMotion> foot_motion(const rs2::video_frame &prev, const rs2::video_frame &now,
                                      const Joint &toe, int side, const rs2_intrinsics &camera)
{
    if (!toe.xyz || !toe.rgb || !(toe.xyz->z>0.) ||
        prev.get_width()!=now.get_width() || prev.get_height()!=now.get_height() ||
        prev.get_bytes_per_pixel()!=3 || now.get_bytes_per_pixel()!=3) return {};
    const int u=std::lround(toe.rgb->x), v=std::lround(toe.rgb->y);
    const double scale=camera.fx/toe.xyz->z;
    const int radius=std::lround(.08*scale), w=std::lround(.03*scale);
    const int h=std::lround(.05*scale), dy=std::lround(.04*scale);
    if (w<3 || u-radius<0 || u+radius>now.get_width() || v-radius<0 ||
        v+std::max(radius,h+dy)>now.get_height()) return {};
    auto difference=[&](int x,int y,int rx,int ry) {
        double sum=0.;
        for (int j=y-ry;j<y+ry;++j)
        {
            const auto *a=static_cast<const uint8_t *>(prev.get_data())+j*prev.get_stride_in_bytes();
            const auto *b=static_cast<const uint8_t *>(now.get_data())+j*now.get_stride_in_bytes();
            for (int i=3*(x-rx);i<3*(x+rx);++i) sum+=std::abs(a[i]-b[i]);
        }
        return sum/(12.*rx*ry);
    };
    const int inward=side ? w : -w;
    return FootMotion{difference(u,v,radius,radius),difference(u+inward,v+dy,w,h),
                      difference(u-inward,v+dy,w,h),difference(u-inward,v+dy,w,w),
                      track_forefoot(prev,now,u,v,inward,scale)};
}

// A front-facing depth pixel at the heel landmark often hits the
// instep. Independently locate the bright sole / darker floor boundary
// below the toe, then intersect its RGB ray with a plane parallel to the
// floor. The small edge height is a shoe model, not measured anatomy.
constexpr double edge_height_m=.020;
std::optional<double> sole_edge(const rs2::video_frame &rgb,const Joint &toe,
                                const rs2_intrinsics &camera,const Floor &floor,double scale)
{
    if (!toe.xyz || !toe.rgb || !(toe.xyz->z>0.) || rgb.get_bytes_per_pixel()!=3) return {};
    const double px=camera.fx/toe.xyz->z;
    const int w=std::lround(.028*px), u=std::lround(toe.rgb->x), v=std::lround(toe.rgb->y);
    const int top=v-5,bottom=v+std::lround(.10*px);
    if (w<3 || u-w<0 || u+w>=rgb.get_width() || top<0 || bottom>rgb.get_height()) return {};
    double best=0.,edge=0.;
    std::array<double,4> levels{};
    for (int j=top;j<bottom;++j)
    {
        const auto row=static_cast<const uint8_t *>(rgb.get_data())+j*rgb.get_stride_in_bytes();
        double sum=0.;
        for (int i=u-w;i<=u+w;++i)
            sum+=.299*row[3*i]+.587*row[3*i+1]+.114*row[3*i+2];
        levels[j%4]=sum/(2*w+1);
        if (j-top<3) continue;
        const double contrast=.5*(levels[(j-3)%4]+levels[(j-2)%4]-levels[(j-1)%4]-levels[j%4]);
        if (contrast>best) { best=contrast; edge=j-1.5; }
    }
    if (best<=20.) return {};
    const float pixel[]={toe.rgb->x,static_cast<float>(edge)};
    float ray[3];
    rs2_deproject_pixel_to_point(ray,&camera,pixel,1.f);
    Vec3 r{ray[0],ray[1],ray[2]};
    const double slope=dot(r,floor.up);
    if (!(slope<-.05)) return {};
    const double z=(dot(floor.origin,floor.up)+edge_height_m)/slope;
    if (!std::isfinite(z) || z<.6 || std::abs(z-toe.xyz->z)>.25) return {};
    return scale*floor.coordinates(r*z).x;
}

Json nullable(std::optional<double> value)
{
    return value ? Json(*value) : Json(nullptr);
}

Json point_json(Vec3 point)
{
    return Json::array({point.x, point.y, point.z});
}

std::string model_sha256(const fs::path &asset)
{
    const auto size = fs::file_size(asset);
    if (size == 0 || size > std::numeric_limits<CC_LONG>::max())
        throw std::runtime_error("Некорректный размер файла модели");
    std::vector<char> bytes(size);
    std::ifstream input(asset,std::ios::binary);
    input.exceptions(std::ios::badbit | std::ios::failbit);
    input.read(bytes.data(),static_cast<std::streamsize>(bytes.size()));
    uint8_t hash[CC_SHA256_DIGEST_LENGTH];
    CC_SHA256(bytes.data(),static_cast<CC_LONG>(bytes.size()),hash);
    constexpr char hex[] = "0123456789abcdef";
    std::string result;
    for (const auto byte : hash)
    {
        result += hex[byte >> 4];
        result += hex[byte & 15];
    }
    return result;
}

void fields(std::ostream &o, std::optional<Vec3> point)
{
    if (point)
        o << point->x << ',' << point->y << ',' << point->z;
    else
        o << ",,";
}

std::vector<Contact> manual_contacts(const fs::path &path, const Recording &recording, const Pairing &pairing)
{
    std::ifstream input(path);
    std::string line;
    if (!std::getline(input, line) || line != "side,color_number")
        throw std::runtime_error("Разметка должна начинаться строкой side,color_number");
    std::map<uint64_t,double> timing;
    for (const auto &stamp : recording.frames[color])
        if (stamp.valid)
            timing.emplace(stamp.number, (stamp.ms-pairing.first_ms)/1000);
    std::vector<Contact> manual;
    while (std::getline(input,line))
    {
        if (line.empty())
            continue;
        if (line.size() <= 2 || (line[0] != 'L' && line[0] != 'R') || line[1] != ',' ||
            !std::all_of(line.begin()+2, line.end(), [](char c){ return c >= '0' && c <= '9'; }))
            throw std::runtime_error("Ожидалась строка L,номер или R,номер");
        const auto frame = std::stoull(line.substr(2));
        const auto t = timing.find(frame);
        if (t == timing.end() || t->second < pairing.start_s || t->second > pairing.end_s ||
            (!manual.empty() && t->second <= manual.back().time_s))
            throw std::runtime_error("Кадры разметки должны существовать, расти и попадать в выбранный участок");
        manual.push_back({t->second,frame,line[0]=='L' ? 0 : 1,{}});
    }
    if (manual.empty())
        throw std::runtime_error("Файл ручной разметки пуст");
    return manual;
}

// Decode again for image payloads. The match plan is indexed into the first pass, whose
// frame metadata is verified before use. Bound pending buffers to detect an unexpected SDK order.
void for_pairs(const fs::path &source, const Recording &first, const std::vector<Pair> &pairs,
               const std::function<void(size_t, const rs2::video_frame &, const rs2::depth_frame &)> &use)
{
    struct Pending { std::optional<rs2::video_frame> rgb; std::optional<rs2::depth_frame> z; };
    std::map<size_t, Pending> waiting;
    std::array<std::vector<std::optional<size_t>>, 2> lookup;
    for (int stream : {color,depth})
        lookup[stream].resize(first.frames[stream].size());
    for (size_t i = 0; i < pairs.size(); ++i)
    {
        lookup[color].at(pairs[i].color_index) = i;
        lookup[depth].at(pairs[i].depth_index) = i;
    }
    size_t next = 0;
    const auto copy = read_recording(source, [&](int s, size_t i, const rs2::video_frame &f, const Stamp &b) {
        const auto &a = first.frames[s].at(i);
        if (a.number != b.number || a.ms != b.ms || a.domain != b.domain || a.depth_units != b.depth_units)
            throw std::runtime_error("Метки кадров изменились при повторном чтении");
        const auto index = lookup[s].at(i);
        if (!index)
            return;
        auto &pending = waiting[*index];
        if (s == color)
            pending.rgb = f;
        else
            pending.z = f.as<rs2::depth_frame>();
        while (true)
        {
            auto current = waiting.find(next);
            if (current == waiting.end() || !current->second.rgb || !current->second.z)
                break;
            use(next++, *current->second.rgb, *current->second.z);
            waiting.erase(current);
        }
        if (waiting.size() > 24)
            throw std::runtime_error("Порядок доставки RGB-D кадров не соответствует плану синхронизации");
    }, false);
    if (next != pairs.size() || copy.frames[color].size() != first.frames[color].size() ||
        copy.frames[depth].size() != first.frames[depth].size())
        throw std::runtime_error("Не все запланированные пары декодированы");
}

Json metrics_json(const Metrics &m)
{
    return {{"cadence_steps_min",nullable(m.cadence)},{"step_time_s",nullable(m.step_time)},
            {"stride_time_s",nullable(m.stride_time)},{"step_length_m",nullable(m.step_length)},
            {"stride_length_m",nullable(m.stride_length)},{"speed_m_s",nullable(m.speed)},
            {"time_asymmetry_pct",nullable(m.time_asymmetry)},{"length_asymmetry_pct",nullable(m.length_asymmetry)},
            {"step_times_s",{{"L",m.step_times[0]},{"R",m.step_times[1]}}},
            {"step_lengths_m",{{"L",m.step_lengths[0]},{"R",m.step_lengths[1]}}},
            {"stride_times_s",m.stride_times},{"stride_lengths_m",m.stride_lengths}};
}
}

#include "belt.inc"

void validate_participant(const std::string &code)
{
    if (code.empty() || code.size() > 32 ||
        !std::all_of(code.begin(),code.end(),[](char c) {
            return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_';
        }))
        throw std::runtime_error("Код участника: до 32 символов A–Z, 0–9, «-» и «_»");
}

void write_json(const fs::path &path, const Json &json)
{
    std::ofstream out(path);
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out << json.dump(2) << '\n';
    out.close();
}

Json run_analysis(const fs::path &source, const fs::path &output, const Recording &recording,
                  const Pairing &pairing, const AnalysisOptions &options)
{
    validate_participant(options.participant);
    std::optional<Floor> floor;
    if (!options.floor_path.empty())
        floor = read_floor(options.floor_path);
    const bool treadmill=options.protocol.treadmill;
    Json calibration=nullptr;
    auto session=session_info(source);
    if (floor)
    {
        auto file=options.floor_path.parent_path()/"calibration.json";
        if (fs::exists(file))
        {
            std::ifstream(file)>>calibration;
            if (calibration.value("mode","treadmill")!=(treadmill?"treadmill":"overground"))
                throw std::runtime_error("Режим калибровки не совпадает с режимом ходьбы");
            auto origin=session_info(calibration.at("cal").get<std::string>());
            if (model_sha256(options.floor_path)!=calibration.at("sha256") ||
                !same_camera(origin,session))
                throw std::runtime_error("Другая камера, профиль или файл плоскости. Повторите CAL");
        }
    }
    const double offset = floor ? floor->inverse_depth_offset : 0.;
    if (offset != 0. || (calibration.is_object() && calibration.contains("inverse_depth_offset_m_inv")))
    {
        if (treadmill || !calibration.is_object() || calibration.value("method","")!="experimental_box_AB_v1" ||
            !calibration.contains("inverse_depth_offset_m_inv") ||
            std::abs(calibration.at("inverse_depth_offset_m_inv").get<double>()-offset)>1e-12 ||
            calibration.value("mode","")!="overground")
            throw std::runtime_error("Поправка требует согласованного профиля контрольной коробки для прохода по полу");
    }
    std::vector<Contact> manual;
    if (!options.manual_path.empty())
        manual = manual_contacts(options.manual_path, recording, pairing);
    fs::create_directory(output / "overlay");
    const bool probe = !options.pose_probe.empty();
    const auto &region = probe ? options.pose_probe : options.pose_region;
    if ((region!="full" && region!="center") || (treadmill && region!="full") ||
        (probe && (treadmill || floor || !manual.empty())))
        throw std::runtime_error("Несовместимые настройки распознавания поз");
    PoseBackend backend(options.python, GAIT_POSE_WORKER, options.model, region,
                        probe ? output / "poses.jsonl" : fs::path{});
    double edge_scale=1.;
    std::optional<double> corridor_m;
    if (!treadmill && floor && calibration.is_object() && calibration.contains("reference_AB_m"))
    {
        const double measured=calibration.value("ab_m",0.);
        const double reference=calibration.at("reference_AB_m").get<double>();
        if (!(measured>0 && reference>0 && std::abs(reference/measured-1.)<=.1))
            throw std::runtime_error("Несогласованный масштаб участка AB");
        edge_scale=reference/measured;
        corridor_m=reference;
    }
    DepthToColor aligner(recording,offset);
    std::vector<Row> rows;
    rows.reserve(pairing.pairs.size());
    size_t no_pose = 0, multi_pose = 0;
    std::array<size_t,joint_count> valid2d{},valid3d{};
    std::map<size_t,Json> overlays_by_index;
    auto preview = [&](size_t index, const rs2::video_frame &rgb, const Row &row, unsigned contact_mask = 0) {
        std::vector<Mark> marks;
        for (size_t joint = 0; joint < joint_count; ++joint)
            if (row.joints[joint].rgb && (row.joints[joint].xyz ||
                std::string_view(row.joints[joint].quality) == "no_depth"))
            {
                const auto &p = *row.joints[joint].rgb;
                marks.push_back({p.x,p.y,joint % 2 == 0,row.joints[joint].xyz.has_value(),
                                 (treadmill ? joint >= 8 : joint >= 6) && (contact_mask & (1u << (joint % 2))) != 0});
            }
        const auto relative = fs::path("overlay") / (std::to_string(row.pose.frame) + ".jpg");
        save_jpeg(output / relative,rgb,marks);
        overlays_by_index[index] = {{"path",relative.string()},{"s",row.pose.time_s},
                                    {"frame",row.pose.frame},{"pair_index",index}};
    };

    // VIDEO tracking depends on its history. Prime with the same preceding
    // pairs as in the trajectory preview, never counting them in the interval.
    auto full=pair_frames(recording);
    std::vector<Pair> inference;
    if (!treadmill && options.walking_interval && !pairing.pairs.empty())
        for (const auto &prior:full.pairs)
        {
            if (prior.color_index>=pairing.pairs.front().color_index ||
                prior.depth_index>=pairing.pairs.front().depth_index) break;
            inference.push_back(prior);
        }
    const size_t prefix=inference.size();
    std::optional<rs2::video_frame> previous_rgb;
    inference.insert(inference.end(),pairing.pairs.begin(),pairing.pairs.end());
    // Bound the look-ahead to continuous RGB-D pairs after the selected
    // interval. A three-point median needs one frame beyond the plateau.
    std::vector<PoseSample> tail;
    bool stopped=false;
    if (!treadmill && !probe && floor && options.ankle_events && options.walking_interval &&
        !pairing.pairs.empty())
    {
        const auto last=pairing.pairs.back();
        for (const auto &next:full.pairs)
        {
            if (next.color_index<=last.color_index || next.depth_index<=last.depth_index) continue;
            const auto &prev=inference.back();
            if (next.color_ms-last.color_ms>150. || next.color_ms-prev.color_ms>50. ||
                next.depth_ms-prev.depth_ms>50. ||
                recording.frames[color][next.color_index].number!=recording.frames[color][prev.color_index].number+1)
                break;
            inference.push_back(next);
        }
    }
    for_pairs(source, recording, inference, [&](size_t index, const rs2::video_frame &rgb, const rs2::depth_frame &z) {
        const auto &pair = inference[index];
        const double relative_ms = pair.color_ms - pairing.first_ms;
        const auto found = backend.detect(rgb, relative_ms);
        if (index<prefix) return;
        const size_t i=index-prefix;
        const bool extra=i>=pairing.pairs.size();
        if (extra && (stopped || found.people!=1)) { stopped=true; return; }
        Row row{{relative_ms/1000, recording.frames[color][pair.color_index].number},{}};
        if (found.people == 1)
        {
            aligner.update(z);
            for (size_t joint = 0; joint < joint_count; ++joint)
            {
                auto p = found.points[landmark_ids[joint]];
                auto &entry = row.joints[joint];
                if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
                    !std::isfinite(p.visibility) || !std::isfinite(p.presence))
                {
                    entry.quality = "invalid_landmark";
                    continue;
                }
                p.x *= rgb.get_width();
                p.y *= rgb.get_height();
                entry.rgb = p;
                if (p.visibility < confidence || p.presence < confidence)
                    entry.quality = "low_confidence";
                else if (p.x < 0 || p.y < 0 || p.x >= rgb.get_width() || p.y >= rgb.get_height())
                    entry.quality = "outside_rgb";
                else
                {
                    if (!extra) ++valid2d[joint];
                    entry.xyz = aligner.sample(p.x,p.y);
                    row.pose.points[joint] = entry.xyz;
                    if (!extra) valid3d[joint] += entry.xyz.has_value();
                    entry.quality = entry.xyz ? "ok" : "no_depth";
                }
            }
        }
        else
        {
            no_pose += found.people == 0;
            multi_pose += found.people > 1;
            if (found.people > 1)
                for (auto &joint : row.joints)
                    joint.quality = "multiple_people";
        }
        if (!treadmill && options.ankle_events && floor && !probe)
        {
            if (!extra && previous_rgb && row.pose.frame==rows.back().pose.frame+1 &&
                row.pose.time_s-rows.back().pose.time_s<=.05)
                for (int side:{0,1})
                    row.pose.motion[side]=foot_motion(*previous_rgb,rgb,row.joints[8+side],side,recording.intrinsics[color]);
            for (int side:{0,1})
                row.pose.sole_edge_m[side]=sole_edge(rgb,row.joints[8+side],recording.intrinsics[color],*floor,edge_scale);
            previous_rgb=rgb;
        }
        if (extra) { tail.push_back(row.pose); return; }
        if (treadmill || (options.overlay_step && (i % options.overlay_step == 0 || i+1 == pairing.pairs.size())))
            preview(i,rgb,row);
        rows.push_back(std::move(row));
    });

    std::vector<PoseSample> samples;
    for (const auto &row : rows)
        samples.push_back(row.pose);
    std::vector<PoseSample> support_context;
    if (!tail.empty())
    {
        support_context=samples;
        support_context.insert(support_context.end(),tail.begin(),tail.end());
        support_context=smooth(support_context);
    }
    samples = smooth(samples);

    std::string reason;
    std::optional<double> speed;
    std::vector<Contact> contacts;
    const bool target_profile = recording.fps[color] == 30 && recording.fps[depth] == 30;
    Treadmill result;
    if (treadmill)
    {
        std::vector<Pixels> projected(rows.size());
        for (size_t i=0;i<rows.size();++i)
            for (size_t j=0;j<joint_count;++j)
            {
                auto &entry=rows[i].joints[j];
                if (entry.rgb && (entry.xyz || std::string_view(entry.quality)=="no_depth"))
                    projected[i][j]=entry.rgb->x;
            }
        result=treadmill_analysis(samples,projected,floor,options,multi_pose!=0);
        contacts=result.contacts;
        reason=result.reason;
    }
    else if (!options.pose_probe.empty())
        reason = "Проверка распознавания поз завершена. Показатели походки не рассчитывались";
    else if (!options.walking_interval && multi_pose)
        reason = "Только траектории. Кадры с двумя найденными позами пропущены";
    else if (multi_pose)
        reason = "Модель нашла две позы. Проверьте кадры выбранного участка";
    else if (!options.walking_interval)
        reason = options.protocol.treadmill ? "Укажите интервал равномерной ходьбы на тредмиле" :
                                               "Оператор не подтвердил границы прямолинейного прохода";
    else if (!target_profile || static_cast<double>(pairing.pairs.size())/pairing.expected < 0.90)
        reason = "Выбранный участок не соответствует требованиям к частоте или доле RGB-D пар";
    else if (!floor)
        reason = options.protocol.treadmill ? "Выберите калибровку по записи пустого полотна" :
                                               "Нет калибровки пола и оси движения";
    else if (options.ankle_events)
        contacts=detect_ankle_contacts(samples,*floor,reason,speed,corridor_m,support_context);
    else
        contacts = detect_contacts(samples,*floor,reason,speed,options.protocol);

    if (!contacts.empty())
    {
        std::vector<std::pair<size_t,unsigned>> events;
        std::vector<Pair> event_pairs;
        size_t row = 0;
        for (const auto &contact : contacts)
        {
            while (rows.at(row).pose.frame != contact.frame)
                ++row;
            if (events.empty() || events.back().first != row)
            {
                events.emplace_back(row,0);
                event_pairs.push_back(pairing.pairs[row]);
            }
            events.back().second |= 1u << contact.side;
        }
        for_pairs(source,recording,event_pairs,[&](size_t i,const rs2::video_frame &rgb,const rs2::depth_frame &) {
            const auto [index,mask] = events[i];
            preview(index,rgb,rows[index],mask);
        });
    }

    const double ratio = static_cast<double>(pairing.pairs.size())/pairing.expected;
    std::ofstream landmarks(output / "landmarks.csv"), events(output / "contacts.csv");
    landmarks.exceptions(std::ios::badbit | std::ios::failbit);
    events.exceptions(std::ios::badbit | std::ios::failbit);
    landmarks << "color_number,timestamp_ms,relative_s,joint,u_px,v_px,visibility,presence,quality,"
                 "x_m,y_m,z_m,smooth_x_m,smooth_y_m,smooth_z_m,along_m,lateral_m,height_m\n"
              << std::fixed << std::setprecision(6);
    events << "side,color_number,relative_s,along_m\n" << std::fixed << std::setprecision(6);
    Json trajectory = Json::array(), contact_data = Json::array(), joint_quality = Json::object();
    for (size_t i = 0; i < rows.size(); ++i)
    {
        const auto &row = rows[i];
        Json point{{"s",row.pose.time_s}};
        for (int side:{0,1})
            if (auto m=row.pose.motion[side])
            {
                point[side?"motion_R":"motion_L"]={m->forefoot,m->medial};
                if (m->flow)
                    point[side?"flow_R":"flow_L"]={m->flow->outer_m,m->flow->center_m,m->flow->similarity};
                point[side?"lateral_motion_R":"lateral_motion_L"]={m->lateral,m->lateral_core};
            }
        for (size_t j = 0; j < joint_count; ++j)
        {
            const auto &joint = row.joints[j];
            landmarks << row.pose.frame << ',' << pairing.pairs[i].color_ms << ',' << row.pose.time_s
                      << ',' << joint_names[j] << ',';
            if (joint.rgb)
                landmarks << joint.rgb->x << ',' << joint.rgb->y << ',' << joint.rgb->visibility << ',' << joint.rgb->presence;
            else
                landmarks << ",,,";
            landmarks << ',' << joint.quality << ',';
            fields(landmarks,joint.xyz);
            landmarks << ',';
            const auto &position = samples[i].points[j];
            fields(landmarks,position);
            landmarks << ',';
            fields(landmarks,floor && position ? std::optional{floor->coordinates(*position)} : std::nullopt);
            landmarks << '\n';
            if (j == 6 || j == 7)
                point[j == 6 ? "L" : "R"] = position ?
                    Json(floor ? floor->coordinates(*position).x : position->z) : Json(nullptr);
        }
        trajectory.push_back(std::move(point));
    }

    const auto steps=step_displacements(contacts);
    for (const auto &event : contacts)
    {
        const char side = event.side == 0 ? 'L' : 'R';
        events << side << ',' << event.frame << ',' << event.time_s << ',';
        if (event.along_m)
            events << *event.along_m;
        events << '\n';
        contact_data.push_back({{"side",std::string(1,side)},{"frame",event.frame},
                                {"time_s",event.time_s},{"along_m",nullable(event.along_m)}});
        if (!treadmill && options.ankle_events)
        {
            auto &item=contact_data.back();
            item["rgb_refined"]=event.rgb_refined;
            item["phase_shift_s"]=event.phase_shift_s;
            item["consensus_refined"]=event.consensus_refined;
            item["pause_refined"]=event.pause_refined;
            item["sole_m"]=nullable(event.sole_m);
            item["sole_samples"]=event.sole_samples;
            item["sole_spread_m"]=event.sole_samples ? Json(event.sole_spread_m) : Json(nullptr);
            if (contact_data.size()>1)
            {
                const auto &step=steps[contact_data.size()-1];
                item["heel_step_m"]=nullable(step.heel);
                item["sole_step_m"]=nullable(step.sole);
                item["selected_step_m"]=nullable(step.selected);
                item["stride_constrained"]=step.stride_constrained;
                item["edge_weight"]=step.edge_weight;
                item["length_source"]=!step.selected ? "missing" : !step.use_sole ? "heel" :
                                      step.edge_weight<1. ? "blend" : "sole_edge";
            }
            item["support_samples"]=event.support_samples;
            item["support_spread_m"]=event.support_samples ? Json(event.support_spread_m) : Json(nullptr);
            item["lateral_refined"]=event.lateral_refined;
            item["lead_confirmed_before_peak"]=event.prior_lead;
            auto it=std::find_if(samples.begin(),samples.end(),[&](const auto &s){return s.frame==event.frame;});
            item["frame_time_s"]=it->time_s;
        }
    }
    landmarks.close();
    events.close();
    for (size_t j = 0; j < joint_count; ++j)
        joint_quality[joint_names[j]] = {{"valid_2d",valid2d[j]},{"valid_3d",valid3d[j]}};

    Json metrics = metrics_json(measure(contacts, speed));
    Json report = {
        {"schema_version",1},{"algorithm_version",GAIT_VERSION},{"participant",options.participant},
        {"source",fs::absolute(source).lexically_normal().string()},
        {"status",reason.empty() ? "experimental_metrics" : "insufficient"},
        {"reason",reason},{"paired",pairing.pairs.size()},{"expected_pairs",pairing.expected},{"usable_ratio",ratio},
        {"quality",{{"frames_without_pose",no_pose},{"frames_multiple_people",multi_pose},{"joints",joint_quality}}},
        {"settings",{{"mediapipe",backend.version()},{"model",options.model.filename().string()},
            {"model_asset",fs::absolute(options.model).string()},{"model_sha256",model_sha256(options.model)},
            {"pose_confidence",confidence},{"pose_region",region},
            {"walking_mode",options.protocol.treadmill ? "treadmill" : "overground"},
            {"belt_speed_input_m_s",nullable(options.protocol.belt_m_s)},
            {"contact_axis",options.protocol.treadmill ? "belt" : "floor"},
            {"start_s",pairing.start_s},{"end_s",pairing.end_s},{"walking_interval",options.walking_interval},
            {"device",recording.name},{"firmware",recording.firmware},{"usb",recording.usb},
            {"profile_fps",recording.fps},{"tolerance_ms",pairing.tolerance_ms},
            {"event_clock",domain_name(*pairing.clock)},{"event_origin_ms",pairing.first_ms},
            {"camera_coordinates","RGB: X right, Y down, Z forward (m)"},
            {"floor",floor ? Json{{"origin",point_json(floor->origin)},{"along",point_json(floor->along)},
                {"lateral",point_json(floor->lateral)},{"up",point_json(floor->up)}} : Json(nullptr)}}},
        {"overlays",Json::array()},{"contacts",contact_data},{"metrics",metrics},
        {"trajectory",trajectory},{"trajectory_units","m"},
        {"trajectory_axis",floor ? "along" : "camera_Z"}
    };
    if (offset != 0.)
        report["settings"]["inverse_depth_offset_m_inv"]=offset;
    if (!options.pose_probe.empty())
        report["settings"]["pose_probe"] = options.pose_probe;
    for (const auto &entry : overlays_by_index)
        report["overlays"].push_back(entry.second);
    if (!treadmill)
    {
        report["settings"]["contact_method"]=options.ankle_events?"ankle_consensus_v7":"height";
        if (options.ankle_events)
        {
            report["settings"]["sole_edge_height_m"]=edge_height_m;
            report["settings"]["sole_edge_scale"]=edge_scale;
            report["settings"]["support_context_frames"]=tail.size();
            report["support_context"]=Json::array();
            for (const auto &p:tail)
            {
                Json extra={{"frame",p.frame},{"s",p.time_s}};
                for (int side:{0,1})
                {
                    auto &v=extra[side?"R":"L"];
                    v["sole_m"]=nullable(p.sole_edge_m[side]);
                    for (int j:{6,8})
                        v[j==6?"heel_xyz":"toe_xyz"]=p.points[j+side] ? point_json(*p.points[j+side]) : Json(nullptr);
                }
                report["support_context"].push_back(extra);
            }
            for (size_t i=0;i<rows.size();++i)
                for (int side:{0,1})
                    report["trajectory"][i][side?"sole_R":"sole_L"]=nullable(rows[i].pose.sole_edge_m[side]);
        }
        report["settings"]["pose_history_frames"]=prefix;
    }
    report["full"]={{"paired",full.pairs.size()},{"expected",full.expected},{"extent",full.end_s},
        {"color",recording.frames[color].size()},{"depth",recording.frames[depth].size()}};
    report["session_id"]=session.value("session_id",source.parent_path().filename().string());
    report["analysis_id"]=output.filename().string();
    report["schema_version"]=2;
    if (!treadmill && floor)
    {
        report["settings"]["calibration"]=calibration;
        report["settings"]["floor_file"]=fs::absolute(options.floor_path).string();
    }
    if (treadmill)
    {
        auto &settings=report["settings"];
        settings["belt_input_kmh"]=options.belt_input.empty()?Json(nullptr):Json(options.belt_input);
        settings["belt_source"]=options.belt_input.empty()?"unknown":"operator_setpoint";
        settings["belt_origin_s"]=samples.front().time_s;
        settings["setup"]=floor ? options.setup : "none";
        settings["calibration"]=calibration;
        if (floor) settings["floor_file"]=fs::absolute(options.floor_path).string();
        settings["window_method"]=options.window_method.empty()?"explicit":options.window_method;
        settings["walking_interval"]=options.steady;
        settings["contact_landmark"]="foot_index";
        settings["length_method"]="estimate_belt";
        report["trajectory"]=result.trace;
        bool spatial=result.method=="3D L−R";
        report["trajectory_units"]=spatial?"m":"px";
        report["trajectory_axis"]=spatial?"toe_pelvis_along":"toe_pelvis_rgb";
        report["candidates"]=result.candidates;
        report["rhythm"]=result.fits;
        report["approx_method"]=result.method;
        report["metrics"]["approx_cadence_steps_min"]=nullable(result.cadence);
        if (result.cadence && contacts.empty()) report["status"]="approximate_only";
        auto &missing=report["unavailable"]=Json::object();
        for (auto &[key,value]:report["metrics"].items())
            if (value.is_null())
            {
                if (key=="speed_m_s") missing[key]="Нет независимого измерения скорости";
                else if (key=="approx_cadence_steps_min") missing[key]=result.frequency_reason;
                else if (key.find("length")!=std::string::npos && !options.protocol.belt_m_s)
                    missing[key]="Нет заданной скорости полотна";
                else if (!reason.empty()) missing[key]=reason;
                else if (key.find("asymmetry")!=std::string::npos)
                    missing[key]="Нужно не менее двух пригодных шагов каждой стороны";
                else missing[key]="Нет последовательного роста координаты на ленте";
            }
        std::ofstream trace(output/"trace.csv"),candidates(output/"candidates.csv");
        trace.exceptions(std::ios::badbit|std::ios::failbit);
        candidates.exceptions(std::ios::badbit|std::ios::failbit);
        auto dump=[](std::ostream &o,const Json &array,const std::vector<std::string> &keys){
            for (auto &k:keys) o<<k<<(&k==&keys.back()?'\n':',');
            for (auto &item:array)
                for (auto &k:keys)
                {
                    if (!item.at(k).is_null()) o<<item.at(k);
                    o<<(&k==&keys.back()?'\n':',');
                }
        };
        dump(trace,result.trace,{"frame","s","segment","L","R","L_ankle","R_ankle","L_height_m","R_height_m","L_filled","R_filled"});
        dump(candidates,result.candidates,{"frame","s","side","segment","before","after","height_before_m","height_after_m","accepted","reason"});
    }
    if (!manual.empty())
    {
        if ((!treadmill && (!options.walking_interval || !floor)) || !target_profile || ratio < 0.90)
            throw std::runtime_error("Для сравнения необходим калиброванный участок ходьбы с пригодными RGB-D данными");
        const auto comparison = compare_contacts(manual,contacts);
        if (!treadmill && reason.empty() &&
            (comparison.matched!=comparison.reference || comparison.matched!=comparison.predicted))
        {
            report["status"]="insufficient";
            report["reason"]="События расходятся с ручной разметкой. Проверьте пропуски и лишние контакты";
            report["metrics"]=metrics_json(Metrics{});
        }
        report["reference"] = {{"annotations",fs::absolute(options.manual_path).string()},
            {"manual",comparison.reference},{"automatic",comparison.predicted},{"matched",comparison.matched},
            {"precision",nullable(comparison.precision)},{"recall",nullable(comparison.recall)},
            {"contact_mae_s",nullable(comparison.timing_mae_s)},{"cadence_abs_error",nullable(comparison.cadence_error)},
            {"step_time_mae_s",nullable(comparison.step_time_mae_s)},{"stride_time_mae_s",nullable(comparison.stride_time_mae_s)}};
    }
    if (!treadmill && options.ankle_events && report["status"]=="experimental_metrics")
    {
        report["direction_checks"]=direction_checks({contacts},recording.fps[color]);
        size_t minimum=contacts.empty() ? 0 : contacts.front().support_samples;
        for (const auto &c:contacts) minimum=std::min({minimum,c.support_samples,c.sole_samples});
        const bool complete=pairing.pairs.size()==pairing.expected && !no_pose && !multi_pose;
        report["quality"]["support_min_frames"]=minimum;
        report["quality"]["complete_pairs_and_pose"]=complete;
        report["quality"]["strong_support"]=complete && minimum>=4 && !metrics.at("step_length_m").is_null();
    }
    write_json(output / "result.json",report);
    return report;
}

void fit_corridor(const fs::path &source, const fs::path &out, const std::array<float,6> &pixels)
{
    auto r=read_recording(source);
    auto pairs=pair_frames(r);
    if (pairs.pairs.size()<12) throw std::runtime_error("Недостаточно пар пустого пола");
    auto session=session_info(source);
    if (!same_camera(session,session))
        throw std::runtime_error("Для калибровки нужен session.json рядом с записью пустого пола");
    std::vector<Pair> selected;
    for (size_t i=1;i<=9;++i) selected.push_back(pairs.pairs[i*pairs.pairs.size()/10]);
    DepthToColor align(r);
    std::array<std::vector<Vec3>,3> readings;
    for_pairs(source,r,selected,[&](size_t,const rs2::video_frame &rgb,const rs2::depth_frame &z){
        align.update(z);
        for (size_t i=0;i<3;++i)
        {
            float x=pixels[2*i], y=pixels[2*i+1];
            if (!(x>=0 && y>=0 && x<rgb.get_width() && y<rgb.get_height()))
                throw std::runtime_error("Точка вне кадра");
            if (auto v=align.sample(x,y)) readings[i].push_back(*v);
        }
    });
    std::array<Vec3,3> anchors;
    Json marks=Json::array();
    for (size_t i=0;i<3;++i)
    {
        auto &values=readings[i];
        std::string name(1,'A'+i);
        if (values.size()<6)
            throw std::runtime_error("Мало отсчётов глубины в точке "+name+". Уточните положение метки");
        std::sort(values.begin(),values.end(),[](auto a,auto b){return a.z<b.z;});
        anchors[i]=values[values.size()/2];
        std::vector<double> errors;
        for (auto v:values) errors.push_back(std::abs(v.z-anchors[i].z));
        double mad=quantile(errors,.5);
        if (mad>.04) throw std::runtime_error("Нестабильная глубина точки "+name+". Повторите CAL");
        marks.push_back({{"name",name},{"valid",values.size()},{"xyz_m",point_json(anchors[i])},{"mad_z_mm",mad*1000}});
    }
    auto [a,b,c]=anchors;
    auto plane=make_floor(a,b,c);
    auto B=plane.coordinates(b), C=plane.coordinates(c);
    if (plane.along.z>-.8 || plane.up.y>-.85 || dot(plane.up,a)>=0)
        throw std::runtime_error("Проверьте пол и направление A → B к камере");
    if (std::abs(C.x-B.x)>.20 || std::abs(C.y)<.30 || B.x<.75)
        throw std::runtime_error("Отметьте A вдали, B ближе и C сбоку на уровне B");
    if (!fs::create_directory(out)) throw std::runtime_error("Каталог калибровки уже существует");
    std::ofstream txt(out/"plane.txt");
    txt.exceptions(std::ios::badbit|std::ios::failbit);
    for (auto v:anchors) txt<<std::setprecision(12)<<v.x<<" "<<v.y<<" "<<v.z<<"\n";
    txt.close();
    write_json(out/"calibration.json",{{"mode","overground"},{"cal",fs::absolute(source).string()},
        {"pixels",pixels},{"marks",marks},{"frames",selected.size()},{"ab_m",B.x},
        {"bc_lateral_m",std::abs(C.y)},{"camera_height_m",-dot(plane.up,a)},
        {"sha256",model_sha256(out/"plane.txt")}});
}

void calibrate(const fs::path &source, const fs::path &output, double time_s,
               const std::array<float,6> &pixels)
{
    if (fs::exists(output))
        throw std::runtime_error("Файл калибровки уже существует");
    const auto recording = read_recording(source);
    const auto pairing = pair_frames(recording);
    if (pairing.pairs.empty())
        throw std::runtime_error("Нет синхронизированных пар для калибровки");
    const double target = pairing.first_ms + time_s * 1000;
    const auto selected = std::min_element(pairing.pairs.begin(),pairing.pairs.end(),[&](const auto &a,const auto &b) {
        return std::abs(a.color_ms-target) < std::abs(b.color_ms-target);
    });
    if (std::abs(selected->color_ms-target) > 40)
        throw std::runtime_error("Нет пары в пределах 40 мс от указанного времени");
    DepthToColor depth_image(recording);
    std::array<Vec3,3> points{};
    for_pairs(source,recording,{*selected},[&](size_t,const rs2::video_frame &rgb,const rs2::depth_frame &z) {
        depth_image.update(z);
        for (size_t i = 0; i < points.size(); ++i)
        {
            const auto x = pixels[2*i], y = pixels[2*i+1];
            if (x < 0 || x >= rgb.get_width() || y < 0 || y >= rgb.get_height())
                throw std::runtime_error("Точка калибровки вне RGB кадра");
            const auto value = depth_image.sample(x,y);
            if (!value)
                throw std::runtime_error("У выбранной точки нет надёжной глубины");
            points[i] = *value;
        }
    });
    // The destination is opened only after all anchors were recovered and checked.
    make_floor(points[0],points[1],points[2]);
    std::ofstream file(output);
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file << std::fixed << std::setprecision(6);
    for (const auto &point : points)
        file << point.x << ' ' << point.y << ' ' << point.z << '\n';
    file.close();
}
}
