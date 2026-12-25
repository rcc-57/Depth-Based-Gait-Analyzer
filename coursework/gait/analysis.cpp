#include "analysis.hpp"
#include "treadmill.hpp"
#include "image.hpp"
#include "pose.hpp"

#include <CommonCrypto/CommonDigest.h>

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
    if (treadmill && floor)
    {
        auto file=options.floor_path.parent_path()/"calibration.json";
        if (fs::exists(file))
        {
            std::ifstream(file)>>calibration;
            auto origin=session_info(calibration.at("cal").get<std::string>());
            if (model_sha256(options.floor_path)!=calibration.at("sha256") ||
                !same_camera(origin,session))
                throw std::runtime_error("Другая камера, профиль или файл плоскости. Повторите CAL");
        }
    }
    std::vector<Contact> manual;
    if (!options.manual_path.empty())
        manual = manual_contacts(options.manual_path, recording, pairing);
    fs::create_directory(output / "overlay");
    PoseBackend backend(options.python, GAIT_POSE_WORKER, options.model);
    DepthToColor aligner(recording);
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

    for_pairs(source, recording, pairing.pairs, [&](size_t i, const rs2::video_frame &rgb, const rs2::depth_frame &z) {
        const auto &pair = pairing.pairs[i];
        const double relative_ms = pair.color_ms - pairing.first_ms;
        const auto found = backend.detect(rgb, relative_ms);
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
                    ++valid2d[joint];
                    entry.xyz = aligner.sample(p.x,p.y);
                    row.pose.points[joint] = entry.xyz;
                    valid3d[joint] += entry.xyz.has_value();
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
        if (treadmill || (options.overlay_step && (i % options.overlay_step == 0 || i+1 == pairing.pairs.size())))
            preview(i,rgb,row);
        rows.push_back(std::move(row));
    });

    std::vector<PoseSample> samples;
    for (const auto &row : rows)
        samples.push_back(row.pose);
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
    else if (!options.walking_interval)
        reason = options.protocol.treadmill ? "Укажите интервал равномерной ходьбы на тредмиле" :
                                               "Оператор не подтвердил границы прямолинейного прохода";
    else if (!target_profile || static_cast<double>(pairing.pairs.size())/pairing.expected < 0.90)
        reason = "Выбранный участок не соответствует требованиям к частоте или доле RGB-D пар";
    else if (!floor)
        reason = options.protocol.treadmill ? "Выберите калибровку по записи пустого полотна" :
                                               "Нет калибровки пола и оси движения";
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

    for (const auto &event : contacts)
    {
        const char side = event.side == 0 ? 'L' : 'R';
        events << side << ',' << event.frame << ',' << event.time_s << ',';
        if (event.along_m)
            events << *event.along_m;
        events << '\n';
        contact_data.push_back({{"side",std::string(1,side)},{"frame",event.frame},
                                {"time_s",event.time_s},{"along_m",nullable(event.along_m)}});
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
            {"pose_confidence",confidence},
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
    for (const auto &entry : overlays_by_index)
        report["overlays"].push_back(entry.second);
    auto full=pair_frames(recording);
    report["full"]={{"paired",full.pairs.size()},{"expected",full.expected},{"extent",full.end_s},
        {"color",recording.frames[color].size()},{"depth",recording.frames[depth].size()}};
    report["session_id"]=session.value("session_id",source.parent_path().filename().string());
    report["analysis_id"]=output.filename().string();
    report["schema_version"]=2;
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
        report["reference"] = {{"annotations",fs::absolute(options.manual_path).string()},
            {"manual",comparison.reference},{"automatic",comparison.predicted},{"matched",comparison.matched},
            {"precision",nullable(comparison.precision)},{"recall",nullable(comparison.recall)},
            {"contact_mae_s",nullable(comparison.timing_mae_s)},{"cadence_abs_error",nullable(comparison.cadence_error)},
            {"step_time_mae_s",nullable(comparison.step_time_mae_s)},{"stride_time_mae_s",nullable(comparison.stride_time_mae_s)}};
    }
    write_json(output / "result.json",report);
    return report;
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
