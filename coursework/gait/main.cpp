#include "analysis.hpp"
#include "inputs.hpp"
#include "image.hpp"
#include "live.hpp"
#include "pairing.hpp"
#include "recording.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <sys/stat.h>

namespace gait
{
namespace
{
void dump_intrinsics(std::ostream &o, const rs2_intrinsics &i)
{
    o << i.width << 'x' << i.height << " fx=" << i.fx << " fy=" << i.fy
      << " ppx=" << i.ppx << " ppy=" << i.ppy << " distortion=" << rs2_distortion_to_string(i.model)
      << " coeffs=";
    for (float coef : i.coeffs)
        o << coef << ' ';
    o << '\n';
}

void write_inspection(const fs::path &out, const Recording &r, const Pairing &p)
{
    std::ofstream inventory(out / "frames.csv"), pairs(out / "pairs.csv"), summary(out / "acquisition.txt");
    inventory.exceptions(std::ios::badbit | std::ios::failbit);
    pairs.exceptions(std::ios::badbit | std::ios::failbit);
    summary.exceptions(std::ios::badbit | std::ios::failbit);
    inventory << std::fixed << std::setprecision(6) << "stream,index,number,timestamp_ms,domain,valid,depth_units_m\n";
    pairs << std::fixed << std::setprecision(6) << "color_index,depth_index,color_number,depth_number,color_ms,depth_ms,relative_s,depth_minus_color_ms\n";
    summary << std::fixed << std::setprecision(6);
    const bool counts_known = r.stored[color] && r.stored[depth];
    bool complete = true;
    for (int stream : {color,depth})
        if (r.stored[stream] && *r.stored[stream] != static_cast<int64_t>(r.frames[stream].size()))
            complete = false;
    summary << "device=" << r.name << " firmware=" << r.firmware << " usb=" << r.usb
            << " bag_duration_s=" << r.duration_s << " playback_stop=SDK_STOPPED"
            << " stored_vs_decoded=" << (!counts_known ? "unknown" : complete ? "match" : "mismatch") << '\n';
    for (int s : {color, depth})
    {
        const char *name = s == color ? "color" : "depth";
        const auto &frames = r.frames[s];
        summary << name << ": stored=";
        if (r.stored[s])
            summary << *r.stored[s];
        else
            summary << "unknown";
        summary << " decoded=" << frames.size() << " invalid=" << p.invalid[s]
                << " duplicates=" << p.duplicates[s] << " frame_number_gaps=" << p.missing_numbers[s]
                << " in_interval=" << p.in_interval[s] << " unmatched=" << p.unmatched[s] << '\n'
                << "  profile=" << (s == color ? "RGB8" : "Z16") << " stream_index=" << r.stream_index[s]
                << " fps=" << r.fps[s] << ' ';
        dump_intrinsics(summary, r.intrinsics[s]);
        if (!frames.empty())
        {
            const auto &first = frames.front();
            const auto &last = frames.back();
            summary << "  first=" << first.number << '@' << first.ms << " last=" << last.number << '@' << last.ms
                    << " domain=" << domain_name(first.domain) << " depth_units_m=" << first.depth_units << '\n';
        }
        for (size_t i = 0; i < frames.size(); ++i)
        {
            const auto &f = frames[i];
            inventory << name << ',' << i << ',' << f.number << ',' << f.ms << ',' << domain_name(f.domain)
                      << ',' << f.valid << ',' << f.depth_units << '\n';
        }
    }

    summary << "depth_to_color_rotation_column_major=";
    for (float v : r.depth_to_color.rotation)
        summary << v << ' ';
    summary << "\ndepth_to_color_translation_m=";
    for (float v : r.depth_to_color.translation)
        summary << v << ' ';
    summary << '\n';
    if (!p.clock)
        summary << "clock=unverified pairs=0\n";
    else
        summary << "clock=" << domain_name(*p.clock) << " origin_ms=" << p.first_ms
                << " interval_s=[" << p.start_s << ',' << p.end_s << "] tolerance_ms=" << p.tolerance_ms
                << " expected=" << p.expected << " pairs=" << p.pairs.size()
                << " usable_ratio=" << static_cast<double>(p.pairs.size()) / p.expected << '\n';

    std::vector<double> abs_offsets;
    std::vector<double> signed_offsets;
    for (const auto &pair : p.pairs)
    {
        const double delta = pair.depth_ms - pair.color_ms;
        signed_offsets.push_back(delta);
        abs_offsets.push_back(std::abs(delta));
        pairs << pair.color_index << ',' << pair.depth_index << ','
              << r.frames[color][pair.color_index].number << ',' << r.frames[depth][pair.depth_index].number
              << ',' << pair.color_ms << ',' << pair.depth_ms << ',' << (pair.color_ms-p.first_ms)/1000 << ','
              << delta << '\n';
    }
    if (!p.pairs.empty())
    {
        std::sort(abs_offsets.begin(), abs_offsets.end());
        const auto quantile = [&](double q) { return abs_offsets[static_cast<size_t>(std::ceil(q*abs_offsets.size()))-1]; };
        const auto [low, high] = std::minmax_element(signed_offsets.begin(), signed_offsets.end());
        summary << "depth_minus_color_ms_min=" << *low << " max=" << *high
                << " abs_median=" << quantile(0.5) << " abs_p95=" << quantile(0.95)
                << " abs_mean=" << std::accumulate(abs_offsets.begin(),abs_offsets.end(),0.)/abs_offsets.size() << '\n';
    }

    inventory.close();
    pairs.close();
    summary.close();
    std::ifstream read(out / "acquisition.txt");
    std::cout << read.rdbuf();
}

double number(const std::string &text)
{
    size_t length = 0;
    const double value = std::stod(text, &length);
    if (length != text.size() || !std::isfinite(value))
        throw std::runtime_error("Invalid value: " + text);
    return value;
}

int run(int argc, char **argv)
{
    const std::string command = argc > 1 ? argv[1] : "";
    if ((command == "record" || command == "preview") &&
        argc >= 5)
    {
        bool guided = false, treadmill = false;
        std::string belt;
        for (int i=5; i<argc; ++i)
        {
            std::string key = argv[i];
            if (key == "--guided") guided = true;
            else if (key == "--treadmill") treadmill = true;
            else if (key == "--belt-kmh" && i+1<argc)
            {
                belt = argv[++i];
                treadmill = true;
                if (!decimal(belt).value_or(0)) throw std::runtime_error("Проверьте скорость полотна");
            }
            else throw std::runtime_error("Неизвестный параметр захвата");
        }
        capture_live(argv[2], argv[3], number(argv[4]), command == "record", guided, belt, treadmill);
        return 0;
    }
    if (command == "belt" && (argc == 12 || argc == 13))
    {
        std::array<double,8> pixels;
        for (size_t i=0;i<8;++i) pixels[i]=number(argv[i+4]);
        fit_belt(argv[2],argv[3],pixels,argc==13 ? argv[12] : "");
        return 0;
    }
    if (command=="floor-cal" && argc==10)
    {
        std::array<float,6> pixels{};
        for (size_t i=0;i<pixels.size();++i) pixels[i]=number(argv[i+4]);
        fit_corridor(argv[2],argv[3],pixels);
        return 0;
    }
    if (command=="series" && argc>=4)
    {
        std::vector<Json> reports;
        for (int i=3;i<argc;++i)
        {
            std::ifstream file(argv[i]);
            if (!file) throw std::runtime_error("Не удалось открыть результат прохода");
            reports.push_back(Json::parse(file));
        }
        auto result=summarize_walks(reports);
        if (!fs::create_directory(argv[2])) throw std::runtime_error("Каталог серии уже существует");
        write_json(fs::path(argv[2])/"series.json",result);
        std::cout<<result.dump(2)<<'\n';
        return 0;
    }
    if (command == "floor" && argc == 11)
    {
        std::array<float,6> pixels{};
        for (size_t i=0; i<pixels.size(); ++i)
            pixels[i] = static_cast<float>(number(argv[i+5]));
        calibrate(argv[2], argv[3], number(argv[4]), pixels);
        return 0;
    }
    if (argc < 4 || (command != "inspect" && command != "analyze"))
    {
        std::cerr << "gait-cli inspect INPUT OUTPUT [--start S --end S --preview-step N]\n"
                     "gait-cli analyze INPUT OUTPUT [--participant CODE --start S --end S --floor FILE --manual CSV]\n"
                     "                 [--mode treadmill|overground --belt-kmh V] [--python PATH --model PATH --overlay-step N]\n"
                     "                 [--window paired|edited --steady yes|no --setup confirmed|diagnostic]\n"
                     "                 [--events ankle|height] [--pose-region full|center] [--pose-probe full|center (overground trajectories only)]\n"
                     "gait-cli belt CAL_DB3 NEW_DIR U1 V1 U2 V2 U3 V3 U4 V4 [CHECK_TXT]\n"
                     "gait-cli record NEW_SESSION_DIRECTORY PARTICIPANT SECONDS [--guided] [--treadmill] [--belt-kmh V]\n"
                     "gait-cli preview NEW_DIRECTORY PARTICIPANT SECONDS [--guided]\n"
                     "gait-cli series NEW_DIR RESULT_JSON [RESULT_JSON ...]\n"
                     "gait-cli floor-cal CAL_DB3 NEW_DIR UA VA UB VB UC VC\n"
                     "gait-cli floor INPUT NEW_FILE TIME_S U0 V0 U1 V1 U2 V2\n";
        return 2;
    }
    double start = 0;
    bool explicit_start = false;
    std::optional<double> end;
    size_t preview_step = 0;
    AnalysisOptions options;
    bool region_set = false, events_set = false;
    options.python = fs::path(GAIT_DEFAULT_POSE_DEPS) / "venv/bin/python";
    options.model = fs::path(GAIT_DEFAULT_POSE_DEPS) / "pose_landmarker_lite.task";
    for (int i = 4; i < argc; i += 2)
    {
        if (i + 1 == argc)
            throw std::runtime_error("Missing option value");
        const std::string key = argv[i], value = argv[i+1];
        if (key == "--start")
        {
            start = number(value);
            explicit_start = true;
        }
        else if (key == "--end")
            end = number(value);
        else if (command == "analyze" && key == "--mode")
        {
            if (value != "overground" && value != "treadmill")
                throw std::runtime_error("Режим ходьбы: overground или treadmill");
            options.protocol.treadmill = value == "treadmill";
        }
        else if (command == "analyze" && key == "--belt-kmh")
        {
            options.belt_input = value;
            options.protocol.belt_m_s = belt_speed(value);
        }
        else if (command == "analyze" && key == "--setup" && (value=="confirmed" || value=="diagnostic"))
            options.setup=value;
        else if (command == "analyze" && key == "--window" && (value=="paired" || value=="edited"))
            options.window_method=value;
        else if (command == "analyze" && key == "--steady" && (value=="yes" || value=="no"))
            options.steady=value=="yes";
        else if (command == "analyze" && key == "--events" && (value=="ankle" || value=="height"))
        {
            events_set = true;
            options.ankle_events = value=="ankle";
        }
        else if (command == "analyze" && key == "--participant")
            options.participant = value;
        else if (command == "analyze" && key == "--pose-region" && (value=="full" || value=="center"))
        {
            options.pose_region = value;
            region_set = true;
        }
        else if (command == "analyze" && key == "--pose-probe" && (value=="full" || value=="center"))
            options.pose_probe = value;
        else if (command == "analyze" && key == "--floor")
            options.floor_path = value;
        else if (command == "analyze" && key == "--manual")
            options.manual_path = value;
        else if (command == "analyze" && key == "--model")
            options.model = value;
        else if (command == "analyze" && key == "--python")
            options.python = value;
        else if ((command == "inspect" && key == "--preview-step") ||
                 (command == "analyze" && key == "--overlay-step"))
        {
            const double n = number(value);
            if (n < 1 || n > 10000 || n != std::floor(n))
                throw std::runtime_error("Invalid preview step");
            if (key == "--overlay-step")
                options.overlay_step = static_cast<size_t>(n);
            else
                preview_step = static_cast<size_t>(n);
        }
        else
            throw std::runtime_error("Invalid option: " + key);
    }
    if (options.protocol.belt_m_s && !options.protocol.treadmill)
        throw std::runtime_error("Скорость полотна доступна только в режиме --mode treadmill");
    options.walking_interval = explicit_start && end.has_value();
    if (events_set && options.protocol.treadmill)
        throw std::runtime_error("Выбор --events доступен только для прохода по полу");
    if (region_set && (options.protocol.treadmill || !options.pose_probe.empty()))
        throw std::runtime_error("Область распознавания задаётся только для прохода по полу без --pose-probe");
    if (!options.pose_probe.empty() && (options.protocol.treadmill || !options.floor_path.empty() || !options.manual_path.empty()))
        throw std::runtime_error("Проверка поз доступна только для траекторий на полу без CAL и ручной разметки");
    if (options.protocol.treadmill && (explicit_start != end.has_value()))
        throw std::runtime_error("Задайте обе границы участка");
    if (options.protocol.treadmill && !options.floor_path.empty() && options.setup.empty())
        throw std::runtime_error("Подтвердите неизменность установки --setup confirmed или выберите --setup diagnostic");

    const fs::path output = argv[3];
    if (!fs::create_directory(output))
        throw std::runtime_error("Output directory already exists");
    if (preview_step)
        fs::create_directory(output / "preview");
    const auto recording = read_recording(argv[2], [&](int stream, size_t i, const rs2::video_frame &frame,
                                                      const Stamp &) {
        if (preview_step && stream == color && i % preview_step == 0)
            save_jpeg(output / "preview" / (std::to_string(i) + ".jpg"), frame);
    });
    const auto full = pair_frames(recording);
    if (full.pairs.size() >= 3)
    {
        auto info = review(recording,full,preview_step);
        if (command=="inspect") write_json(output/"review.json",info);
        if (options.protocol.treadmill && !explicit_start)
        {
            start=info.at("start");
            end=info.at("end").get<double>();
            options.window_method="paired";
        }
    }
    const auto pairing = pair_frames(recording, start, end);
    write_inspection(output, recording, pairing);
    for (int s : {color, depth})
    {
        if (recording.stored[s] && *recording.stored[s] != static_cast<int64_t>(recording.frames[s].size()))
            throw std::runtime_error("Число декодированных кадров отличается от числа сообщений в записи");
        if (pairing.invalid[s])
            throw std::runtime_error("Некорректный кадр или масштаб глубины");
    }
    if (recording.frames[color].empty() || recording.frames[depth].empty())
        throw std::runtime_error("Отсутствуют кадры цвета или глубины");
    if (!pairing.clock)
        throw std::runtime_error("Общий домен часов не подтверждён");
    if (pairing.pairs.size() < 3)
        throw std::runtime_error("Недостаточно RGB-D пар");
    if (command == "analyze")
    {
        if (options.protocol.treadmill && (recording.fps[color]!=30 || recording.fps[depth]!=30 ||
            pairing.pairs.size()<0.90*pairing.expected))
            throw std::runtime_error("Нужны профили 30 Гц и ≥90% пар. Исправьте участок или выберите другую запись");
        const auto result = run_analysis(argv[2],output,recording,pairing,options);
        std::cout << result.at("status").get<std::string>() << ": "
                  << result.at("reason").get<std::string>() << '\n';
    }
    return 0;
}
}
}

int main(int argc, char **argv)
{
    umask(0077);
    try
    {
        rs2::log_to_console(RS2_LOG_SEVERITY_ERROR);
        return gait::run(argc, argv);
    }
    catch (const std::exception &error)
    {
        std::cerr << "Ошибка: " << error.what() << '\n';
        return 1;
    }
}
