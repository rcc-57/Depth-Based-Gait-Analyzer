#include "analysis.hpp"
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
    if ((command == "record" || command == "preview") && argc == 5)
    {
        capture_live(argv[2], argv[3], number(argv[4]), command == "record");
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
                     "                 [--python PATH --model PATH --overlay-step N]\n"
                     "gait-cli record NEW_SESSION_DIRECTORY PARTICIPANT SECONDS\n"
                     "gait-cli preview NEW_DIRECTORY PARTICIPANT SECONDS\n"
                     "gait-cli floor INPUT NEW_FILE TIME_S U0 V0 U1 V1 U2 V2\n";
        return 2;
    }
    double start = 0;
    bool explicit_start = false;
    std::optional<double> end;
    size_t preview_step = 0;
    AnalysisOptions options;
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
        else if (command == "analyze" && key == "--participant")
            options.participant = value;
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
    options.walking_interval = explicit_start && end.has_value();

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
