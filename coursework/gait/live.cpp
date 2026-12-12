#include "live.hpp"
#include "analysis.hpp"
#include "image.hpp"

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <ctime>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

namespace gait
{
namespace
{
volatile std::sig_atomic_t stop_requested = 0;
void interrupt(int) { stop_requested = 1; }

std::string utc_now()
{
    const auto now = std::time(nullptr);
    std::tm utc{};
    gmtime_r(&now, &utc);
    char iso[32];
    std::strftime(iso, sizeof(iso), "%FT%TZ", &utc);
    return iso;
}

bool is_d455f(const rs2::device &device)
{
    std::string name = info(device, RS2_CAMERA_INFO_NAME);
    for (char &c : name)
        if (c >= 'a' && c <= 'z')
            c -= 'a' - 'A';
    return name.find("D455F") != std::string::npos;
}

rs2::config camera_config(const rs2::pipeline &pipeline, const rs2::device &device)
{
    const auto serial = info(device,RS2_CAMERA_INFO_SERIAL_NUMBER);
    auto prepare = [&](int rgb_i, int rgb_w, int rgb_h, int z_i, int z_w, int z_h) {
        rs2::config config;
        config.enable_device(serial);
        config.enable_stream(RS2_STREAM_COLOR,rgb_i,rgb_w,rgb_h,RS2_FORMAT_RGB8,30);
        config.enable_stream(RS2_STREAM_DEPTH,z_i,z_w,z_h,RS2_FORMAT_Z16,30);
        return config;
    };
    auto preferred = prepare(0,1280,720,0,848,480);
    if (preferred.can_resolve(pipeline))
        return preferred;
    std::array<std::vector<rs2::video_stream_profile>,2> alternatives;
    for (const auto &sensor : device.query_sensors())
        for (const auto &profile : sensor.get_stream_profiles())
        {
            const bool rgb = profile.stream_type() == RS2_STREAM_COLOR && profile.format() == RS2_FORMAT_RGB8;
            const bool z = profile.stream_type() == RS2_STREAM_DEPTH && profile.format() == RS2_FORMAT_Z16;
            if ((!rgb && !z) || profile.fps() != 30)
                continue;
            auto video = profile.as<rs2::video_stream_profile>();
            if (video && video.width() >= 640 && video.height() >= 480)
                alternatives[rgb ? color : depth].push_back(video);
        }
    for (auto &profiles : alternatives)
        std::stable_sort(profiles.begin(),profiles.end(),[](const auto &a,const auto &b) {
            return a.width()*a.height() < b.width()*b.height();
        });
    for (const auto &rgb : alternatives[color])
        for (const auto &z : alternatives[depth])
        {
            auto config = prepare(rgb.stream_index(),rgb.width(),rgb.height(),z.stream_index(),z.width(),z.height());
            if (config.can_resolve(pipeline))
                return config;
        }
    throw std::runtime_error("Нет совместимых профилей RGB8 и Z16 от 640 × 480 при 30 Гц");
}
}

void capture_live(const fs::path &directory, const std::string &participant, double seconds, bool record)
{
    validate_participant(participant);
    if (!(seconds >= 1 && seconds <= 120))
        throw std::runtime_error("Длительность записи должна быть от 1 до 120 с");
    // Reserve room for raw RGB-D + container metadata and stop if free space runs low.
    if (record && fs::space(directory.has_parent_path() ? directory.parent_path() : fs::current_path()).available <
        static_cast<uintmax_t>(seconds * 130000000.) + 250000000)
        throw std::runtime_error("Недостаточно места для записи RGB-D");

    stop_requested = 0;
    std::signal(SIGINT, interrupt);
    std::signal(SIGTERM, interrupt);
    rs2::context context;
    std::optional<rs2::device> selected;
    const auto devices = context.query_devices();
    std::string open_error;
    for (size_t i = 0; i < devices.size(); ++i)
    {
        try
        {
            auto device = devices[i];
            if (is_d455f(device))
            {
                if (selected)
                    throw std::runtime_error("Подключите одну D455f");
                selected = std::move(device);
            }
        }
        catch (const rs2::error &error)
        {
            open_error = error.what();
        }
    }
    if (!selected)
        throw std::runtime_error("D455f недоступна" + (open_error.empty() ? std::string{} : ": " + open_error));

    const auto serial = info(*selected, RS2_CAMERA_INFO_SERIAL_NUMBER);
    const auto date = utc_now();
    if (!fs::create_directory(directory))
        throw std::runtime_error("Каталог сеанса уже существует");
    const auto partial = directory / "recording.partial.db3";
    const auto finished = directory / "recording.db3";
    const auto metadata = directory / "session.json";
    Json session{{"schema_version",1},{"session_id",directory.filename().string()},
        {"participant",participant},{"created_utc",date},{"status","incomplete"},
        {"device",info(*selected,RS2_CAMERA_INFO_NAME)},{"serial",serial},
        {"firmware",info(*selected,RS2_CAMERA_INFO_FIRMWARE_VERSION)},{"usb",info(*selected,RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR)},
        {"recording",partial.filename().string()}};
    if (record)
        write_json(metadata,session);

    rs2::pipeline pipeline(context);
    auto config = camera_config(pipeline,*selected);
    if (record)
        config.enable_record_to_file(partial.string());
    const auto profiles = pipeline.start(config);
    const auto rgb_intrinsics = profiles.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>().get_intrinsics();
    const auto z_intrinsics = profiles.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>().get_intrinsics();
    session["color_profile"] = {{"width",rgb_intrinsics.width},{"height",rgb_intrinsics.height},{"format","RGB8"},{"fps",30}};
    session["depth_profile"] = {{"width",z_intrinsics.width},{"height",z_intrinsics.height},{"format","Z16"},{"fps",30}};

    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    auto last_rgb = start, last_depth = start;
    auto last_preview = start - std::chrono::seconds(1);
    size_t complete = 0;
    while (!stop_requested && std::chrono::duration<double>(Clock::now()-start).count() < seconds)
    {
        rs2::frameset frames;
        const bool got = pipeline.try_wait_for_frames(&frames,250);
        const auto now = Clock::now();
        if (got)
        {
            const auto rgb = frames.get_color_frame();
            const auto z = frames.get_depth_frame();
            const bool valid_rgb = rgb && describe_frame(color,rgb,rgb_intrinsics).valid;
            const bool valid_z = z && describe_frame(depth,z,z_intrinsics).valid;
            if (valid_rgb)
                last_rgb = now;
            if (valid_z)
                last_depth = now;
            if (valid_rgb && valid_z)
                ++complete;
            if (valid_rgb && now-last_preview >= std::chrono::milliseconds(250))
            {
                const auto next = directory / "preview.tmp.jpg";
                save_jpeg(next,rgb);
                fs::rename(next,directory / "preview.jpg");
                last_preview = now;
                if (record && fs::space(directory).available < 200000000)
                    throw std::runtime_error("Недостаточно свободного места для завершения записи");
            }
        }
        if (now-std::min(last_rgb,last_depth) > std::chrono::seconds(2))
            throw std::runtime_error("Потерян цвет или глубина. Сеанс оставлен неполным.");
    }
    pipeline.stop();
    if (!record)
    {
        std::cout << "Предпросмотр завершён\n";
        return;
    }
    if (complete < 3)
        throw std::runtime_error("Слишком мало кадров, запись оставлена неполной");

    const auto recorded = read_recording(partial);
    if (!recorded.stored[color] || !recorded.stored[depth] ||
        *recorded.stored[color] != static_cast<int64_t>(recorded.frames[color].size()) ||
        *recorded.stored[depth] != static_cast<int64_t>(recorded.frames[depth].size()) ||
        pair_frames(recorded).pairs.size() < 3)
        throw std::runtime_error("Проверка записанного RGB-D файла не пройдена");
    session["live_framesets"] = complete;
    session["decoded_color"] = recorded.frames[color].size();
    session["decoded_depth"] = recorded.frames[depth].size();
    session["recording"] = finished.filename().string();
    session["status"] = "complete";
    const auto metadata_ready = directory / "session.complete.json";
    write_json(metadata_ready,session);
    // Session directory belongs to this invocation and is private.
    fs::rename(partial,finished);
    fs::rename(metadata_ready,metadata);
    std::cout << finished.string() << '\n';
}
}
