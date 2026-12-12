#include "recording.hpp"

#include <sqlite3.h>

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <stdexcept>

namespace gait
{
namespace
{
struct Database
{
    std::unique_ptr<sqlite3, decltype(&sqlite3_close)> db{nullptr, sqlite3_close};

    explicit Database(const fs::path &path)
    {
        sqlite3 *raw = nullptr;
        const int result = sqlite3_open_v2(path.c_str(), &raw, SQLITE_OPEN_READONLY, nullptr);
        db.reset(raw);
        if (result != SQLITE_OK)
            throw std::runtime_error(std::string("SQLite: ") + sqlite3_errmsg(db.get()));
    }

    auto query(const char *sql) const
    {
        sqlite3_stmt *raw = nullptr;
        const int result = sqlite3_prepare_v2(db.get(), sql, -1, &raw, nullptr);
        std::unique_ptr<sqlite3_stmt, decltype(&sqlite3_finalize)> statement(raw, sqlite3_finalize);
        if (result != SQLITE_OK)
            throw std::runtime_error(std::string("SQLite: ") + sqlite3_errmsg(db.get()));
        return statement;
    }
};

std::array<std::optional<int64_t>, 2> inspect_db(const fs::path &path)
{
    Database db(path);
    auto integrity = db.query("PRAGMA quick_check");
    if (sqlite3_step(integrity.get()) != SQLITE_ROW ||
        std::string(reinterpret_cast<const char *>(sqlite3_column_text(integrity.get(), 0))) != "ok")
        throw std::runtime_error("SQLite quick_check failed");

    auto images = db.query(
        "SELECT t.name,count(m.id) FROM topics t LEFT JOIN messages m ON m.topic_id=t.id "
        "WHERE t.type IN ('sensor_msgs/msg/Image','sensor_msgs/msg/CompressedImage') "
        "AND (t.name LIKE '/device_%/sensor_%/Color_%/image/data%' "
        "OR t.name LIKE '/device_%/sensor_%/Depth_%/image/data%') GROUP BY t.id");
    std::array<std::optional<int64_t>, 2> counts;
    int result;
    while ((result = sqlite3_step(images.get())) == SQLITE_ROW)
    {
        const std::string name(reinterpret_cast<const char *>(sqlite3_column_text(images.get(), 0)));
        auto &count = counts[name.find("/Color_") != std::string::npos ? color : depth];
        count = count.value_or(0) + sqlite3_column_int64(images.get(), 1);
    }
    if (result != SQLITE_DONE)
        throw std::runtime_error(sqlite3_errmsg(db.db.get()));
    if (counts[color] || counts[depth])
        for (auto &count : counts)
            count = count.value_or(0);
    return counts;
}

struct Sensor
{
    rs2::sensor sensor;
    std::vector<rs2::stream_profile> profiles;
    bool open = false, started = false;

    explicit Sensor(rs2::sensor source) : sensor(std::move(source)) {}
    ~Sensor()
    {
        if (started)
            try { sensor.stop(); } catch (...) {}
        if (open)
            try { sensor.close(); } catch (...) {}
    }
};

int slot(rs2_stream type)
{
    return type == RS2_STREAM_COLOR ? color : depth;
}
}

std::string info(const rs2::device &device, rs2_camera_info key)
{
    return device.supports(key) ? device.get_info(key) : "";
}

std::string domain_name(rs2_timestamp_domain domain)
{
    return rs2_timestamp_domain_to_string(domain);
}

Stamp describe_frame(int stream, const rs2::video_frame &image, const rs2_intrinsics &intrinsics)
{
    const double ms = image.get_timestamp();
    const int bytes = stream == color ? 3 : 2;
    const auto format = stream == color ? RS2_FORMAT_RGB8 : RS2_FORMAT_Z16;
    const bool valid = std::isfinite(ms) && ms > 0 && image.get_profile().format() == format &&
        image.get_width() == intrinsics.width && image.get_height() == intrinsics.height &&
        image.get_stride_in_bytes() >= image.get_width() * bytes &&
        image.get_data_size() >= image.get_stride_in_bytes() * image.get_height();
    const float scale = stream == depth && valid ? image.as<rs2::depth_frame>().get_units() : 0;
    return {image.get_frame_number(),ms,image.get_frame_timestamp_domain(),
            valid && (stream == color || (std::isfinite(scale) && scale > 0)),scale};
}

Recording read_recording(const fs::path &path, const OnFrame &on_frame, bool check_db)
{
    if (!fs::is_regular_file(path))
        throw std::runtime_error("Recording is not a readable regular file: " + path.string());
    if (path.extension() != ".db3" && path.extension() != ".bag")
        throw std::runtime_error("Expected a RealSense .db3 or legacy .bag file");

    Recording output;
    if (path.extension() == ".db3" && check_db)
        output.stored = inspect_db(path);

    std::mutex mutex;
    std::condition_variable changed;
    std::exception_ptr callback_error;
    bool stopped = false;
    auto last_frame = std::chrono::steady_clock::now();

    rs2::context context;
    auto playback = context.load_device(path.string());
    output.duration_s = std::chrono::duration<double>(playback.get_duration()).count();
    output.name = info(playback, RS2_CAMERA_INFO_NAME);
    output.firmware = info(playback, RS2_CAMERA_INFO_FIRMWARE_VERSION);
    output.usb = info(playback, RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR);
    playback.set_real_time(false);
    playback.pause();
    playback.set_status_changed_callback([&](rs2_playback_status status) {
        if (status == RS2_PLAYBACK_STATUS_STOPPED)
        {
            std::lock_guard lock(mutex);
            stopped = true;
            changed.notify_all();
        }
    });

    std::array<rs2::video_stream_profile, 2> selected;
    std::vector<std::unique_ptr<Sensor>> sensors;
    for (const auto &sensor : playback.query_sensors())
    {
        auto prepared = std::make_unique<Sensor>(sensor);
        for (const auto &profile : sensor.get_stream_profiles())
        {
            const auto type = profile.stream_type();
            const auto format = profile.format();
            if ((type != RS2_STREAM_COLOR || format != RS2_FORMAT_RGB8) &&
                (type != RS2_STREAM_DEPTH || format != RS2_FORMAT_Z16))
                continue;
            const int stream = slot(type);
            if (selected[stream])
                throw std::runtime_error("Ambiguous RGB8/Z16 stream profile");
            selected[stream] = profile.as<rs2::video_stream_profile>();
            prepared->profiles.push_back(profile);
            output.fps[stream] = profile.fps();
            output.stream_index[stream] = profile.stream_index();
            output.intrinsics[stream] = selected[stream].get_intrinsics();
        }
        if (!prepared->profiles.empty())
            sensors.push_back(std::move(prepared));
    }
    if (!selected[color] || !selected[depth])
        throw std::runtime_error("Recording lacks RGB8 color or Z16 depth");
    output.depth_to_color = selected[depth].get_extrinsics_to(selected[color]);

    // Open every selected stream before resuming the device. Never start a pipeline that loops.
    for (auto &sensor : sensors)
    {
        sensor->sensor.open(sensor->profiles);
        sensor->open = true;
    }
    for (auto &sensor : sensors)
    {
        sensor->sensor.start([&](rs2::frame frame) {
            std::lock_guard lock(mutex);
            if (callback_error)
                return;
            try
            {
                auto image = frame.as<rs2::video_frame>();
                const int stream = slot(frame.get_profile().stream_type());
                const Stamp stamp = image ? describe_frame(stream,image,output.intrinsics[stream]) :
                    Stamp{frame.get_frame_number(),frame.get_timestamp(),frame.get_frame_timestamp_domain(),false,0};
                auto &frames = output.frames[stream];
                frames.push_back(stamp);
                if (on_frame && stamp.valid)
                    on_frame(stream, frames.size() - 1, image, stamp);
            }
            catch (...)
            {
                callback_error = std::current_exception();
            }
            last_frame = std::chrono::steady_clock::now();
            changed.notify_all();
        });
        sensor->started = true;
    }
    playback.resume();
    {
        std::unique_lock lock(mutex);
        while (!stopped && !callback_error)
            if (changed.wait_until(lock, last_frame + std::chrono::seconds(20)) == std::cv_status::timeout &&
                std::chrono::steady_clock::now() >= last_frame + std::chrono::seconds(20))
                throw std::runtime_error("Playback stalled before EOF");
        if (callback_error)
            std::rethrow_exception(callback_error);
    }
    return output;
}
}
