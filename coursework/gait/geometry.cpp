#include "geometry.hpp"

#include <librealsense2/rsutil.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>

namespace gait
{
Vec3 operator+(Vec3 a, Vec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
Vec3 operator*(Vec3 a, double s) { return {a.x*s, a.y*s, a.z*s}; }
double dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }

namespace
{
Vec3 cross(Vec3 a, Vec3 b)
{
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}

Vec3 normalized(Vec3 point, double minimum)
{
    const double length = std::sqrt(dot(point, point));
    if (!std::isfinite(length) || length < minimum)
        throw std::runtime_error("Недостаточное расстояние между калибровочными точками");
    return point * (1. / length);
}
}

Vec3 Floor::coordinates(Vec3 point) const
{
    const auto offset = point - origin;
    return {dot(offset, along), dot(offset, lateral), dot(offset, up)};
}

Floor make_floor(Vec3 origin, Vec3 forward, Vec3 across)
{
    const Vec3 along = normalized(forward - origin, 0.20);
    Vec3 up = normalized(cross(along, across - origin), 0.15);
    if (up.y > 0)
        up = up * -1;
    if (up.y > -0.3)
        throw std::runtime_error("Точки калибровки не задают устойчивую плоскость пола");
    return {origin, along, cross(up, along), up};
}

Floor read_floor(const fs::path &path)
{
    std::ifstream input(path);
    return parse_floor(input);
}

Floor parse_floor(std::istream &input)
{
    Vec3 origin{}, forward{}, across{};
    auto read = [&](Vec3 &p) {
        return static_cast<bool>(input >> p.x >> p.y >> p.z) &&
            std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && p.z > 0;
    };
    std::string extra;
    if (!read(origin) || !read(forward) || !read(across))
        throw std::runtime_error("Калибровка требует три строки X Y Z в метрах системы RGB-камеры");
    auto plane = make_floor(origin, forward, across);
    if (input >> extra)
    {
        if (extra != "inverse_depth_offset" || !(input >> plane.inverse_depth_offset) ||
            !std::isfinite(plane.inverse_depth_offset) || std::abs(plane.inverse_depth_offset) > .06 ||
            (input >> extra))
            throw std::runtime_error("Некорректная поправка обратной глубины");
    }
    return plane;
}

DepthToColor::DepthToColor(const Recording &profile, double inverse_depth_offset)
    : offset_(inverse_depth_offset), depth_(profile.intrinsics[depth]), color_(profile.intrinsics[color]),
      extrinsics_(profile.depth_to_color)
{
    for (const auto &camera : {depth_, color_})
        if (camera.width <= 0 || camera.height <= 0 || camera.fx <= 0 || camera.fy <= 0 ||
            !std::isfinite(camera.fx) || !std::isfinite(camera.fy) ||
            camera.model == RS2_DISTORTION_MODIFIED_BROWN_CONRADY)
            throw std::runtime_error("Неподдерживаемые параметры депроекции камеры");
    rays_.resize(static_cast<size_t>(depth_.width) * depth_.height);
    z_.resize(static_cast<size_t>(color_.width) * color_.height);
    auto rotation = extrinsics_;
    std::fill(std::begin(rotation.translation), std::end(rotation.translation), 0.f);
    for (int y = 0; y < depth_.height; ++y)
        for (int x = 0; x < depth_.width; ++x)
        {
            const float pixel[] = {static_cast<float>(x), static_cast<float>(y)};
            float ray[3];
            rs2_deproject_pixel_to_point(ray, &depth_, pixel, 1.f);
            rs2_transform_point_to_point(rays_[y * depth_.width + x].data(), &rotation, ray);
        }
}

void DepthToColor::update(const rs2::depth_frame &frame)
{
    std::fill(z_.begin(), z_.end(), std::numeric_limits<float>::infinity());
    const auto *pixels = static_cast<const uint8_t *>(frame.get_data());
    const size_t stride = frame.get_stride_in_bytes();
    const float scale = frame.get_units();
    for (int y = 0; y < depth_.height; ++y)
    {
        const auto *row = pixels + y * stride;
        for (int x = 0; x < depth_.width; ++x)
        {
            uint16_t raw = 0;
            std::memcpy(&raw,row+2*x,sizeof(raw));
            const float measured = raw * scale;
            if (measured < 0.6f || measured > 6.f)
                continue;
            const float distance = static_cast<float>(correct_depth(measured,offset_));
            if (distance < 0.6f || distance > 6.f)
                continue;
            const auto &ray = rays_[y * depth_.width + x];
            const float point[] = {ray[0] * distance + extrinsics_.translation[0],
                                   ray[1] * distance + extrinsics_.translation[1],
                                   ray[2] * distance + extrinsics_.translation[2]};
            if (point[2] <= 0)
                continue;
            float pixel[2];
            rs2_project_point_to_pixel(pixel, &color_, point);
            if (!(pixel[0] >= 0 && pixel[1] >= 0 &&
                  pixel[0] < color_.width - 0.5f && pixel[1] < color_.height - 0.5f))
                continue;
            const int u = static_cast<int>(pixel[0] + 0.5f);
            const int v = static_cast<int>(pixel[1] + 0.5f);
            float &value = z_[v * color_.width + u];
            value = std::min(value, point[2]);
        }
    }
}

std::optional<Vec3> DepthToColor::sample(float x, float y) const
{
    constexpr int radius = 5;
    std::array<float, 121> neighborhood{};
    size_t count = 0;
    const int u = static_cast<int>(std::lround(x)), v = static_cast<int>(std::lround(y));
    for (int j = std::max(0, v-radius); j <= std::min(color_.height-1, v+radius); ++j)
        for (int i = std::max(0, u-radius); i <= std::min(color_.width-1, u+radius); ++i)
        {
            const float sample = z_[j * color_.width + i];
            if (std::isfinite(sample) && (i-u)*(i-u) + (j-v)*(j-v) <= radius*radius)
                neighborhood[count++] = sample;
        }
    if (count < 3)
        return std::nullopt;
    std::sort(neighborhood.begin(), neighborhood.begin() + count);
    // Select the cluster around the lower quartile to reject background behind a thin limb.
    const float lower_quartile = neighborhood[count/4];
    auto low = std::lower_bound(neighborhood.begin(), neighborhood.begin() + count, lower_quartile - 0.06f);
    auto high = std::upper_bound(low, neighborhood.begin() + count, lower_quartile + 0.06f);
    if (high - low < 3)
        return std::nullopt;
    const float pixel[] = {x, y};
    float point[3];
    rs2_deproject_pixel_to_point(point, &color_, pixel, *(low + (high-low)/2));
    return Vec3{point[0], point[1], point[2]};
}
}
