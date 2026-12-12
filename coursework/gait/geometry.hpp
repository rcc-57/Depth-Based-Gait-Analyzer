#pragma once

#include "recording.hpp"

namespace gait
{
struct Vec3
{
    double x, y, z;
};

Vec3 operator+(Vec3 a, Vec3 b);
Vec3 operator-(Vec3 a, Vec3 b);
Vec3 operator*(Vec3 a, double s);
double dot(Vec3 a, Vec3 b);

struct Floor
{
    Vec3 origin, along, lateral, up;
    Vec3 coordinates(Vec3 p) const;
};

// Three camera-space points on the floor, second in the direction of walking.
Floor make_floor(Vec3 origin, Vec3 forward, Vec3 across);
Floor read_floor(const fs::path &path);

class DepthToColor
{
public:
    explicit DepthToColor(const Recording &profile);
    void update(const rs2::depth_frame &frame);
    std::optional<Vec3> sample(float x, float y) const;

private:
    rs2_intrinsics depth_, color_;
    rs2_extrinsics extrinsics_;
    std::vector<std::array<float, 3>> rays_;
    std::vector<float> z_;
};
}
