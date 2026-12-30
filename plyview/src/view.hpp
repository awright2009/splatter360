#pragma once
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <future>
#include <stdexcept>
#include <string>
#include <vector>

// Ascending radix order must draw larger depths first, including when
// centered coordinates straddle zero. Positive values precede all negatives.
inline unsigned backToFrontKey(float depth)
{
    unsigned bits = std::bit_cast<unsigned>(depth);
    return bits >> 31 ? bits : bits ^ 0x7fffffffu;
}

struct V
{
    float x = 0, y = 0, z = 0;
};
inline V operator+(V a, V b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
inline V operator-(V a, V b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
inline V operator*(V a, float b)
{
    return {a.x * b, a.y * b, a.z * b};
}
inline float dot(V a, V b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline V cross(V a, V b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float len(V a)
{
    return std::sqrt(dot(a, a));
}
inline V unit(V a)
{
    float n = len(a);
    return n > 0 ? a * (1 / n) : V{};
}
inline V axis(int i)
{
    constexpr V a[] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    return a[i];
}
struct Camera
{
    int up = 2, forward = 5;
    bool left = false;
    float yaw = 0, pitch = 0, scale = 1;
    V eye{}, customUp{}, customF{};
    V upVec() const
    {
        return up < 0 ? customUp : axis(up);
    }
    V flat() const
    {
        V f = forward < 0 ? customF : axis(forward), r = cross(f, upVec()) * (left ? -1.f : 1.f);
        return f * cosf(yaw) + r * sinf(yaw);
    }
    V look() const
    {
        return flat() * cosf(pitch) + upVec() * sinf(pitch);
    }
    V right() const
    {
        return cross(flat(), upVec()) * (left ? -1.f : 1.f);
    }
    V vertical() const
    {
        return cross(right(), look()) * (left ? -1.f : 1.f);
    }
    void orient(int u, int f, bool lh)
    {
        up = u;
        forward = (f / 2 == u / 2 ? (u / 2 == 1 ? 5 : 2) : f);
        left = lh;
        yaw = pitch = 0;
    }
    void home(float radius)
    {
        yaw = pitch = 0;
        eye = look() * (-2.2f * radius * scale);
    }
};
struct Vertex
{
    V p, color;
};
struct Splat
{
    float alpha;
    V a, b, c;
    float sh[45];
};
struct Scene
{
    std::vector<Vertex> vertices;
    std::vector<Splat> splats;
    std::vector<unsigned> triangles;
    V center{}, centroid{}; // centroid is relative to the bounding-box center
    float radius = 1;
};
Scene readPly(const std::filesystem::path &path);
enum Mode
{
    Auto,
    Points,
    Mesh,
    Splats
};
struct Renderer
{
    unsigned vao = 0, vbo = 0, ebo = 0, attrs = 0, colors = 0, solid = 0, gaussian = 0;
    std::vector<unsigned> ids, temp, keys, bins;
    V oldDir{};
    bool sorted = false;
    // Declared last so destruction joins the worker before releasing its buffers.
    std::future<void> pending;
    V pendingDir{};
    void order(const Scene &, V);
    void publishOrder(V);
    void init();
    void upload(const Scene &);
    void destroy();
    void draw(const Scene &, const Camera &, int width, int height, Mode, float size, bool sh);
};
