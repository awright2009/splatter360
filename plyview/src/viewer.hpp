#pragma once
#include "view.hpp"
#include <chrono>
#include <fstream>

// Shared interactive state for the WGL and GLX front ends.
struct Pose
{
    double time;
    V pos, f, u;
};
struct Viewer
{
    Scene scene;
    Camera cam;
    Renderer renderer;
    std::filesystem::path file;
    std::vector<Pose> poses;
    int indexPose = 0;
    Mode mode = Auto;
    bool sh = true, quit = false;
    float speed = 1;

    static constexpr auto interval = std::chrono::milliseconds(8);
    void turn(float dx, float dy)
    {
        cam.yaw += dx * .002f;
        cam.pitch = std::clamp(cam.pitch - dy * .002f, -1.569f, 1.569f);
    }
    void travel(int forward, int right, int up, float dt)
    {
        V dir = cam.look() * float(forward) + cam.right() * float(right) + cam.upVec() * float(up);
        cam.eye = cam.eye + unit(dir) * (speed * std::min(dt, .05f));
    }
    void jump(int i)
    {
        if (poses.empty())
            return;
        int n = int(poses.size());
        indexPose = (i + n) % n;
        auto p = poses[indexPose];
        cam.up = cam.forward = -1;
        cam.left = false;
        cam.customF = p.f;
        cam.customUp = p.u;
        cam.yaw = cam.pitch = 0;
        cam.eye = (p.pos - scene.center) * cam.scale;
    }
    void startView()
    {
        cam = Camera{};
        indexPose = 0;
        if (scene.splats.empty())
        {
            if (poses.empty())
                cam.home(scene.radius);
            else
                jump(int(poses.size() / 2));
            return;
        }
        cam.orient(3, 5, false); // -Y up, -Z forward for untagged splat files
        if (!poses.empty())
        {
            // Borrow only the orientation. The mean may be off the camera path.
            auto distance2 = [&](const Pose &p) {
                V d = (p.pos - scene.center) - scene.centroid;
                return dot(d, d);
            };
            int nearest = 0;
            for (int i = 1; i < int(poses.size()); ++i)
                if (distance2(poses[i]) < distance2(poses[nearest]))
                    nearest = i;
            jump(nearest);
        }
        cam.eye = scene.centroid;
    }
    void loadScene(const std::filesystem::path &path)
    {
        auto s = readPly(path);
        try
        {
            renderer.upload(s);
        }
        catch (...)
        {
            renderer.upload(scene);
            throw;
        }
        scene = std::move(s);
        file = path;
        mode = Auto;
        poses.clear();
        auto viewsPath = path;
        viewsPath += ".views";
        std::ifstream in(viewsPath);
        Pose p;
        while (in >> p.time >> p.pos.x >> p.pos.y >> p.pos.z >> p.f.x >> p.f.y >> p.f.z >> p.u.x >> p.u.y >> p.u.z)
        {
            p.f = unit(p.f);
            p.u = unit(cross(cross(p.f, p.u), p.f));
            if (len(p.u) > .99f && std::isfinite(len(p.pos)))
                poses.push_back(p);
        }
        speed = scene.radius * (poses.empty() ? .55f : .008f);
        startView();
    }
    void selectCommand(int id)
    {
        if (id >= 10 && id <= 13)
            mode = Mode(id - 10);
        if (id == 14)
            sh = !sh;
        if (id == 55)
            cam.eye = scene.centroid * cam.scale;
        if (id == 15)
            cam.home(scene.radius);
        if (id == 16 || id == 17)
            jump(indexPose + (id == 16 ? -1 : 1));
        if ((id == 18 || id == 19) && !poses.empty())
        {
            // Camera timestamps can have gaps or irregular sample rates.
            double target = poses[indexPose].time + (id == 18 ? -60.0 : 60.0);
            int best = indexPose;
            for (int i = 0; i < int(poses.size()); ++i)
                if (std::abs(poses[i].time - target) < std::abs(poses[best].time - target))
                    best = i;
            jump(best);
        }
        if (id >= 20 && id <= 35)
        {
            int u = id < 30 ? id - 20 : (cam.up < 0 ? (scene.splats.empty() ? 2 : 3) : cam.up);
            int f = id >= 30 ? id - 30 : (cam.forward < 0 ? 5 : cam.forward);
            cam.orient(u, f, cam.left);
            if (scene.splats.empty())
                cam.home(scene.radius);
        }
        if (id == 40 || id == 41)
            cam.left = id == 41;
        if (id >= 50 && id <= 52)
            cam.scale = std::clamp(id == 52 ? 1.f : cam.scale * (id == 50 ? 2.f : .5f), 1.f / 1024, 1024.f);
        if (id == 53 || id == 54)
            speed = std::clamp(speed * (id == 53 ? 2.f : .5f), scene.radius * .000001f, scene.radius * 128);
    }
};
