#include "viewer.hpp"
#include <fstream>
int main()
{
    for (int u = 0; u < 6; ++u)
        for (int f = 0; f < 6; ++f)
            for (bool left : {false, true})
            {
                Camera c;
                c.orient(u, f, left);
                if (dot(c.vertical(), axis(u)) < .999f || dot(c.look(), c.right()) != 0)
                    return 1;
                if (u / 2 != f / 2 && dot(c.look(), axis(f)) < .999f)
                    return 2;
                c.yaw = .5f;
                c.pitch = .8f;
                if (dot(cross(c.look(), c.vertical()), c.right()) * (left ? -1 : 1) < .999f)
                    return 3;
            }
    // Translating the origin through the scene must preserve blend order.
    for (float shift : {-32.f, -1.f, 0.f, 1.f, 32.f})
        for (int i = -5; i <= 5; ++i)
            if (backToFrontKey(shift + i + 1) >= backToFrontKey(shift + i))
                return 13;
    Viewer app;
    app.selectCommand(25);
    app.selectCommand(30);
    app.selectCommand(41);
    app.selectCommand(50);
    if (!app.cam.left || app.cam.up != 5 || app.cam.forward != 0 || app.cam.scale != 2)
        return 6;
    auto start = app.cam.eye;
    app.travel(0, 0, 1, .04f);
    if (std::abs(app.cam.eye.z - start.z + .04f) > .00001f)
        return 7;
    app.poses.push_back({0, {1, 2, 3}, axis(5), axis(2)});
    app.jump(-1);
    if (app.cam.left || app.cam.eye.y != 4 || app.cam.up != -1 || app.cam.look().z != -1)
        return 8;
    for (double t : {5.0, 58.5, 63.0, 119.0})
        app.poses.push_back({t, {1, 2, 3}, axis(5), axis(2)});
    app.selectCommand(19);
    if (app.indexPose != 2)
        return 10;
    app.selectCommand(19);
    app.selectCommand(19);
    if (app.indexPose != 4)
        return 11;
    app.selectCommand(18);
    app.selectCommand(18);
    if (app.indexPose != 0)
        return 12;
    {
        std::ofstream stream("packed.ply", std::ios::binary);
        stream << "ply\nformat binary_little_endian 1.0\nelement vertex 2\nproperty float z\nproperty float "
                  "y\nproperty float x\nend_header\n";
        const float coords[] = {1, 2, 3, 3, 2, 1};
        stream.write(reinterpret_cast<const char *>(coords), sizeof coords);
    }
    auto packed = readPly("packed.ply");
    if (packed.vertices.size() != 2 || packed.vertices.front().p.x != 1 || packed.vertices.back().p.z != 1)
        return 9;
    auto p = "sample.ply";
    std::ofstream(p)
        << "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nproperty "
           "uchar red\nproperty uchar green\nproperty uchar blue\nelement face 1\nproperty list uchar int "
           "vertex_indices\nend_header\n0 0 0 255 0 0\n1 0 0 0 255 0\n0 1 0 0 0 255\n3 0 1 2\n";
    auto s = readPly(p);
    // Bounds midpoint is (.5,.5,0), whereas the mean is (1/3,1/3,0).
    if (len(s.center + s.centroid - V{1.f / 3, 1.f / 3, 0}) > 1e-6f)
        return 14;
    Viewer test;
    test.scene = s;
    test.startView();
    if (len(test.cam.eye) < s.radius)
        return 15;
    test.scene.splats.resize(3);
    test.startView();
    if (len(test.cam.eye - s.centroid) > 1e-6f || test.cam.vertical().y > -.999f)
        return 16;
    test.poses = {{0, {0, 0, 0}, axis(2), axis(4)}, {1, {10, 10, 10}, axis(5), axis(2)}};
    test.startView();
    if (test.indexPose || test.cam.vertical().z < .999f || len(test.cam.eye - s.centroid) > 1e-6f)
        return 17;
    test.selectCommand(23);
    if (len(test.cam.eye - s.centroid) > 1e-6f)
        return 18;
    test.selectCommand(15);
    test.selectCommand(50);
    test.selectCommand(55);
    if (len(test.cam.eye - s.centroid * 2) > 1e-6f)
        return 19;
    if (s.triangles.size() != 3 || s.vertices[0].color.x != 1)
        return 4;
    std::ofstream("broken.ply") << "ply\nformat binary_little_endian 1.0\nelement vertex 3\nproperty float x\nproperty "
                                   "float y\nproperty float z\nend_header\n";
    try
    {
        readPly("broken.ply");
        return 5;
    }
    catch (const std::exception &)
    {
    }
}
