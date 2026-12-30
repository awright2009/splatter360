#include "view.hpp"
#include <bit>
#include <fstream>
#include <map>
#include <sstream>
using namespace std;
namespace
{
enum Type
{
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    F32,
    F64,
    Scalar
};
Type type(const string &s)
{
    static const map<string, Type> types = {{"char", I8},   {"int8", I8},     {"uchar", U8},   {"uint8", U8},
                                            {"short", I16}, {"int16", I16},   {"ushort", U16}, {"uint16", U16},
                                            {"int", I32},   {"int32", I32},   {"uint", U32},   {"uint32", U32},
                                            {"float", F32}, {"float32", F32}, {"double", F64}, {"float64", F64}};
    auto it = types.find(s);
    if (it == types.end())
        throw runtime_error("Unsupported PLY property type");
    return it->second;
}
struct Prop
{
    Type value, count;
    string name;
};
struct Element
{
    string name;
    size_t count;
    vector<Prop> props;
};
void check(bool ok)
{
    if (!ok)
        throw runtime_error("Invalid, unsupported or truncated PLY data");
}
struct Reader
{
    ifstream in;
    bool ascii = false, big = false;
    Reader(const filesystem::path &p) : in(p, ios::binary)
    {
        if (!in)
            throw runtime_error("Cannot open PLY file");
    }
    template <class T> T binary()
    {
        T x{};
        in.read(reinterpret_cast<char *>(&x), sizeof x);
        check(bool(in));
        if (big && sizeof x > 1)
        {
            auto b = reinterpret_cast<char *>(&x);
            reverse(b, b + sizeof x);
        }
        return x;
    }
    double number(Type t)
    {
        if (ascii)
        {
            double d;
            check(bool(in >> d));
            return d;
        }
        switch (t)
        {
        case I8:
            return binary<int8_t>();
        case U8:
            return binary<uint8_t>();
        case I16:
            return binary<int16_t>();
        case U16:
            return binary<uint16_t>();
        case I32:
            return binary<int32_t>();
        case U32:
            return binary<uint32_t>();
        case F32:
            return binary<float>();
        case F64:
            return binary<double>();
        default:
            throw runtime_error("Bad scalar type");
        }
    }
    unsigned index(Type t, unsigned limit)
    {
        double d = number(t);
        check(d >= 0 && d <= limit && trunc(d) == d);
        return unsigned(d);
    }
    vector<Element> header()
    {
        string l;
        vector<Element> elems;
        bool format = false;
        size_t bytes = 0;
        check(bool(getline(in, l)) && (l == "ply" || l == "ply\r"));
        while (getline(in, l))
        {
            bytes += l.size() + 1;
            check(bytes <= 1024 * 1024);
            istringstream row(l);
            string k, a, b, c;
            row >> k;
            if (k == "format")
            {
                row >> a >> b;
                check(!format && b == "1.0");
                ascii = a == "ascii";
                big = a == "binary_big_endian";
                check(ascii || big || a == "binary_little_endian");
                format = true;
            }
            else if (k == "element")
            {
                size_t n;
                check(bool(row >> a >> n) && n <= 20000000 && elems.size() < 256);
                elems.push_back({a, n, {}});
            }
            else if (k == "property")
            {
                check(!elems.empty());
                Type count = Scalar;
                row >> a;
                if (a == "list")
                {
                    row >> c >> a;
                    count = type(c);
                    check(count < F32);
                }
                check(bool(row >> b) && elems.back().props.size() < 512);
                elems.back().props.push_back({type(a), count, b});
            }
            else if (k == "end_header")
            {
                check(format);
                return elems;
            }
            else
                check(k == "comment" || k == "obj_info" || k.empty());
        }
        throw runtime_error("Missing end_header");
    }
};
} // namespace
Scene readPly(const filesystem::path &path)
{
    Reader r(path);
    auto elems = r.header();
    Scene s;
    unsigned total = 0;
    for (auto &e : elems)
        if (e.name == "vertex")
        {
            check(!total && e.count > 0);
            total = unsigned(e.count);
        }
    check(total != 0);
    V lo{1e30f, 1e30f, 1e30f}, hi = lo * (-1.f);
    for (auto &e : elems)
    {
        check(!e.props.empty() || !e.count);
        map<string, int> fields;
        int j = 0;
        for (auto &p : e.props)
        {
            if (p.count == Scalar)
                check(fields.emplace(p.name, j).second);
            ++j;
        }
        auto idx = [&](string k) {
            auto it = fields.find(k);
            return it == fields.end() ? -1 : it->second;
        };
        bool vertex = e.name == "vertex";
        int x = idx("x"), y = idx("y"), z = idx("z"), rgb[] = {idx("red"), idx("green"), idx("blue")};
        int dc[3], scale[3], q[4], rest[45], op = idx("opacity"), nrest = 0;
        for (int i = 0; i < 3; i++)
        {
            dc[i] = idx("f_dc_" + to_string(i));
            scale[i] = idx("scale_" + to_string(i));
        }
        for (int i = 0; i < 4; i++)
            q[i] = idx("rot_" + to_string(i));
        for (int i = 0; i < 45; i++)
        {
            rest[i] = idx("f_rest_" + to_string(i));
            if (rest[i] >= 0)
                nrest = i + 1;
        }
        bool hasDC = min({dc[0], dc[1], dc[2]}) >= 0;
        bool gauss = vertex && hasDC && op >= 0 && scale[0] >= 0;
        if (vertex)
        {
            check(min({x, y, z}) >= 0);
            s.vertices.reserve(min(total, 1000000u));
        }
        // Splatter360 exports tightly packed little-endian float rows.
        // Check the payload before reserving memory for multi-million-splat scenes.
        const bool packed =
            vertex && !r.ascii && !r.big && endian::native == endian::little &&
            all_of(e.props.begin(), e.props.end(), [](const Prop &p) { return p.count == Scalar && p.value == F32; });
        if (packed)
        {
            auto start = r.in.tellg();
            r.in.seekg(0, ios::end);
            check(start >= 0 && r.in.tellg() - start >= streamoff(total) * streamoff(e.props.size()) * 4);
            r.in.seekg(start);
        }
        if (gauss)
        {
            check(total <= 9000000 && scale[1] >= 0 && scale[2] >= 0 && *min_element(q, q + 4) >= 0);
            check((nrest == 0 || nrest == 9 || nrest == 24 || nrest == 45) &&
                  all_of(rest, rest + nrest, [](int i) { return i >= 0; }));
            s.splats.reserve(packed ? total : min(total, 500000u));
        }
        vector<float> f(e.props.size());
        vector<unsigned> face;
        for (size_t row = 0; row < e.count; ++row)
        {
            if (packed)
                check(bool(r.in.read(reinterpret_cast<char *>(f.data()), streamsize(f.size() * sizeof(float)))));
            else
            {
                j = 0;
                for (auto &p : e.props)
                {
                    if (p.count == Scalar)
                        f[j] = float(r.number(p.value));
                    else
                    {
                        unsigned n = r.index(p.count, 1000000);
                        if (e.name == "face" && (p.name == "vertex_indices" || p.name == "vertex_index"))
                        {
                            check(n >= 3 && s.triangles.size() + 3ull * (n - 2) <= 60000000);
                            face.resize(n);
                            for (auto &a : face)
                                a = r.index(p.value, total - 1);
                            for (unsigned i = 2; i < n; i++)
                                s.triangles.insert(s.triangles.end(), {face[0], face[i - 1], face[i]});
                        }
                        else
                            for (unsigned i = 0; i < n; i++)
                                r.number(p.value);
                    }
                    ++j;
                }
            }
            if (!vertex)
                continue;
            V pos{f[x], f[y], f[z]};
            check(isfinite(dot(pos, pos)) && dot(pos, pos) < 1e32f);
            lo = {min(lo.x, pos.x), min(lo.y, pos.y), min(lo.z, pos.z)};
            hi = {max(hi.x, pos.x), max(hi.y, pos.y), max(hi.z, pos.z)};
            auto color = [&](int i) {
                if (hasDC)
                    return .5f + .282094792f * f[dc[i]];
                int k = rgb[i];
                if (k < 0)
                    return .82f;
                Type t = e.props[k].value;
                return f[k] / (t == U16 ? 65535.f : t >= F32 ? 1.f : 255.f);
            };
            V c{color(0), color(1), color(2)};
            check(isfinite(dot(c, c)));
            s.vertices.push_back({pos, c});
            if (gauss)
            {
                Splat g{};
                float w = f[q[0]];
                V v{f[q[1]], f[q[2]], f[q[3]]};
                float norm = sqrtf(w * w + dot(v, v));
                check(norm > 1e-9f && isfinite(norm));
                w /= norm;
                v = v * (1 / norm);
                auto column = [&](int i) {
                    V a = axis(2 * i);
                    float l = f[scale[i]];
                    check(isfinite(l) && l < 35);
                    return (a + cross(v, a * w + cross(v, a)) * 2) * expf(l);
                };
                g.a = column(0);
                g.b = column(1);
                g.c = column(2);
                check(isfinite(f[op]));
                g.alpha = 1 / (1 + expf(-f[op]));
                for (int i = 0; i < nrest; i++)
                {
                    float a = f[rest[i]];
                    check(isfinite(a));
                    g.sh[(i % (nrest / 3)) * 3 + i / (nrest / 3)] = a;
                }
                s.splats.push_back(g);
            }
        }
    }
    s.center = (lo + hi) * .5f;
    s.radius = len(hi - lo) * .5f;
    if (s.radius < 1e-10f)
        s.radius = 1;
    // Keep the renderer centered on the bounds. Accumulate in double so even
    // millions of points, including the distant sky, contribute equally.
    double xSum = 0, ySum = 0, zSum = 0;
    for (auto &v : s.vertices)
    {
        xSum += double(v.p.x) - s.center.x;
        ySum += double(v.p.y) - s.center.y;
        zSum += double(v.p.z) - s.center.z;
        v.p = v.p - s.center;
    }
    s.centroid = {float(xSum / total), float(ySum / total), float(zSum / total)};
    return s;
}
