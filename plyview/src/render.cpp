#include "view.hpp"
#include <GL/glew.h>
#include <bit>
#include <cstddef>
#include <numeric>
using namespace std;
namespace
{
const char *common = R"glsl(#version 440 core
uniform vec3 eye,R,U,F;
uniform vec2 view;
uniform float focal,nearZ,farZ;
vec4 project(vec3 p) {
 return vec4(2.0*focal*p.xy/view,((farZ+nearZ)*p.z-2*farZ*nearZ)/(farZ-nearZ),p.z);
}
)glsl";
const char *solidVS = R"glsl(
layout(location=0) in vec3 pos;
layout(location=1) in vec3 rgb;
out vec3 tint;
void main(){
 vec3 d=pos-eye;
 gl_Position=project(vec3(dot(R,d),dot(U,d),dot(F,d)));
 tint=rgb;
}
)glsl";
const char *solidFS = R"glsl(
in vec3 tint;out vec4 frag;
uniform bool mesh;
void main(){
 if(!mesh&&length(gl_PointCoord-0.5)>0.5)discard;
 frag=vec4(tint,1);
}
)glsl";
const char *splatVS = R"glsl(
layout(location=0) in vec3 pos;
layout(location=1) in vec3 rgb;
layout(std430,binding=0) readonly buffer Data {float g[];};
uniform bool useSH;
out VS {vec4 color;vec3 cov;} vs;
vec3 triple(int i){return vec3(g[i],g[i+1],g[i+2]);}
vec3 shade(int i,vec3 d){
 float x=d.x,y=d.y,z=d.z;
 return rgb+0.488602512*(-y*triple(i)+z*triple(i+3)-x*triple(i+6))
 +1.09254843*(x*y*triple(i+9)-y*z*triple(i+12)-x*z*triple(i+18))
 +0.315391565*(3*z*z-1)*triple(i+15)+0.546274215*(x*x-y*y)*triple(i+21)
 -0.59004359*(y*(3*x*x-y*y)*triple(i+24)+x*(x*x-3*y*y)*triple(i+42))
 +2.89061144*x*y*z*triple(i+27)-0.4570458*(5*z*z-1)*(y*triple(i+30)+x*triple(i+36))
 +0.37317633*z*(5*z*z-3)*triple(i+33)+1.44530572*z*(x*x-y*y)*triple(i+39);
}
void main(){
 int i=gl_VertexID*55;
 vec3 d=pos-eye;
 vec3 p=vec3(dot(R,d),dot(U,d),dot(F,d));
 gl_Position=project(p);
 vs.color=vec4(0);vs.cov=vec3(0);
 // Reject grazing projections before their covariance diverges near the camera.
 if(any(greaterThan(abs(p.xy),vec2(3*p.z))))return;
 if(p.z<=nearZ||p.z>farZ||g[i]<0.001)return;
 mat3 axes=mat3(triple(i+1),triple(i+4),triple(i+7));
 vec3 a=(R-F*(p.x/p.z))*axes*(focal/p.z);
 vec3 b=(U-F*(p.y/p.z))*axes*(focal/p.z);
 vs.cov=vec3(dot(a,a)+.3,dot(a,b),dot(b,b)+.3);
 vs.color=vec4(useSH?shade(i+10,normalize(d)):rgb,g[i]);
}
)glsl";
const char *splatGS = R"glsl(
layout(points) in;
layout(triangle_strip,max_vertices=4) out;
in VS {vec4 color;vec3 cov;} vs[];
out vec2 uv;
flat out vec4 tint;
void main(){
 if(vs[0].color.a<=0)return;
 vec3 m=vs[0].cov;
 vec4 p=gl_in[0].gl_Position;
 vec2 margin=7.0*sqrt(m.xz)/view;
 if(any(greaterThan(abs(p.xy),p.ww*(vec2(1)+margin))))return;
 // Cholesky factor maps the unit Gaussian into the projected ellipse.
 float l=sqrt(m.x),k=m.y/l;
 mat2 A=mat2(l,k,0,sqrt(max(.00001,m.z-k*k)));
 for(int i=0;i<4;i++){
  tint=vs[0].color;
  uv=vec2(i%2,i/2)*7.0-3.5;
  gl_Position=p+vec4((A*uv)*2.0/view*p.w,0,0);
  EmitVertex();
 }
 EndPrimitive();
}
)glsl";
const char *splatFS = R"glsl(
in vec2 uv;flat in vec4 tint;
out vec4 frag;
void main(){
 float t=dot(uv,uv),a=tint.a*exp(-.5*t);
 if(t>12||a<.001)discard;
 frag=vec4(tint.rgb,a);
}
)glsl";
GLuint program(const char *vs, const char *fs, const char *gs = nullptr)
{
    GLuint p = glCreateProgram();
    auto attach = [&](GLenum stage, const char *src) {
        GLuint s = glCreateShader(stage);
        const char *source[] = {common, src};
        glShaderSource(s, 2, source, nullptr);
        glCompileShader(s);
        GLint ok;
        glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
        if (!ok)
        {
            char log[4096]{};
            glGetShaderInfoLog(s, sizeof log, nullptr, log);
            throw runtime_error(log);
        }
        glAttachShader(p, s);
        glDeleteShader(s);
    };
    attach(GL_VERTEX_SHADER, vs);
    attach(GL_FRAGMENT_SHADER, fs);
    if (gs)
        attach(GL_GEOMETRY_SHADER, gs);
    glLinkProgram(p);
    GLint ok;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok)
    {
        char log[4096]{};
        glGetProgramInfoLog(p, sizeof log, nullptr, log);
        throw runtime_error(log);
    }
    return p;
}
} // namespace
void Renderer::init()
{
    solid = program(solidVS, solidFS);
    gaussian = program(splatVS, splatFS, splatGS);
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glGenBuffers(1, &ebo);
    glGenBuffers(1, &attrs);
    glGenBuffers(1, &colors);
}
void Renderer::destroy()
{
    if (pending.valid())
        pending.wait();
    glDeleteProgram(solid);
    glDeleteProgram(gaussian);
    glDeleteBuffers(1, &attrs);
    glDeleteBuffers(1, &colors);
    glDeleteBuffers(1, &vbo);
    glDeleteBuffers(1, &ebo);
    glDeleteVertexArrays(1, &vao);
}
void Renderer::upload(const Scene &s)
{
    if (pending.valid())
        pending.get(); // release the old scene before it can be replaced
    static_assert(sizeof(Splat) == 55 * sizeof(float));
    GLint64 limit;
    glGetInteger64v(GL_MAX_SHADER_STORAGE_BLOCK_SIZE, &limit);
    if (s.splats.size() * sizeof(Splat) > size_t(limit))
        throw runtime_error("Scene exceeds the GPU storage block limit");
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, s.vertices.size() * sizeof(Vertex), s.vertices.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), nullptr);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void *)offsetof(Vertex, color));
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, s.triangles.size() * 4, s.triangles.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, attrs);
    glBufferData(GL_SHADER_STORAGE_BUFFER, s.splats.size() * sizeof(Splat), s.splats.data(), GL_STATIC_DRAW);
    if (glGetError() != GL_NO_ERROR)
        throw runtime_error("OpenGL buffer upload failed");
    sorted = false;
}
void Renderer::draw(const Scene &s, const Camera &c, int w, int h, Mode mode, float size, bool sh)
{
    glViewport(0, 0, w, h);
    glClearColor(.025f, .035f, .053f, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (s.vertices.empty() || w <= 0 || h <= 0)
        return;
    bool splat = !s.splats.empty() && (mode == Auto || mode == Splats);
    bool mesh = !splat && !s.triangles.empty() && (mode == Auto || mode == Mesh);
    GLuint p = splat ? gaussian : solid;
    glBindVertexArray(vao);
    glUseProgram(p);
    auto vec = [&](const char *name, V v) { glUniform3f(glGetUniformLocation(p, name), v.x, v.y, v.z); };
    V forward = c.look(), eye = c.eye * (1 / c.scale);
    vec("R", c.right());
    vec("U", c.vertical());
    vec("F", forward);
    vec("eye", eye);
    glUniform2f(glGetUniformLocation(p, "view"), float(w), float(h));
    glUniform1f(glGetUniformLocation(p, "focal"), .72f * float(h));
    glUniform1f(glGetUniformLocation(p, "nearZ"), s.radius * .00005f);
    glUniform1f(glGetUniformLocation(p, "farZ"), s.radius * 4 + len(eye));
    if (!splat)
    {
        glEnable(GL_DEPTH_TEST);
        glUniform1i(glGetUniformLocation(p, "mesh"), mesh);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
        glPointSize(size);
        if (mesh)
            glDrawElements(GL_TRIANGLES, GLsizei(s.triangles.size()), GL_UNSIGNED_INT, nullptr);
        else
            glDrawArrays(GL_POINTS, 0, GLsizei(s.vertices.size()));
        return;
    }
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUniform1i(glGetUniformLocation(p, "useSH"), sh);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, attrs);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, colors);
    // Camera uniforms always use the latest input. Only the back-to-front
    // blend order can lag, with at most one CPU job and no queued mouse events.
    if (pending.valid() && pending.wait_for(chrono::seconds(0)) == future_status::ready)
    {
        pending.get();
        publishOrder(pendingDir);
    }
    if (!pending.valid() && (!sorted || len(oldDir - forward) > 1e-6f))
    {
        if (!sorted || s.vertices.size() < 50000)
        {
            order(s, forward);
            publishOrder(forward);
        }
        else
        {
            pendingDir = forward;
            pending = async(launch::async, [this, &s, forward] { order(s, forward); });
        }
    }
    glDrawElements(GL_POINTS, GLsizei(s.vertices.size()), GL_UNSIGNED_INT, nullptr);
    glDisable(GL_BLEND);
}

// Called only on the GL thread after the worker relinquishes the staging arrays.
void Renderer::publishOrder(V direction)
{
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, ids.size() * sizeof(unsigned), ids.data(), GL_STREAM_DRAW);
    oldDir = direction;
    sorted = true;
}

void Renderer::order(const Scene &s, V forward)
{
    size_t n = s.vertices.size();
    keys.resize(n);
    ids.resize(n);
    temp.resize(n);
    for (unsigned i = 0; i < n; i++)
    {
        keys[i] = backToFrontKey(dot(s.vertices[i].p, forward));
        ids[i] = i;
    }
    for (int shift : {0, 16})
    {
        bins.assign(65536, 0);
        for (unsigned k : keys)
            ++bins[(k >> shift) & 65535];
        unsigned sum = 0;
        for (auto &v : bins)
        {
            unsigned m = v;
            v = sum;
            sum += m;
        }
        for (unsigned i : ids)
            temp[bins[(keys[i] >> shift) & 65535]++] = i;
        ids.swap(temp);
    }
}
