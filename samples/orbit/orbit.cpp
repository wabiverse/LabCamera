/*-----------------------------------------------------------------------------
    LabCamera orbit sample

    What this is for: the camera a person evaluating LabCamera should be able
    to copy. It orbits a small subject with LabCamera's interaction controller,
    retargets the orbit centre with a hit test, and feeds the projection and
    view matrices into a real renderer.

    Surface: the C++ `lc::` classes in LabCameraInteraction.h and
    LabCameraHitTest.h, with the `lc_camera` / `lc_mount` structs as the state
    of record. This is the surface the LabGL tron showcase uses, and the one
    this sample borrows its camera recipe from.

    The C++ sample speaks `lc::InteractionController` because it is C++; the
    Swift sample speaks the `lc_i_*` C surface because Swift can consume the
    plain C header without C++ interoperability. The camera recipe is the same:
    world-up constraint, orbit-centre constraint, begin / update / end.

    Renderer: GLFW + OpenGL 3.3 core, fetched at a pinned tag. Deliberately not
    sokol: Navigator's sokol/imgui/tinygizmo stack is what made the old example
    expensive to fetch, and a camera sample does not need an immediate-mode UI.

    Subject scale: three 2-unit cubes on a 10-unit grid, orbit centre at the
    middle cube, camera about 15 units out. The interaction numbers are tuned
    for that scale. The controller normalizes pointer deltas by viewport size,
    so orbitSpeed 2.0 reads a 100-point horizontal drag on a 900-point view as
    about 12.7 degrees of yaw (about 9 degrees on the sample's 1280-point
    window); dollySpeed 8.0 with a 60-point synthetic scroll notch moves about
    0.6 units at 800 points height. Those ratios are display-independent; the
    pixel conversion below cancels when the pointer and viewport share a unit.
    A subject 0.15 units across wants different numbers; the input buffer is in
    world units too.

    Units: GLFW reports the cursor in window coordinates, which are points on a
    Retina display, while the framebuffer and LabCamera's viewport are pixels.
    The sample scales the cursor and the synthetic scroll notch by
    framebuffer/window size before they reach the camera. A pointer position and
    its viewport must be in the same unit or a hit ray lands at the wrong place
    and a drag's normalized delta is off by the display scale.

    Controls: drag to orbit, scroll to dolly, click to retarget the orbit
    centre. A click does not snap: an lc::TransitionController slerps the mount
    orientation to the new look-at over 500 ms with the eye fixed, which is a
    pan and tilt, not a move. A ring pulse marks the world-space click point. A click on a cube
    tints that cube; a click that misses the cubes retargets to LabCamera's
    default hit-tester point (ground plane or camera-facing plane) and leaves
    a small red/green/blue gnomon at the effective anchor. A drag that starts
    during the pan lands the pan immediately and orbits from there. The demo
    opens with a scripted long shot, an oblique closer shot, then the home
    pose. Press T for a tour of the three cubes; any pointer or scroll input
    cancels a tour and hands the camera back.

    Build with -DLABCAMERA_EXAMPLES=ON; this target is only configured then.

    Matrix note: lc_m44f stores columns as {x,y,z,w} lc_v4f values, which is
    already column-major. toFloat16 is the flattening OpenGL wants; doing it
    the other way around is the classic first-hour transpose bug.
 */

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <LabCamera/LabCamera.h>
#include <LabCamera/LabCameraAnimation.h>
#include <LabCamera/LabCameraHitTest.h>
#include <LabCamera/LabCameraInteraction.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

// ---------------------------------------------------------------------------
// A minimal OpenGL 3.3 loader
//
// GLFW supplies the context and glfwGetProcAddress; the functions this sample
// uses are loaded explicitly so no GL loader library is needed. GLFW_INCLUDE_NONE
// keeps the platform GL headers out of the way.
// ---------------------------------------------------------------------------

#ifdef _WIN32
#define LCGAPIENTRY __stdcall
#else
#define LCGAPIENTRY
#endif

typedef unsigned int GLenum;
typedef unsigned int GLuint;
typedef int GLint;
typedef int GLsizei;
typedef char GLchar;
typedef float GLfloat;
typedef ptrdiff_t GLsizeiptr;

#define GL_COLOR_BUFFER_BIT 0x00004000
#define GL_DEPTH_BUFFER_BIT 0x00000100
#define GL_DEPTH_TEST       0x0B71
#define GL_CULL_FACE        0x0B44
#define GL_BLEND            0x0BE2
#define GL_SRC_ALPHA        0x0302
#define GL_ONE_MINUS_SRC_ALPHA 0x0303
#define GL_LESS             0x0201
#define GL_TRIANGLES        0x0004
#define GL_LINES            0x0001
#define GL_FLOAT            0x1406
#define GL_FALSE            0
#define GL_ARRAY_BUFFER     0x8892
#define GL_STATIC_DRAW      0x88E4
#define GL_VERTEX_SHADER    0x8B31
#define GL_FRAGMENT_SHADER  0x8B30
#define GL_COMPILE_STATUS   0x8B81
#define GL_LINK_STATUS      0x8B82

typedef void (LCGAPIENTRY *PFNGLVIEWPORT)(GLint, GLint, GLsizei, GLsizei);
typedef void (LCGAPIENTRY *PFNGLCLEARCOLOR)(GLfloat, GLfloat, GLfloat, GLfloat);
typedef void (LCGAPIENTRY *PFNGLCLEAR)(GLenum);
typedef void (LCGAPIENTRY *PFNGLENABLE)(GLenum);
typedef void (LCGAPIENTRY *PFNGLDISABLE)(GLenum);
typedef void (LCGAPIENTRY *PFNGLDEPTHFUNC)(GLenum);
typedef void (LCGAPIENTRY *PFNGLGENVERTEXARRAYS)(GLsizei, GLuint*);
typedef void (LCGAPIENTRY *PFNGLBINDVERTEXARRAY)(GLuint);
typedef void (LCGAPIENTRY *PFNGLGENBUFFERS)(GLsizei, GLuint*);
typedef void (LCGAPIENTRY *PFNGLBINDBUFFER)(GLenum, GLuint);
typedef void (LCGAPIENTRY *PFNGLBUFFERDATA)(GLenum, GLsizeiptr, const void*, GLenum);
typedef void (LCGAPIENTRY *PFNGLVERTEXATTRIBPOINTER)(GLuint, GLint, GLenum, unsigned char, GLsizei, const void*);
typedef void (LCGAPIENTRY *PFNGLENABLEVERTEXATTRIBARRAY)(GLuint);
typedef GLuint (LCGAPIENTRY *PFNGLCREATESHADER)(GLenum);
typedef void (LCGAPIENTRY *PFNGLSHADERSOURCE)(GLuint, GLsizei, const GLchar* const*, const GLint*);
typedef void (LCGAPIENTRY *PFNGLCOMPILESHADER)(GLuint);
typedef void (LCGAPIENTRY *PFNGLGETSHADERIV)(GLuint, GLenum, GLint*);
typedef void (LCGAPIENTRY *PFNGLGETSHADERINFOLOG)(GLuint, GLsizei, GLsizei*, GLchar*);
typedef void (LCGAPIENTRY *PFNGLDELETESHADER)(GLuint);
typedef GLuint (LCGAPIENTRY *PFNGLCREATEPROGRAM)(void);
typedef void (LCGAPIENTRY *PFNGLATTACHSHADER)(GLuint, GLuint);
typedef void (LCGAPIENTRY *PFNGLLINKPROGRAM)(GLuint);
typedef void (LCGAPIENTRY *PFNGLGETPROGRAMIV)(GLuint, GLenum, GLint*);
typedef void (LCGAPIENTRY *PFNGLGETPROGRAMINFOLOG)(GLuint, GLsizei, GLsizei*, GLchar*);
typedef void (LCGAPIENTRY *PFNGLUSEPROGRAM)(GLuint);
typedef GLint (LCGAPIENTRY *PFNGLGETUNIFORMLOCATION)(GLuint, const GLchar*);
typedef void (LCGAPIENTRY *PFNGLUNIFORMMATRIX4FV)(GLint, GLsizei, unsigned char, const GLfloat*);
typedef void (LCGAPIENTRY *PFNGLUNIFORM3F)(GLint, GLfloat, GLfloat, GLfloat);
typedef void (LCGAPIENTRY *PFNGLUNIFORM1F)(GLint, GLfloat);
typedef void (LCGAPIENTRY *PFNGLBLENDFUNC)(GLenum, GLenum);
typedef void (LCGAPIENTRY *PFNGLDRAWARRAYS)(GLenum, GLint, GLsizei);

static PFNGLVIEWPORT glViewport = nullptr;
static PFNGLCLEARCOLOR glClearColor = nullptr;
static PFNGLCLEAR glClear = nullptr;
static PFNGLENABLE glEnable = nullptr;
static PFNGLDISABLE glDisable = nullptr;
static PFNGLDEPTHFUNC glDepthFunc = nullptr;
static PFNGLGENVERTEXARRAYS glGenVertexArrays = nullptr;
static PFNGLBINDVERTEXARRAY glBindVertexArray = nullptr;
static PFNGLGENBUFFERS glGenBuffers = nullptr;
static PFNGLBINDBUFFER glBindBuffer = nullptr;
static PFNGLBUFFERDATA glBufferData = nullptr;
static PFNGLVERTEXATTRIBPOINTER glVertexAttribPointer = nullptr;
static PFNGLENABLEVERTEXATTRIBARRAY glEnableVertexAttribArray = nullptr;
static PFNGLCREATESHADER glCreateShader = nullptr;
static PFNGLSHADERSOURCE glShaderSource = nullptr;
static PFNGLCOMPILESHADER glCompileShader = nullptr;
static PFNGLGETSHADERIV glGetShaderiv = nullptr;
static PFNGLGETSHADERINFOLOG glGetShaderInfoLog = nullptr;
static PFNGLDELETESHADER glDeleteShader = nullptr;
static PFNGLCREATEPROGRAM glCreateProgram = nullptr;
static PFNGLATTACHSHADER glAttachShader = nullptr;
static PFNGLLINKPROGRAM glLinkProgram = nullptr;
static PFNGLGETPROGRAMIV glGetProgramiv = nullptr;
static PFNGLGETPROGRAMINFOLOG glGetProgramInfoLog = nullptr;
static PFNGLUSEPROGRAM glUseProgram = nullptr;
static PFNGLGETUNIFORMLOCATION glGetUniformLocation = nullptr;
static PFNGLUNIFORMMATRIX4FV glUniformMatrix4fv = nullptr;
static PFNGLUNIFORM3F glUniform3f = nullptr;
static PFNGLUNIFORM1F glUniform1f = nullptr;
static PFNGLBLENDFUNC glBlendFunc = nullptr;
static PFNGLDRAWARRAYS glDrawArrays = nullptr;

static bool loadGL()
{
#define LOAD_GL(name)                                                         \
    do {                                                                      \
        name = reinterpret_cast<decltype(name)>(glfwGetProcAddress(#name));    \
        if (!name) {                                                          \
            std::fprintf(stderr, "missing OpenGL function: %s\n", #name);     \
            return false;                                                     \
        }                                                                     \
    } while (0)

    LOAD_GL(glViewport);
    LOAD_GL(glClearColor);
    LOAD_GL(glClear);
    LOAD_GL(glEnable);
    LOAD_GL(glDisable);
    LOAD_GL(glDepthFunc);
    LOAD_GL(glGenVertexArrays);
    LOAD_GL(glBindVertexArray);
    LOAD_GL(glGenBuffers);
    LOAD_GL(glBindBuffer);
    LOAD_GL(glBufferData);
    LOAD_GL(glVertexAttribPointer);
    LOAD_GL(glEnableVertexAttribArray);
    LOAD_GL(glCreateShader);
    LOAD_GL(glShaderSource);
    LOAD_GL(glCompileShader);
    LOAD_GL(glGetShaderiv);
    LOAD_GL(glGetShaderInfoLog);
    LOAD_GL(glDeleteShader);
    LOAD_GL(glCreateProgram);
    LOAD_GL(glAttachShader);
    LOAD_GL(glLinkProgram);
    LOAD_GL(glGetProgramiv);
    LOAD_GL(glGetProgramInfoLog);
    LOAD_GL(glUseProgram);
    LOAD_GL(glGetUniformLocation);
    LOAD_GL(glUniformMatrix4fv);
    LOAD_GL(glUniform3f);
    LOAD_GL(glUniform1f);
    LOAD_GL(glBlendFunc);
    LOAD_GL(glDrawArrays);
#undef LOAD_GL
    return true;
}

// ---------------------------------------------------------------------------
// Small vector and matrix helpers
// ---------------------------------------------------------------------------

static lc_v3f v3(float x, float y, float z) { return lc_v3f{x, y, z}; }
static lc_v3f operator+(lc_v3f a, lc_v3f b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static lc_v3f operator-(lc_v3f a, lc_v3f b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static lc_v3f operator*(lc_v3f v, float s) { return v3(v.x * s, v.y * s, v.z * s); }
static float dot(lc_v3f a, lc_v3f b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static float length(lc_v3f v) { return std::sqrt(dot(v, v)); }
static lc_v3f normalize(lc_v3f v)
{
    float l = length(v);
    return l > 1e-6f ? v3(v.x / l, v.y / l, v.z / l) : v3(0.f, 0.f, 0.f);
}

// lc_m44f stores columns in x,y,z,w; that is already the layout OpenGL wants.
static void toFloat16(const lc_m44f& m, float out[16])
{
    out[ 0] = m.x.x; out[ 1] = m.x.y; out[ 2] = m.x.z; out[ 3] = m.x.w;
    out[ 4] = m.y.x; out[ 5] = m.y.y; out[ 6] = m.y.z; out[ 7] = m.y.w;
    out[ 8] = m.z.x; out[ 9] = m.z.y; out[10] = m.z.z; out[11] = m.z.w;
    out[12] = m.w.x; out[13] = m.w.y; out[14] = m.w.z; out[15] = m.w.w;
}

struct Mat4 { float m[16]; };

static Mat4 identity()
{
    Mat4 r{};
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.f;
    return r;
}

static Mat4 translation(lc_v3f t)
{
    Mat4 r = identity();
    r.m[12] = t.x;
    r.m[13] = t.y;
    r.m[14] = t.z;
    return r;
}

// A camera-facing basis for the click pulse. The view matrix's rotation rows
// are the camera's right, up and forward axes in world space, so a circle in
// local XY lands on the screen plane.
static Mat4 billboard(const lc_m44f& view, lc_v3f position, float scale)
{
    const lc_v3f right = v3(view.x.x, view.y.x, view.z.x);
    const lc_v3f up = v3(view.x.y, view.y.y, view.z.y);
    const lc_v3f forward = v3(view.x.z, view.y.z, view.z.z);

    Mat4 r{};
    r.m[0] = right.x * scale;   r.m[1] = right.y * scale;   r.m[2] = right.z * scale;
    r.m[4] = up.x * scale;      r.m[5] = up.y * scale;      r.m[6] = up.z * scale;
    r.m[8] = forward.x * scale; r.m[9] = forward.y * scale; r.m[10] = forward.z * scale;
    r.m[12] = position.x;       r.m[13] = position.y;       r.m[14] = position.z;
    r.m[15] = 1.f;
    return r;
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

struct Vertex {
    float pos[3];
    float normal[3];
    float color[3];
};

static Vertex makeVertex(lc_v3f p, lc_v3f n, lc_v3f c)
{
    Vertex v;
    v.pos[0] = p.x; v.pos[1] = p.y; v.pos[2] = p.z;
    v.normal[0] = n.x; v.normal[1] = n.y; v.normal[2] = n.z;
    v.color[0] = c.x; v.color[1] = c.y; v.color[2] = c.z;
    return v;
}

static void addQuad(std::vector<Vertex>& out, lc_v3f a, lc_v3f b, lc_v3f c, lc_v3f d,
                    lc_v3f n, lc_v3f color)
{
    out.push_back(makeVertex(a, n, color));
    out.push_back(makeVertex(b, n, color));
    out.push_back(makeVertex(c, n, color));
    out.push_back(makeVertex(a, n, color));
    out.push_back(makeVertex(c, n, color));
    out.push_back(makeVertex(d, n, color));
}

static std::vector<Vertex> makeCube()
{
    const lc_v3f color = v3(0.82f, 0.84f, 0.90f);
    std::vector<Vertex> v;

    addQuad(v, v3(-1, -1,  1), v3( 1, -1,  1), v3( 1,  1,  1), v3(-1,  1,  1), v3( 0,  0,  1), color);
    addQuad(v, v3( 1, -1, -1), v3(-1, -1, -1), v3(-1,  1, -1), v3( 1,  1, -1), v3( 0,  0, -1), color);
    addQuad(v, v3( 1, -1,  1), v3( 1, -1, -1), v3( 1,  1, -1), v3( 1,  1,  1), v3( 1,  0,  0), color);
    addQuad(v, v3(-1, -1, -1), v3(-1, -1,  1), v3(-1,  1,  1), v3(-1,  1, -1), v3(-1,  0,  0), color);
    addQuad(v, v3(-1,  1,  1), v3( 1,  1,  1), v3( 1,  1, -1), v3(-1,  1, -1), v3( 0,  1,  0), color);
    addQuad(v, v3(-1, -1, -1), v3( 1, -1, -1), v3( 1, -1,  1), v3(-1, -1,  1), v3( 0, -1,  0), color);
    return v;
}

static std::vector<Vertex> makeGrid(int halfExtent)
{
    const lc_v3f color = v3(0.30f, 0.34f, 0.38f);
    const lc_v3f up = v3(0.f, 1.f, 0.f);
    std::vector<Vertex> v;

    for (int i = -halfExtent; i <= halfExtent; ++i) {
        v.push_back(makeVertex(v3((float)i, 0.f, (float)-halfExtent), up, color));
        v.push_back(makeVertex(v3((float)i, 0.f, (float) halfExtent), up, color));
        v.push_back(makeVertex(v3((float)-halfExtent, 0.f, (float)i), up, color));
        v.push_back(makeVertex(v3((float) halfExtent, 0.f, (float)i), up, color));
    }
    return v;
}

// Three unit-length axes in red, green and blue: the anchor marker left by a
// click that did not land on a cube.
static std::vector<Vertex> makeGnomon()
{
    const lc_v3f n = v3(0.f, 1.f, 0.f);
    const lc_v3f origin = v3(0.f, 0.f, 0.f);
    const float length = 0.65f;
    std::vector<Vertex> v;

    v.push_back(makeVertex(origin, n, v3(0.95f, 0.25f, 0.20f)));
    v.push_back(makeVertex(v3(length, 0.f, 0.f), n, v3(0.95f, 0.25f, 0.20f)));
    v.push_back(makeVertex(origin, n, v3(0.25f, 0.85f, 0.30f)));
    v.push_back(makeVertex(v3(0.f, length, 0.f), n, v3(0.25f, 0.85f, 0.30f)));
    v.push_back(makeVertex(origin, n, v3(0.25f, 0.45f, 0.95f)));
    v.push_back(makeVertex(v3(0.f, 0.f, length), n, v3(0.25f, 0.45f, 0.95f)));
    return v;
}

// A line-loop circle in local XY, billboarded by the renderer for the click
// pulse.
static std::vector<Vertex> makeCircle(int segments)
{
    const lc_v3f n = v3(0.f, 0.f, 1.f);
    const lc_v3f color = v3(1.f, 0.80f, 0.35f);
    const float tau = 6.28318530717958647692f;
    std::vector<Vertex> v;

    for (int i = 0; i < segments; ++i) {
        const float a = tau * (float)i / (float)segments;
        const float b = tau * (float)(i + 1) / (float)segments;
        v.push_back(makeVertex(v3(std::cos(a), std::sin(a), 0.f), n, color));
        v.push_back(makeVertex(v3(std::cos(b), std::sin(b), 0.f), n, color));
    }
    return v;
}

// ---------------------------------------------------------------------------
// GL objects
// ---------------------------------------------------------------------------

static GLuint makeBuffer(GLuint& vao, const std::vector<Vertex>& vertices)
{
    GLuint vbo = 0;
    glGenVertexArrays(1, &vao);
    glBindVertexArray(vao);
    glGenBuffers(1, &vbo);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER,
                 (GLsizeiptr)(vertices.size() * sizeof(Vertex)),
                 vertices.data(), GL_STATIC_DRAW);

    const GLsizei stride = (GLsizei)sizeof(Vertex);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride,
                          (const void*)offsetof(Vertex, pos));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride,
                          (const void*)offsetof(Vertex, normal));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, stride,
                          (const void*)offsetof(Vertex, color));
    return vbo;
}

static GLuint compileShader(GLenum type, const char* source)
{
    GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);

    GLint ok = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[2048];
        GLsizei written = 0;
        glGetShaderInfoLog(shader, (GLsizei)sizeof(log), &written, log);
        std::fprintf(stderr, "shader compile failed:\n%s\n", log);
        glDeleteShader(shader);
        return 0;
    }
    return shader;
}

static GLuint makeProgram()
{
    static const char* vsSource =
        "#version 330 core\n"
        "layout(location = 0) in vec3 aPos;\n"
        "layout(location = 1) in vec3 aNormal;\n"
        "layout(location = 2) in vec3 aColor;\n"
        "uniform mat4 uView;\n"
        "uniform mat4 uProj;\n"
        "uniform mat4 uModel;\n"
        "out vec3 vNormal;\n"
        "out vec3 vColor;\n"
        "void main() {\n"
        "    vec4 world = uModel * vec4(aPos, 1.0);\n"
        "    gl_Position = uProj * uView * world;\n"
        "    vNormal = mat3(uModel) * aNormal;\n"
        "    vColor = aColor;\n"
        "}\n";

    static const char* fsSource =
        "#version 330 core\n"
        "in vec3 vNormal;\n"
        "in vec3 vColor;\n"
        "uniform vec3 uLightDir;\n"
        "uniform vec3 uTint;\n"
        "uniform float uUnlit;\n"
        "uniform float uAlpha;\n"
        "out vec4 fragColor;\n"
        "void main() {\n"
        "    float lambert = max(dot(normalize(vNormal), normalize(uLightDir)), 0.0);\n"
        "    float shade = mix(0.25 + 0.75 * lambert, 1.0, uUnlit);\n"
        "    fragColor = vec4(vColor * uTint * shade, uAlpha);\n"
        "}\n";

    GLuint vs = compileShader(GL_VERTEX_SHADER, vsSource);
    GLuint fs = compileShader(GL_FRAGMENT_SHADER, fsSource);
    if (!vs || !fs) return 0;

    GLuint program = glCreateProgram();
    glAttachShader(program, vs);
    glAttachShader(program, fs);
    glLinkProgram(program);
    glDeleteShader(vs);
    glDeleteShader(fs);

    GLint ok = 0;
    glGetProgramiv(program, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[2048];
        GLsizei written = 0;
        glGetProgramInfoLog(program, (GLsizei)sizeof(log), &written, log);
        std::fprintf(stderr, "program link failed:\n%s\n", log);
        return 0;
    }
    return program;
}

// ---------------------------------------------------------------------------
// The camera scene
// ---------------------------------------------------------------------------

static const lc_v3f kCubeCenters[3] = {
    { -3.f, 1.f, 0.f },
    {  0.f, 1.f, 0.f },
    {  3.f, 1.f, 0.f }
};
static const float kCubeHalf = 1.0f;
static const float kMinOrbitDistance = 2.5f;
static const float kRetargetPanSeconds = 0.5f;
static const float kPulseSeconds = 0.65f;

// The demo's opening tour: a high distant long shot, an oblique closer shot,
// then the pose the camera would otherwise start at.
static const lc_v3f kHomeEye = { 8.f, 6.f, 12.f };
static const lc_v3f kLongShotEye = { 24.f, 28.f, 36.f };
static const lc_v3f kObliqueEye = { -11.f, 5.f, 15.f };

struct Pick {
    int index = -1;
    float t = 0.f;
    lc_v3f point = { 0.f, 0.f, 0.f };
};

struct App {
    lc_camera cam;
    lc::InteractionController controller;
    lc::DefaultHitTester hitTester;
    std::unique_ptr<lc::Gesture> gesture;

    lc_v3f orbitTarget = { 0.f, 1.f, 0.f };
    int selectedCube = 1;
    bool wasDown = false;
    double scrollY = 0.0;

    // Retarget pan: the eye stays put while the library transition slerps the
    // mount orientation to the new look-at over kRetargetPanSeconds.
    lc::TransitionController transition;
    lc::TourController tour;
    bool tourWasDown = false;
    bool tourShowsCubes = false;

    // Click feedback. A press starts a pan and a pulse; an actual drag cancels
    // the pan and begins the orbit gesture. A click that lands off a cube also
    // leaves the gnomon at the effective anchor.
    bool pendingOrbit = false;
    lc_v2f pressPixel = { 0.f, 0.f };
    bool pulseActive = false;
    double pulseStart = 0.0;
    lc_v3f pulsePoint = { 0.f, 0.f, 0.f };
    bool showGnomon = false;
    lc_v3f gnomonPoint = { 0.f, 0.f, 0.f };

    GLuint program = 0;
    GLuint cubeVAO = 0;
    GLuint gridVAO = 0;
    GLuint gnomonVAO = 0;
    GLuint pulseVAO = 0;
    int gridVertexCount = 0;
    int gnomonVertexCount = 0;
    int pulseVertexCount = 0;
    GLint uView = -1;
    GLint uProj = -1;
    GLint uModel = -1;
    GLint uTint = -1;
    GLint uLightDir = -1;
    GLint uUnlit = -1;
    GLint uAlpha = -1;
};

static void setCamera(App& app)
{
    lc_camera_set_defaults(&app.cam);
    app.cam.optics.focal_length.mm = 35.f;
    app.cam.optics.znear = 0.1f;
    app.cam.optics.zfar = 100.f;
    app.cam.optics.focus_distance.m = 15.f;

    lc_mount_look_at(&app.cam.mount, kHomeEye, app.orbitTarget, lc_v3f{0.f, 1.f, 0.f});
}

// Ray / axis-aligned box pick, so the pulse sits on the cube's surface rather
// than on a bounding sphere around it. The cubes are 2 units across and
// axis-aligned, which is all this scene needs.
static Pick pickCube(const lc_camera& cam, lc_v2f pixel, lc_v2f viewport)
{
    lc_ray ray = lc_camera_get_ray_from_pixel(&cam, pixel, lc_v2f{0.f, 0.f}, viewport);
    ray.dir = normalize(ray.dir);

    Pick best;
    float bestT = 1e30f;
    const float o[3] = { ray.pos.x, ray.pos.y, ray.pos.z };
    const float d[3] = { ray.dir.x, ray.dir.y, ray.dir.z };

    for (int i = 0; i < 3; ++i) {
        const float mn[3] = {
            kCubeCenters[i].x - kCubeHalf,
            kCubeCenters[i].y - kCubeHalf,
            kCubeCenters[i].z - kCubeHalf
        };
        const float mx[3] = {
            kCubeCenters[i].x + kCubeHalf,
            kCubeCenters[i].y + kCubeHalf,
            kCubeCenters[i].z + kCubeHalf
        };

        float tmin = 0.f;
        float tmax = 1e30f;
        bool hit = true;
        for (int axis = 0; axis < 3; ++axis) {
            if (std::fabs(d[axis]) < 1e-6f) {
                if (o[axis] < mn[axis] || o[axis] > mx[axis]) {
                    hit = false;
                    break;
                }
                continue;
            }
            float t1 = (mn[axis] - o[axis]) / d[axis];
            float t2 = (mx[axis] - o[axis]) / d[axis];
            if (t1 > t2) std::swap(t1, t2);
            tmin = std::max(tmin, t1);
            tmax = std::min(tmax, t2);
            if (tmin > tmax) {
                hit = false;
                break;
            }
        }

        if (hit && tmin > 0.f && tmin < bestT) {
            bestT = tmin;
            best.index = i;
            best.t = tmin;
        }
    }

    if (best.index >= 0) {
        best.point = ray.pos + ray.dir * best.t;
    }
    return best;
}

static void finishPan(App& app)
{
    app.transition.finish(app.cam);
}

static void startPan(App& app, lc_v3f target)
{
    app.orbitTarget = target;
    app.controller.setOrbitCenterConstraint(target);
    const lc::Pose pose = lc::poseLookingAt(
        app.cam.mount.transform.position, target, lc_v3f{0.f, 1.f, 0.f});
    app.transition.begin(app.cam, pose, kRetargetPanSeconds, lc::Ease::InOut);
}

static void updatePan(App& app, float dt)
{
    app.transition.update(app.cam, dt);
}

static void startPulse(App& app, lc_v3f point)
{
    app.pulsePoint = point;
    app.pulseStart = glfwGetTime();
    app.pulseActive = true;
}

static std::vector<lc::Keyframe> makeIntroKeyframes()
{
    const lc_v3f subject = kCubeCenters[1];
    const lc_v3f up = { 0.f, 1.f, 0.f };

    auto key = [&](lc_v3f eye, float seconds, float hold) {
        lc::Keyframe keyframe;
        keyframe.pose = lc::poseLookingAt(eye, subject, up);
        keyframe.seconds = seconds;
        keyframe.ease = lc::Ease::InOut;
        keyframe.holdSeconds = hold;
        return keyframe;
    };

    return {
        key(kLongShotEye, 0.0f, 1.2f),   // snap to the long shot, then hold
        key(kObliqueEye, 2.4f, 0.6f),    // move in to the oblique shot, hold
        key(kHomeEye, 1.8f, 0.0f)        // settle on the pose the demo starts at
    };
}

static void startIntroTour(App& app)
{
    app.tourShowsCubes = false;
    app.orbitTarget = kCubeCenters[1];
    app.controller.setOrbitCenterConstraint(app.orbitTarget);
    app.selectedCube = 1;
    app.showGnomon = false;
    app.pulseActive = false;
    app.tour.setKeyframes(makeIntroKeyframes());
    app.tour.start(app.cam);
}

static std::vector<lc::Keyframe> makeTourKeyframes()
{
    std::vector<lc::Keyframe> frames;
    for (int i = 0; i < 3; ++i) {
        lc::Keyframe keyframe;
        keyframe.pose = lc::poseLookingAt(
            lc_v3f{ kCubeCenters[i].x + 5.f, 4.f, 10.f },
            kCubeCenters[i], lc_v3f{0.f, 1.f, 0.f});
        keyframe.seconds = 1.2f;
        keyframe.ease = lc::Ease::InOut;
        keyframe.holdSeconds = 0.35f;
        frames.push_back(keyframe);
    }
    return frames;
}

static void beginOrbit(App& app, lc_v2f pixel, lc_v2f viewport)
{
    app.gesture = app.controller.beginGesture(app.cam, lc::InteractionMode::Orbit);
    app.gesture->begin(app.cam, pixel, viewport);
}

static void zoom(App& app, double notches, lc_v2f viewport, float pixelScaleY)
{
    if (notches == 0.0) return;
    notches = std::max(-5.0, std::min(5.0, notches));

    const lc_v3f beforePos = app.cam.mount.transform.position;
    const lc_quatf beforeOri = app.cam.mount.transform.orientation;

    // The controller's Dolly mode takes screen-space deltas, so a scroll notch
    // is presented as a vertical pointer move of 60 points, converted to the
    // framebuffer's pixels. At an 800 px viewport and dollySpeed 8.0 that is
    // about 0.6 world units per notch. The offset is negative for a scroll up
    // because the dolly moves along the mount's +Z, which points away from the
    // subject; this is the sign that makes scroll-up zoom in rather than out.
    const lc_v2f centre = { viewport.x * 0.5f, viewport.y * 0.5f };
    auto gesture = app.controller.beginGesture(app.cam, lc::InteractionMode::Dolly);
    gesture->begin(app.cam, centre, viewport);
    gesture->update(app.cam, lc_v2f{ centre.x,
        centre.y - (float)(60.0 * pixelScaleY * notches) });
    gesture->end(app.cam);

    // The interaction controller leaves near-plane clamping to the host. Keep
    // the eye outside the subject rather than letting a scroll pass through it.
    const float distance = length(app.cam.mount.transform.position - app.orbitTarget);
    if (distance < kMinOrbitDistance) {
        app.cam.mount.transform.position = beforePos;
        app.cam.mount.transform.orientation = beforeOri;
    }
}

static void render(App& app, int width, int height)
{
    const float aspect = height > 0 ? (float)width / (float)height : 1.f;
    lc_m44f projection = lc_camera_perspective(&app.cam, aspect);
    lc_m44f view = lc_mount_gl_view_transform(&app.cam.mount);

    float pf[16], vf[16];
    toFloat16(projection, pf);
    toFloat16(view, vf);

    glViewport(0, 0, width, height);
    glClearColor(0.07f, 0.08f, 0.10f, 1.f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDisable(GL_CULL_FACE);

    glUseProgram(app.program);
    glUniformMatrix4fv(app.uProj, 1, GL_FALSE, pf);
    glUniformMatrix4fv(app.uView, 1, GL_FALSE, vf);
    glUniform3f(app.uLightDir, 0.4f, 0.8f, 0.5f);
    glUniform1f(app.uUnlit, 0.f);
    glUniform1f(app.uAlpha, 1.f);

    Mat4 model = identity();
    glUniformMatrix4fv(app.uModel, 1, GL_FALSE, model.m);
    glUniform3f(app.uTint, 1.f, 1.f, 1.f);
    glBindVertexArray(app.gridVAO);
    glDrawArrays(GL_LINES, 0, app.gridVertexCount);

    glBindVertexArray(app.cubeVAO);
    for (int i = 0; i < 3; ++i) {
        model = translation(kCubeCenters[i]);
        glUniformMatrix4fv(app.uModel, 1, GL_FALSE, model.m);
        if (i == app.selectedCube)
            glUniform3f(app.uTint, 1.f, 0.70f, 0.30f);
        else
            glUniform3f(app.uTint, 1.f, 1.f, 1.f);
        glDrawArrays(GL_TRIANGLES, 0, 36);
    }

    // The anchor gnomon is a world-space marker, so it keeps depth testing.
    if (app.showGnomon) {
        model = translation(app.gnomonPoint);
        glUniformMatrix4fv(app.uModel, 1, GL_FALSE, model.m);
        glUniform3f(app.uTint, 1.f, 1.f, 1.f);
        glUniform1f(app.uUnlit, 1.f);
        glBindVertexArray(app.gnomonVAO);
        glDrawArrays(GL_LINES, 0, app.gnomonVertexCount);
        glUniform1f(app.uUnlit, 0.f);
    }

    // The click pulse is a billboard ring that expands and fades over the
    // world-space hit point. It is drawn last, without depth testing, so the
    // marker is legible even when the hit point is on a cube's surface.
    if (app.pulseActive) {
        const double age = glfwGetTime() - app.pulseStart;
        const float t = (float)(age / kPulseSeconds);
        if (t >= 1.f) {
            app.pulseActive = false;
        } else {
            const float scale = 0.16f + 1.15f * t;
            const float alpha = 1.f - t;
            model = billboard(view, app.pulsePoint, scale);
            glUniformMatrix4fv(app.uModel, 1, GL_FALSE, model.m);
            glUniform3f(app.uTint, 1.f, 1.f, 1.f);
            glUniform1f(app.uUnlit, 1.f);
            glUniform1f(app.uAlpha, alpha);

            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDisable(GL_DEPTH_TEST);
            glBindVertexArray(app.pulseVAO);
            glDrawArrays(GL_LINES, 0, app.pulseVertexCount);
            glEnable(GL_DEPTH_TEST);
            glDisable(GL_BLEND);

            glUniform1f(app.uAlpha, 1.f);
            glUniform1f(app.uUnlit, 0.f);
        }
    }
}

static void scrollCallback(GLFWwindow* window, double /*xoffset*/, double yoffset)
{
    App* app = static_cast<App*>(glfwGetWindowUserPointer(window));
    if (app) app->scrollY += yoffset;
}

int main()
{
    if (!glfwInit()) {
        std::fprintf(stderr, "glfwInit failed\n");
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#endif

    GLFWwindow* window = glfwCreateWindow(1280, 800, "LabCamera orbit sample", nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "glfwCreateWindow failed\n");
        glfwTerminate();
        return 1;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    if (!loadGL()) {
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    App app;
    setCamera(app);

    app.controller.setWorldUpConstraint(lc_v3f{0.f, 1.f, 0.f});
    app.controller.setOrbitCenterConstraint(app.orbitTarget);
    // Subject scale is documented at the top of this file.
    app.controller.setSpeeds(2.0f, 1.0f, 10.0f, 8.0f);

    // Open on the scripted long-shot / oblique / home tour. A pointer or
    // scroll cancels it; T runs the three-cube tour.
    startIntroTour(app);

    app.program = makeProgram();
    if (!app.program) {
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }
    app.uView = glGetUniformLocation(app.program, "uView");
    app.uProj = glGetUniformLocation(app.program, "uProj");
    app.uModel = glGetUniformLocation(app.program, "uModel");
    app.uTint = glGetUniformLocation(app.program, "uTint");
    app.uLightDir = glGetUniformLocation(app.program, "uLightDir");
    app.uUnlit = glGetUniformLocation(app.program, "uUnlit");
    app.uAlpha = glGetUniformLocation(app.program, "uAlpha");

    std::vector<Vertex> cube = makeCube();
    std::vector<Vertex> grid = makeGrid(10);
    std::vector<Vertex> gnomon = makeGnomon();
    std::vector<Vertex> pulse = makeCircle(48);
    makeBuffer(app.cubeVAO, cube);
    makeBuffer(app.gridVAO, grid);
    makeBuffer(app.gnomonVAO, gnomon);
    makeBuffer(app.pulseVAO, pulse);
    app.gridVertexCount = (int)grid.size();
    app.gnomonVertexCount = (int)gnomon.size();
    app.pulseVertexCount = (int)pulse.size();

    glfwSetWindowUserPointer(window, &app);
    glfwSetScrollCallback(window, scrollCallback);

    double lastTime = glfwGetTime();
    while (!glfwWindowShouldClose(window)) {
        const double now = glfwGetTime();
        const float dt = std::min((float)(now - lastTime), 0.1f);
        lastTime = now;

        glfwPollEvents();

        const bool tourKey = glfwGetKey(window, GLFW_KEY_T) == GLFW_PRESS;
        if (tourKey && !app.tourWasDown) {
            finishPan(app);
            app.showGnomon = false;
            app.pulseActive = false;
            app.tourShowsCubes = true;
            app.orbitTarget = kCubeCenters[1];
            app.controller.setOrbitCenterConstraint(app.orbitTarget);
            app.tour.setKeyframes(makeTourKeyframes());
            app.tour.start(app.cam);
        }
        app.tourWasDown = tourKey;

        if (app.tour.active()) {
            app.tour.update(app.cam, dt);
            if (app.tourShowsCubes) {
                const std::size_t index = app.tour.currentIndex();
                if (index < 3) {
                    app.selectedCube = (int)index;
                }
            }
        } else {
            updatePan(app, dt);
        }

        int fbw = 0, fbh = 0;
        glfwGetFramebufferSize(window, &fbw, &fbh);
        if (fbw <= 0 || fbh <= 0) {
            glfwWaitEvents();
            continue;
        }

        int ww = 0, wh = 0;
        glfwGetWindowSize(window, &ww, &wh);
        const float pixelScaleX = ww > 0 ? (float)fbw / (float)ww : 1.f;
        const float pixelScaleY = wh > 0 ? (float)fbh / (float)wh : 1.f;

        const lc_v2f viewport = { (float)fbw, (float)fbh };
        app.controller.setViewport(viewport);

        double mx = 0.0, my = 0.0;
        glfwGetCursorPos(window, &mx, &my);

        // GLFW reports the cursor in window coordinates (points on a Retina
        // display); the viewport above is in framebuffer pixels. Scale the
        // cursor into the same units, or the hit ray is off by the display
        // scale and a click retargets up-left of the real pointer.
        const lc_v2f pixel = { (float)mx * pixelScaleX, (float)my * pixelScaleY };

        const bool down = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
        if (down && !app.wasDown) {
            if (app.tour.active()) {
                app.tour.cancel(app.cam);
            }
            app.pressPixel = pixel;
            app.pendingOrbit = true;

            const Pick pick = pickCube(app.cam, pixel, viewport);
            if (pick.index >= 0) {
                app.selectedCube = pick.index;
                app.showGnomon = false;
                startPulse(app, pick.point);
                startPan(app, kCubeCenters[pick.index]);
            } else {
                const lc::HitResult hit = app.hitTester.test(&app.cam, pixel, viewport);
                if (hit.hit) {
                    app.showGnomon = true;
                    // Lift the marker a hair off a ground-plane hit so its X/Z
                    // axes do not z-fight with the grid.
                    app.gnomonPoint = hit.point + v3(0.f, 0.01f, 0.f);
                    startPulse(app, hit.point);
                    startPan(app, hit.point);
                } else {
                    app.pendingOrbit = false;
                }
            }
        } else if (down && app.wasDown) {
            if (app.pendingOrbit) {
                const float dx = pixel.x - app.pressPixel.x;
                const float dy = pixel.y - app.pressPixel.y;
                if (dx * dx + dy * dy > 4.f) {
                    // The click became a drag: land the pan immediately and
                    // orbit from the final orientation, not from a half-turn.
                    finishPan(app);
                    app.pendingOrbit = false;
                    beginOrbit(app, app.pressPixel, viewport);
                    app.gesture->update(app.cam, pixel);
                }
            } else if (app.gesture) {
                app.gesture->update(app.cam, pixel);
            }
        } else if (!down && app.wasDown) {
            if (app.pendingOrbit) {
                // A click, not a drag: the retarget pan continues on its own.
                app.pendingOrbit = false;
            } else if (app.gesture) {
                app.gesture->end(app.cam);
                app.gesture.reset();
            }
        }
        app.wasDown = down;

        if (app.scrollY != 0.0) {
            if (app.tour.active()) {
                app.tour.cancel(app.cam);
            }
            finishPan(app);
            zoom(app, app.scrollY, viewport, pixelScaleY);
            app.scrollY = 0.0;
        }

        render(app, fbw, fbh);
        glfwSwapBuffers(window);
    }

    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
