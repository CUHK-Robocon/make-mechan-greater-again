#include "ui/Viewport3D.hpp"

#include <GL/glew.h>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

namespace bto {

namespace {

const char* kSolidVert = R"GLSL(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
uniform mat4 uMVP;
uniform mat4 uModel;
out vec3 vNormal;
out vec3 vWorldPos;
void main() {
    vWorldPos = vec3(uModel * vec4(aPos, 1.0));
    vNormal = normalize(mat3(uModel) * aNormal);
    gl_Position = uMVP * vec4(aPos, 1.0);
}
)GLSL";

const char* kSolidFrag = R"GLSL(
#version 330 core
in vec3 vNormal;
in vec3 vWorldPos;
uniform vec4 uColor;
uniform vec3 uCamPos;
out vec4 FragColor;
void main() {
    vec3 N = normalize(vNormal);
    vec3 V = normalize(uCamPos - vWorldPos);
    if (dot(N, V) < 0.0) N = -N; // two-sided CAD shading

    vec3 L1 = normalize(vec3(0.55, 0.75, 0.65));
    vec3 L2 = normalize(vec3(-0.65, -0.35, 0.55));

    float diff1 = max(dot(N, L1), 0.0);
    float diff2 = max(dot(N, L2), 0.0) * 0.35;
    vec3 H = normalize(L1 + V);
    float spec = pow(max(dot(N, H), 0.0), 36.0) * 0.22;

    float hemi = 0.24 + 0.14 * (0.5 * N.z + 0.5);
    vec3 col = uColor.rgb * (hemi + 0.68 * diff1 + diff2) + vec3(spec);
    FragColor = vec4(col, uColor.a);
}
)GLSL";

const char* kLineVert = R"GLSL(
#version 330 core
layout (location = 0) in vec3 aPos;
uniform mat4 uMVP;
void main() {
    gl_Position = uMVP * vec4(aPos, 1.0);
}
)GLSL";

const char* kLineFrag = R"GLSL(
#version 330 core
uniform vec4 uColor;
out vec4 FragColor;
void main() {
    FragColor = uColor;
}
)GLSL";

unsigned int compileShader(unsigned int type, const char* src) {
    unsigned int s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    int ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        glDeleteShader(s);
        return 0;
    }
    return s;
}

unsigned int linkProgram(const char* vs, const char* fs) {
    unsigned int v = compileShader(GL_VERTEX_SHADER, vs);
    unsigned int f = compileShader(GL_FRAGMENT_SHADER, fs);
    if (!v || !f) {
        if (v) glDeleteShader(v);
        if (f) glDeleteShader(f);
        return 0;
    }
    unsigned int p = glCreateProgram();
    glAttachShader(p, v);
    glAttachShader(p, f);
    glLinkProgram(p);
    glDeleteShader(v);
    glDeleteShader(f);
    int ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        glDeleteProgram(p);
        return 0;
    }
    return p;
}

bool rayIntersectsAabb(const glm::vec3& orig, const glm::vec3& invDir,
                       const glm::vec3& bmin, const glm::vec3& bmax, float& tNearOut) {
    glm::vec3 t0 = (bmin - orig) * invDir;
    glm::vec3 t1 = (bmax - orig) * invDir;
    glm::vec3 tmin = glm::min(t0, t1);
    glm::vec3 tmax = glm::max(t0, t1);
    float tNear = std::max({tmin.x, tmin.y, tmin.z});
    float tFar  = std::min({tmax.x, tmax.y, tmax.z});
    if (tFar < 0.0f || tNear > tFar) return false;
    tNearOut = tNear;
    return true;
}

bool rayIntersectsTriangle(const glm::vec3& orig, const glm::vec3& dir,
                           const glm::vec3& v0, const glm::vec3& v1, const glm::vec3& v2,
                           float& tOut) {
    constexpr float kEps = 1e-6f;
    glm::vec3 e1 = v1 - v0;
    glm::vec3 e2 = v2 - v0;
    glm::vec3 pvec = glm::cross(dir, e2);
    float det = glm::dot(e1, pvec);
    if (std::abs(det) < kEps) return false;
    float invDet = 1.0f / det;
    glm::vec3 tvec = orig - v0;
    float u = glm::dot(tvec, pvec) * invDet;
    if (u < 0.0f || u > 1.0f) return false;
    glm::vec3 qvec = glm::cross(tvec, e1);
    float v = glm::dot(dir, qvec) * invDet;
    if (v < 0.0f || u + v > 1.0f) return false;
    float t = glm::dot(e2, qvec) * invDet;
    if (t > kEps) {
        tOut = t;
        return true;
    }
    return false;
}

} // namespace

Viewport3D::~Viewport3D() {
    shutdown();
}

bool Viewport3D::init() {
    solidProg_ = linkProgram(kSolidVert, kSolidFrag);
    lineProg_ = linkProgram(kLineVert, kLineFrag);
    return solidProg_ != 0 && lineProg_ != 0;
}

void Viewport3D::shutdown() {
    clearThumbnails();
    clearMeshes();
    if (thumbDepthRbo_) { glDeleteRenderbuffers(1, &thumbDepthRbo_); thumbDepthRbo_ = 0; }
    if (thumbFbo_)      { glDeleteFramebuffers(1, &thumbFbo_); thumbFbo_ = 0; }
    thumbRboW_ = 0;
    thumbRboH_ = 0;
    if (colorTex_) { glDeleteTextures(1, &colorTex_); colorTex_ = 0; }
    if (depthRbo_) { glDeleteRenderbuffers(1, &depthRbo_); depthRbo_ = 0; }
    if (fbo_)      { glDeleteFramebuffers(1, &fbo_); fbo_ = 0; }
    if (solidProg_){ glDeleteProgram(solidProg_); solidProg_ = 0; }
    if (lineProg_) { glDeleteProgram(lineProg_); lineProg_ = 0; }
}

void Viewport3D::clearThumbnails() {
    for (auto& pt : partThumbs_) {
        if (pt.texId) {
            glDeleteTextures(1, &pt.texId);
            pt.texId = 0;
        }
    }
    partThumbs_.clear();
}

void Viewport3D::clearMeshes() {
    for (auto& m : gpuMeshes_) {
        if (m.vao) glDeleteVertexArrays(1, &m.vao);
        if (m.vbo) glDeleteBuffers(1, &m.vbo);
        if (m.ebo) glDeleteBuffers(1, &m.ebo);
        if (m.edgeVao) glDeleteVertexArrays(1, &m.edgeVao);
        if (m.edgeVbo) glDeleteBuffers(1, &m.edgeVbo);
    }
    gpuMeshes_.clear();
}

void Viewport3D::setMeshes(const std::vector<BodyMesh>& meshes) {
    clearThumbnails();
    clearMeshes();
    gpuMeshes_.reserve(meshes.size());

    for (const auto& bm : meshes) {
        GpuMesh gm;
        gm.bodyId = bm.bodyId;
        gm.indexCount = static_cast<unsigned int>(bm.indices.size());
        gm.indices = bm.indices;

        const size_t vCount = bm.vertices.size() / 6;
        gm.positions.reserve(vCount);
        glm::vec3 bmin(std::numeric_limits<float>::max());
        glm::vec3 bmax(std::numeric_limits<float>::lowest());
        for (size_t i = 0; i < vCount; ++i) {
            glm::vec3 p(bm.vertices[i * 6 + 0], bm.vertices[i * 6 + 1], bm.vertices[i * 6 + 2]);
            gm.positions.push_back(p);
            bmin = glm::min(bmin, p);
            bmax = glm::max(bmax, p);
        }
        gm.aabbMin = (vCount > 0) ? bmin : glm::vec3(0.0f);
        gm.aabbMax = (vCount > 0) ? bmax : glm::vec3(0.0f);

        if (!bm.vertices.empty() && !bm.indices.empty()) {
            glGenVertexArrays(1, &gm.vao);
            glGenBuffers(1, &gm.vbo);
            glGenBuffers(1, &gm.ebo);

            glBindVertexArray(gm.vao);
            glBindBuffer(GL_ARRAY_BUFFER, gm.vbo);
            glBufferData(GL_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(bm.vertices.size() * sizeof(float)),
                         bm.vertices.data(), GL_STATIC_DRAW);

            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, gm.ebo);
            glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(bm.indices.size() * sizeof(uint32_t)),
                         bm.indices.data(), GL_STATIC_DRAW);

            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<void*>(0));
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<void*>(3 * sizeof(float)));
            glEnableVertexAttribArray(1);
            glBindVertexArray(0);
        }

        if (!bm.edgeLines.empty()) {
            gm.edgeVertCount = static_cast<unsigned int>(bm.edgeLines.size() / 3);
            glGenVertexArrays(1, &gm.edgeVao);
            glGenBuffers(1, &gm.edgeVbo);
            glBindVertexArray(gm.edgeVao);
            glBindBuffer(GL_ARRAY_BUFFER, gm.edgeVbo);
            glBufferData(GL_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(bm.edgeLines.size() * sizeof(float)),
                         bm.edgeLines.data(), GL_STATIC_DRAW);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), reinterpret_cast<void*>(0));
            glEnableVertexAttribArray(0);
            glBindVertexArray(0);
        }

        gpuMeshes_.push_back(std::move(gm));
    }
}

void Viewport3D::fitToBounds(const Vec3& minPt, const Vec3& maxPt) {
    glm::vec3 bmin(static_cast<float>(minPt.x), static_cast<float>(minPt.y), static_cast<float>(minPt.z));
    glm::vec3 bmax(static_cast<float>(maxPt.x), static_cast<float>(maxPt.y), static_cast<float>(maxPt.z));
    target_ = 0.5f * (bmin + bmax);
    float diag = glm::length(bmax - bmin);
    distance_ = std::max(diag * 1.45f, 30.0f);
}

void Viewport3D::setPresetView(int preset) {
    switch (preset) {
        case 0: yawRad_ = 0.78f;  pitchRad_ = 0.45f; break; // Iso
        case 1: yawRad_ = 0.0f;   pitchRad_ = 0.0f;  break; // Front
        case 2: yawRad_ = 0.0f;   pitchRad_ = 1.54f; break; // Top
        case 3: yawRad_ = 1.5708f;pitchRad_ = 0.0f;  break; // Right
        default: break;
    }
}

void Viewport3D::orbit(float dx, float dy) {
    yawRad_ -= dx * 0.008f;
    pitchRad_ = std::clamp(pitchRad_ + dy * 0.008f, -1.55f, 1.55f);
}

void Viewport3D::pan(float dx, float dy, int viewW, int viewH) {
    if (viewW <= 0 || viewH <= 0) return;
    glm::vec3 camPos = target_ + glm::vec3(
        distance_ * std::cos(pitchRad_) * std::cos(yawRad_),
        distance_ * std::cos(pitchRad_) * std::sin(yawRad_),
        distance_ * std::sin(pitchRad_)
    );
    glm::vec3 forward = glm::normalize(target_ - camPos);
    glm::vec3 worldUp(0.0f, 0.0f, 1.0f);
    glm::vec3 right = glm::normalize(glm::cross(forward, worldUp));
    glm::vec3 up = glm::normalize(glm::cross(right, forward));

    float scale = distance_ * 0.0014f;
    target_ += (-right * dx + up * dy) * scale;
}

void Viewport3D::zoom(float wheelDelta) {
    float factor = std::pow(0.88f, wheelDelta);
    distance_ = std::clamp(distance_ * factor, 5.0f, 20000.0f);
}

glm::mat4 Viewport3D::viewMatrix() const {
    glm::vec3 camPos = target_ + glm::vec3(
        distance_ * std::cos(pitchRad_) * std::cos(yawRad_),
        distance_ * std::cos(pitchRad_) * std::sin(yawRad_),
        distance_ * std::sin(pitchRad_)
    );
    return glm::lookAt(camPos, target_, glm::vec3(0.0f, 0.0f, 1.0f));
}

glm::mat4 Viewport3D::projMatrix(int w, int h) const {
    float aspect = (h > 0) ? (static_cast<float>(w) / static_cast<float>(h)) : 1.0f;
    float nearP = std::max(distance_ * 0.005f, 0.5f);
    float farP = std::max(distance_ * 20.0f, 5000.0f);
    return glm::perspective(glm::radians(42.0f), aspect, nearP, farP);
}

void Viewport3D::ensureFbo(int width, int height) {
    width = std::max(width, 1);
    height = std::max(height, 1);
    if (fbo_ && width == fboW_ && height == fboH_) return;

    fboW_ = width;
    fboH_ = height;

    if (!fbo_) glGenFramebuffers(1, &fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);

    if (!colorTex_) glGenTextures(1, &colorTex_);
    glBindTexture(GL_TEXTURE_2D, colorTex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, colorTex_, 0);

    if (!depthRbo_) glGenRenderbuffers(1, &depthRbo_);
    glBindRenderbuffer(GL_RENDERBUFFER, depthRbo_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width, height);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, depthRbo_);

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

unsigned int Viewport3D::render(int width,
                                int height,
                                const std::vector<BodyRecord>& bodies,
                                int selectedBodyId,
                                bool showEdges,
                                const std::string& sourceFileFilter) {
    ensureFbo(width, height);

    std::unordered_map<int, const BodyRecord*> recMap;
    recMap.reserve(bodies.size());
    for (const auto& b : bodies) recMap[b.id] = &b;

    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glViewport(0, 0, fboW_, fboH_);
    glEnable(GL_DEPTH_TEST);
    glClearColor(0.11f, 0.13f, 0.16f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glm::mat4 view = viewMatrix();
    glm::mat4 proj = projMatrix(fboW_, fboH_);
    glm::mat4 model(1.0f);
    glm::mat4 mvp = proj * view * model;

    glm::vec3 camPos = target_ + glm::vec3(
        distance_ * std::cos(pitchRad_) * std::cos(yawRad_),
        distance_ * std::cos(pitchRad_) * std::sin(yawRad_),
        distance_ * std::sin(pitchRad_)
    );

    // 1. Render shaded solids
    glUseProgram(solidProg_);
    glUniformMatrix4fv(glGetUniformLocation(solidProg_, "uMVP"), 1, GL_FALSE, glm::value_ptr(mvp));
    glUniformMatrix4fv(glGetUniformLocation(solidProg_, "uModel"), 1, GL_FALSE, glm::value_ptr(model));
    glUniform3fv(glGetUniformLocation(solidProg_, "uCamPos"), 1, glm::value_ptr(camPos));
    int colLoc = glGetUniformLocation(solidProg_, "uColor");

    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.0f, 1.0f);

    for (const auto& gm : gpuMeshes_) {
        auto it = recMap.find(gm.bodyId);
        if (it == recMap.end() || !it->second->visible) continue;
        if (!sourceFileFilter.empty() && it->second->sourceFilePath != sourceFileFilter) continue;
        if (!gm.vao || gm.indexCount == 0) continue;

        auto c = categoryColor(it->second->verifiedCategory);
        if (gm.bodyId == selectedBodyId) {
            c = {1.0f, 0.84f, 0.18f, 1.0f}; // Selected highlight
        }
        glUniform4f(colLoc, c[0], c[1], c[2], c[3]);

        glBindVertexArray(gm.vao);
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(gm.indexCount), GL_UNSIGNED_INT, nullptr);
    }
    glDisable(GL_POLYGON_OFFSET_FILL);

    // 2. Render crisp CAD edges
    if (showEdges) {
        glUseProgram(lineProg_);
        glUniformMatrix4fv(glGetUniformLocation(lineProg_, "uMVP"), 1, GL_FALSE, glm::value_ptr(mvp));
        int lColLoc = glGetUniformLocation(lineProg_, "uColor");

        for (const auto& gm : gpuMeshes_) {
            auto it = recMap.find(gm.bodyId);
            if (it == recMap.end() || !it->second->visible) continue;
            if (!sourceFileFilter.empty() && it->second->sourceFilePath != sourceFileFilter) continue;
            if (!gm.edgeVao || gm.edgeVertCount == 0) continue;

            if (gm.bodyId == selectedBodyId) {
                glUniform4f(lColLoc, 1.0f, 1.0f, 1.0f, 1.0f);
                glLineWidth(1.6f);
            } else {
                glUniform4f(lColLoc, 0.08f, 0.09f, 0.11f, 0.85f);
                glLineWidth(1.0f);
            }
            glBindVertexArray(gm.edgeVao);
            glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(gm.edgeVertCount));
        }
    }

    glBindVertexArray(0);
    glUseProgram(0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    return colorTex_;
}

unsigned int Viewport3D::getPartThumbnail(const std::string& sourceFileFilter,
                                          int width,
                                          int height,
                                          const std::vector<BodyRecord>& bodies,
                                          bool showEdges) {
    width = std::max(width, 32);
    height = std::max(height, 32);

    for (const auto& pt : partThumbs_) {
        if (pt.sourceKey == sourceFileFilter && pt.width == width && pt.height == height && pt.texId != 0) {
            return pt.texId;
        }
    }

    GLint prevVp[4] = {0, 0, 0, 0};
    glGetIntegerv(GL_VIEWPORT, prevVp);

    glm::vec3 bmin(std::numeric_limits<float>::max());
    glm::vec3 bmax(std::numeric_limits<float>::lowest());
    bool anyMatch = false;
    std::unordered_map<int, const BodyRecord*> recMap;
    recMap.reserve(bodies.size());
    for (const auto& b : bodies) {
        recMap[b.id] = &b;
        if (!sourceFileFilter.empty() && b.sourceFilePath != sourceFileFilter) continue;
        anyMatch = true;
        bmin = glm::min(bmin, glm::vec3(static_cast<float>(b.bboxMin.x),
                                        static_cast<float>(b.bboxMin.y),
                                        static_cast<float>(b.bboxMin.z)));
        bmax = glm::max(bmax, glm::vec3(static_cast<float>(b.bboxMax.x),
                                        static_cast<float>(b.bboxMax.y),
                                        static_cast<float>(b.bboxMax.z)));
    }
    if (!anyMatch) {
        bmin = glm::vec3(-10.0f);
        bmax = glm::vec3(10.0f);
    }

    unsigned int texId = 0;
    glGenTextures(1, &texId);
    glBindTexture(GL_TEXTURE_2D, texId);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    if (!thumbFbo_) glGenFramebuffers(1, &thumbFbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, thumbFbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, texId, 0);

    if (!thumbDepthRbo_) glGenRenderbuffers(1, &thumbDepthRbo_);
    if (thumbRboW_ != width || thumbRboH_ != height) {
        glBindRenderbuffer(GL_RENDERBUFFER, thumbDepthRbo_);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width, height);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, thumbDepthRbo_);
        thumbRboW_ = width;
        thumbRboH_ = height;
    }

    glViewport(0, 0, width, height);
    glEnable(GL_DEPTH_TEST);
    glClearColor(0.13f, 0.15f, 0.19f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glm::vec3 target = 0.5f * (bmin + bmax);
    float diag = glm::length(bmax - bmin);
    float dist = std::max(diag * 1.45f, 25.0f);
    constexpr float kYaw = 0.78f;
    constexpr float kPitch = 0.45f;
    glm::vec3 camPos = target + glm::vec3(
        dist * std::cos(kPitch) * std::cos(kYaw),
        dist * std::cos(kPitch) * std::sin(kYaw),
        dist * std::sin(kPitch)
    );
    glm::mat4 view = glm::lookAt(camPos, target, glm::vec3(0.0f, 0.0f, 1.0f));
    float aspect = static_cast<float>(width) / static_cast<float>(height);
    float nearP = std::max(dist * 0.005f, 0.5f);
    float farP = std::max(dist * 20.0f, 5000.0f);
    glm::mat4 proj = glm::perspective(glm::radians(42.0f), aspect, nearP, farP);
    glm::mat4 model(1.0f);
    glm::mat4 mvp = proj * view * model;

    glUseProgram(solidProg_);
    glUniformMatrix4fv(glGetUniformLocation(solidProg_, "uMVP"), 1, GL_FALSE, glm::value_ptr(mvp));
    glUniformMatrix4fv(glGetUniformLocation(solidProg_, "uModel"), 1, GL_FALSE, glm::value_ptr(model));
    glUniform3fv(glGetUniformLocation(solidProg_, "uCamPos"), 1, glm::value_ptr(camPos));
    int colLoc = glGetUniformLocation(solidProg_, "uColor");

    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.0f, 1.0f);
    for (const auto& gm : gpuMeshes_) {
        auto it = recMap.find(gm.bodyId);
        if (it == recMap.end()) continue;
        if (!sourceFileFilter.empty() && it->second->sourceFilePath != sourceFileFilter) continue;
        if (!gm.vao || gm.indexCount == 0) continue;

        auto c = categoryColor(it->second->verifiedCategory);
        glUniform4f(colLoc, c[0], c[1], c[2], c[3]);
        glBindVertexArray(gm.vao);
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(gm.indexCount), GL_UNSIGNED_INT, nullptr);
    }
    glDisable(GL_POLYGON_OFFSET_FILL);

    if (showEdges) {
        glUseProgram(lineProg_);
        glUniformMatrix4fv(glGetUniformLocation(lineProg_, "uMVP"), 1, GL_FALSE, glm::value_ptr(mvp));
        glUniform4f(glGetUniformLocation(lineProg_, "uColor"), 0.08f, 0.09f, 0.11f, 0.85f);
        glLineWidth(1.0f);
        for (const auto& gm : gpuMeshes_) {
            auto it = recMap.find(gm.bodyId);
            if (it == recMap.end()) continue;
            if (!sourceFileFilter.empty() && it->second->sourceFilePath != sourceFileFilter) continue;
            if (!gm.edgeVao || gm.edgeVertCount == 0) continue;
            glBindVertexArray(gm.edgeVao);
            glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(gm.edgeVertCount));
        }
    }

    glBindVertexArray(0);
    glUseProgram(0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glViewport(prevVp[0], prevVp[1], prevVp[2], prevVp[3]);

    partThumbs_.push_back({sourceFileFilter, texId, width, height});
    return texId;
}

int Viewport3D::pickBody(float localX,
                         float localY,
                         int viewW,
                         int viewH,
                         const std::vector<BodyRecord>& bodies,
                         const std::string& sourceFileFilter) const {
    if (viewW <= 0 || viewH <= 0) return -1;

    float ndcX = (2.0f * localX) / static_cast<float>(viewW) - 1.0f;
    float ndcY = 1.0f - (2.0f * localY) / static_cast<float>(viewH);

    glm::mat4 invVP = glm::inverse(projMatrix(viewW, viewH) * viewMatrix());
    glm::vec4 nearPt = invVP * glm::vec4(ndcX, ndcY, -1.0f, 1.0f);
    glm::vec4 farPt  = invVP * glm::vec4(ndcX, ndcY,  1.0f, 1.0f);
    nearPt /= nearPt.w;
    farPt  /= farPt.w;

    glm::vec3 orig(nearPt);
    glm::vec3 dir = glm::normalize(glm::vec3(farPt) - orig);
    glm::vec3 invDir(
        std::abs(dir.x) > 1e-8f ? 1.0f / dir.x : 1e8f,
        std::abs(dir.y) > 1e-8f ? 1.0f / dir.y : 1e8f,
        std::abs(dir.z) > 1e-8f ? 1.0f / dir.z : 1e8f
    );

    std::unordered_map<int, bool> visMap;
    for (const auto& b : bodies) {
        bool matchSource = sourceFileFilter.empty() || (b.sourceFilePath == sourceFileFilter);
        visMap[b.id] = b.visible && matchSource;
    }

    int bestBodyId = -1;
    float bestT = std::numeric_limits<float>::max();

    for (const auto& gm : gpuMeshes_) {
        auto it = visMap.find(gm.bodyId);
        if (it == visMap.end() || !it->second) continue;
        float boxT = 0.0f;
        if (!rayIntersectsAabb(orig, invDir, gm.aabbMin, gm.aabbMax, boxT)) continue;
        if (boxT > bestT) continue;

        for (size_t i = 0; i + 2 < gm.indices.size(); i += 3) {
            const glm::vec3& v0 = gm.positions[gm.indices[i + 0]];
            const glm::vec3& v1 = gm.positions[gm.indices[i + 1]];
            const glm::vec3& v2 = gm.positions[gm.indices[i + 2]];
            float t = 0.0f;
            if (rayIntersectsTriangle(orig, dir, v0, v1, v2, t) && t < bestT) {
                bestT = t;
                bestBodyId = gm.bodyId;
            }
        }
    }
    return bestBodyId;
}

} // namespace bto
