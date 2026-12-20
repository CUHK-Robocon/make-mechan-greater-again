#pragma once

#include "core/Types.hpp"
#include <glm/glm.hpp>
#include <string>
#include <vector>

namespace bto {

class Viewport3D {
public:
    Viewport3D() = default;
    ~Viewport3D();

    bool init();
    void shutdown();

    void setMeshes(const std::vector<BodyMesh>& meshes);
    void fitToBounds(const Vec3& minPt, const Vec3& maxPt);
    void setPresetView(int preset); // 0=Iso, 1=Front, 2=Top, 3=Right

    // Renders the 3D scene into an internal FBO and returns the OpenGL color texture ID
    unsigned int render(int width,
                        int height,
                        const std::vector<BodyRecord>& bodies,
                        int selectedBodyId,
                        bool showEdges,
                        const std::string& sourceFileFilter = {});

    // Renders/caches an isometric 3D preview thumbnail for a given sourceFileFilter (empty = all parts)
    unsigned int getPartThumbnail(const std::string& sourceFileFilter,
                                  int width,
                                  int height,
                                  const std::vector<BodyRecord>& bodies,
                                  bool showEdges);
    void clearThumbnails();

    // Camera interaction helpers
    void orbit(float dx, float dy);
    void pan(float dx, float dy, int viewW, int viewH);
    void zoom(float wheelDelta);

    // Exact ray-triangle pick against visible meshes. Returns bodyId or -1 if miss.
    int pickBody(float localX,
                 float localY,
                 int viewW,
                 int viewH,
                 const std::vector<BodyRecord>& bodies,
                 const std::string& sourceFileFilter = {}) const;

private:
    struct GpuMesh {
        int bodyId = 0;
        unsigned int vao = 0;
        unsigned int vbo = 0;
        unsigned int ebo = 0;
        unsigned int indexCount = 0;

        unsigned int edgeVao = 0;
        unsigned int edgeVbo = 0;
        unsigned int edgeVertCount = 0;

        // CPU copy kept for exact ray-triangle picking
        std::vector<glm::vec3> positions;
        std::vector<uint32_t> indices;
        glm::vec3 aabbMin{0.0f};
        glm::vec3 aabbMax{0.0f};
    };

    void ensureFbo(int width, int height);
    void clearMeshes();
    glm::mat4 viewMatrix() const;
    glm::mat4 projMatrix(int w, int h) const;

    unsigned int fbo_ = 0;
    unsigned int colorTex_ = 0;
    unsigned int depthRbo_ = 0;
    int fboW_ = 0;
    int fboH_ = 0;

    unsigned int solidProg_ = 0;
    unsigned int lineProg_ = 0;

    struct PartThumb {
        std::string sourceKey;
        unsigned int texId = 0;
        int width = 0;
        int height = 0;
    };
    unsigned int thumbFbo_ = 0;
    unsigned int thumbDepthRbo_ = 0;
    int thumbRboW_ = 0;
    int thumbRboH_ = 0;
    std::vector<PartThumb> partThumbs_;

    std::vector<GpuMesh> gpuMeshes_;

    glm::vec3 target_{0.0f, 0.0f, 0.0f};
    float distance_ = 300.0f;
    float yawRad_ = 0.78f;
    float pitchRad_ = 0.45f;
};

} // namespace bto
