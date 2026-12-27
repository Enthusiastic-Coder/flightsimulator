#pragma once

#include <QOpenGLTexture>
#include <QOpenGLBuffer>

#include <QString>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include <jibbs/vector/vector3.h>

class Renderer;

namespace AircraftObj
{
struct Part
{
    Vector3F diffuse{1, 1, 1};
    Vector3F specular{0, 0, 0};
    float shininess = 1;
    QString texturePath;
    QOpenGLTexture* texture = nullptr;
    int first = 0;
    int count = 0;
    std::string name;
    Vector3F low;
    Vector3F high;
};

struct Geometry
{
    std::vector<float> vertices, normals, uv;
    std::vector<Part> parts;
};

using Textures = std::map<QString, std::unique_ptr<QOpenGLTexture>>;

std::unique_ptr<Geometry> import(const QString& filename, const Vector3F& alignment,
                                 const std::function<QString(const QString&)>& resolveTexture,
                                 bool skipTrackerStrobes = false);

struct Model
{
    bool upload(Geometry& geometry, Textures& textures);
    void bind(Renderer& renderer);
    void draw(Renderer& renderer, std::size_t firstPart, std::size_t endPart, unsigned int shadowMaps,
              const std::function<void(unsigned int)>& applyTransform = {});
    void release(Renderer& renderer);

    std::vector<Part> parts;

private:
    QOpenGLBuffer positions, normals, texCoords, materials;
    int materialMode = -1;
    int diffuseAttribute = -1;
    int specularAttribute = -1;
    int useTexture = -1;
    int useTextureId = -1;
    int previousTextured = -1;
    QOpenGLTexture* boundTexture = nullptr;
    bool vertexMaterials = false;
    bool uniformMaterials = false;
};
}
