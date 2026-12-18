#pragma once

#include "OpenGLTexture2D.h"
#include "OpenGLVertexBuffer.h"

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
    OpenGLTexture2D* texture = nullptr;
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

using Textures = std::map<QString, std::unique_ptr<OpenGLTexture2D>>;

std::unique_ptr<Geometry> import(const QString& filename, const Vector3F& alignment,
                                 const std::function<QString(const QString&)>& resolveTexture,
                                 bool skipTrackerStrobes = false);

struct Model
{
    bool upload(Geometry& geometry, Textures& textures);
    void bind(Renderer& renderer);
    void draw(Renderer& renderer, Part& part, unsigned int shadowMaps,
              const std::function<void(unsigned int)>& applyTransform = {});

    std::vector<Part> parts;

private:
    OpenGLVertexBuffer positions, normals, texCoords;
};
}
