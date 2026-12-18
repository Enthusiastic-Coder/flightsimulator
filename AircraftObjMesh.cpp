#include "stdafx.h"
#include "AircraftObjMesh.h"
#include "TextureLoader.h"
#include "OpenGLPipeline.h"
#include "OpenGLRenderer.h"
#include <QOpenGLShaderProgram>

#include <assimp/Importer.hpp>
#include <assimp/config.h>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <QtLogging>
#include <algorithm>
#include <limits>

namespace AircraftObj
{
std::unique_ptr<Geometry> import(const QString& filename, const Vector3F& alignment,
                                 const std::function<QString(const QString&)>& resolveTexture,
                                 bool skipTrackerStrobes)
{
    Assimp::Importer importer;
    importer.SetPropertyInteger(AI_CONFIG_PP_PTV_KEEP_HIERARCHY, 1);
    // The simulator texture loader already flips image rows for OpenGL.
    const auto* scene = importer.ReadFile(filename.toStdString(),
        aiProcess_Triangulate | aiProcess_GenSmoothNormals | aiProcess_PreTransformVertices |
        aiProcess_ValidateDataStructure);
    if (!scene || !scene->HasMeshes())
    {
        qWarning("Aircraft OBJ import failed for %s: %s", qPrintable(filename), importer.GetErrorString());
        return nullptr;
    }

    auto geometry = std::make_unique<Geometry>();
    std::vector<std::string> names(scene->mNumMeshes);
    const auto registerNames = [&names](const auto& visit, const aiNode* node) -> void {
        for (unsigned int i = 0; i < node->mNumMeshes; ++i)
            names[node->mMeshes[i]] = node->mName.C_Str();
        for (unsigned int i = 0; i < node->mNumChildren; ++i)
            visit(visit, node->mChildren[i]);
    };
    registerNames(registerNames, scene->mRootNode);
    for (unsigned int index = 0; index < scene->mNumMeshes; ++index)
    {
        const auto& mesh = *scene->mMeshes[index];
        if (!mesh.HasPositions() || !mesh.HasNormals())
            return nullptr;
        const auto& material = *scene->mMaterials[mesh.mMaterialIndex];
        Part part;
        part.name = names[index];
        if (skipTrackerStrobes && part.name.compare(0, 6, "STROBE") == 0)
            continue; // Render the canonical LOD 0 emitter positions in the light pass.
        aiColor3D color;
        if (material.Get(AI_MATKEY_COLOR_DIFFUSE, color) == AI_SUCCESS)
            part.diffuse = Vector3F(color.r, color.g, color.b);
        if (material.Get(AI_MATKEY_COLOR_SPECULAR, color) == AI_SUCCESS)
            part.specular = Vector3F(color.r, color.g, color.b);
        material.Get(AI_MATKEY_SHININESS, part.shininess);

        aiString textureFile;
        if (material.GetTexture(aiTextureType_DIFFUSE, 0, &textureFile) == AI_SUCCESS)
        {
            part.texturePath = resolveTexture(QString::fromUtf8(textureFile.C_Str()));
            if (part.texturePath.isEmpty())
            {
                qWarning("Aircraft OBJ %s material texture missing: %s", qPrintable(filename), textureFile.C_Str());
                return nullptr;
            }
        }

        part.first = static_cast<int>(geometry->vertices.size() / 3);
        const auto& first = mesh.mVertices[0];
        part.low = part.high = Vector3F(first.x, first.y, first.z);
        for (unsigned int faceIndex = 0; faceIndex < mesh.mNumFaces; ++faceIndex)
        {
            const auto& face = mesh.mFaces[faceIndex];
            if (face.mNumIndices != 3)
                continue;
            for (unsigned int corner = 0; corner < 3; ++corner)
            {
                const auto vertexIndex = face.mIndices[corner];
                const auto& v = mesh.mVertices[vertexIndex];
                const auto& n = mesh.mNormals[vertexIndex];
                const auto t = mesh.HasTextureCoords(0) ? mesh.mTextureCoords[0][vertexIndex] : aiVector3D();
                geometry->vertices.insert(geometry->vertices.end(),
                    {v.x + alignment.x, v.y + alignment.y, v.z + alignment.z});
                part.low = Vector3F(std::min(part.low.x, v.x), std::min(part.low.y, v.y), std::min(part.low.z, v.z));
                part.high = Vector3F(std::max(part.high.x, v.x), std::max(part.high.y, v.y), std::max(part.high.z, v.z));
                geometry->normals.insert(geometry->normals.end(), {n.x, n.y, n.z});
                geometry->uv.insert(geometry->uv.end(), {t.x, t.y});
            }
        }
        part.count = static_cast<int>(geometry->vertices.size() / 3) - part.first;
        if (part.count > 0)
            geometry->parts.push_back(std::move(part));
    }
    return geometry;
}

bool Model::upload(Geometry& geometry, Textures& textures)
{
    for (auto& part : geometry.parts)
    {
        if (part.texturePath.isEmpty())
            continue;
        auto& cached = textures[part.texturePath];
        if (!cached)
        {
            auto texture = std::make_unique<QOpenGLTexture>(QOpenGLTexture::Target2D);
            if (!TextureLoader::loadTexture(*texture, part.texturePath.toStdString(), QOpenGLTexture::LinearMipMapLinear))
                return false;
            cached = std::move(texture);
        }
        part.texture = cached.get();
    }

    const auto uploadBuffer = [](QOpenGLBuffer& buffer, const std::vector<float>& values) {
        if (values.size() > std::numeric_limits<int>::max() / sizeof(float) ||
            !buffer.create() || !buffer.bind())
            return false;

        buffer.setUsagePattern(QOpenGLBuffer::StaticDraw);
        buffer.allocate(values.data(), static_cast<int>(values.size() * sizeof(float)));
        const bool uploaded = glGetError() == GL_NO_ERROR;
        buffer.release();
        return uploaded;
    };
    const bool ready = !geometry.parts.empty() && uploadBuffer(positions, geometry.vertices) &&
        uploadBuffer(normals, geometry.normals) && uploadBuffer(texCoords, geometry.uv);
    glBindTexture(GL_TEXTURE_2D, 0);
    if (ready)
        parts = std::move(geometry.parts);
    return ready;
}

void Model::bind(Renderer& renderer)
{
    renderer.bindVertex(Renderer::Vertex, 3, &positions);
    renderer.bindVertex(Renderer::Normal, 3, &normals);
    renderer.bindVertex(Renderer::TexCoord, 2, &texCoords);
    renderer.setUseIndex(false);
    renderer.setPrimitiveType(GL_TRIANGLES);
}

void Model::draw(Renderer& renderer, Part& part, unsigned int shadowMaps,
                 const std::function<void(unsigned int)>& applyTransform)
{
    auto& pipeline = OpenGLPipeline::Get(renderer.camID);
    auto& shader = renderer.progId();
    if (applyTransform)
    {
        pipeline.GetModel().Push();
        applyTransform(renderer.camID);
        pipeline.bindMatrices(shader);
        for (unsigned int offset = 1; offset <= shadowMaps; ++offset)
        {
            auto& shadow = OpenGLPipeline::Get(renderer.camID + offset);
            shadow.GetModel().Push();
            applyTransform(renderer.camID + offset);
            shadow.ApplyLightBPMV(shader);
        }
    }

    renderer.bindMaterial(part.diffuse, part.specular, part.shininess);
    renderer.bindTexture(part.texture);
    const int textured = part.texture ? 1 : 0;
    shader.setUniformValue("useTex", textured);
    shader.setUniformValue("useTexID", textured);
    renderer.setVertexCountOffset(part.count, part.first);
    renderer.Render();

    if (applyTransform)
    {
        pipeline.GetModel().Pop();
        pipeline.bindMatrices(shader);
        for (unsigned int offset = 1; offset <= shadowMaps; ++offset)
        {
            auto& shadow = OpenGLPipeline::Get(renderer.camID + offset);
            shadow.GetModel().Pop();
            shadow.ApplyLightBPMV(shader);
        }
    }
}
}
