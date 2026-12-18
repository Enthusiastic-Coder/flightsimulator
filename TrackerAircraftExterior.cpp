#include "stdafx.h"
#include "TrackerAircraftExterior.h"
#include "OpenGLRenderer.h"
#include "OpenGLPipeline.h"
#include "OpenGLShaderProgram.h"
#include "OpenGLTexture2D.h"
#include "OpenGLVertexBuffer.h"

#include <assimp/Importer.hpp>
#include <assimp/config.h>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <QDir>
#include <QFileInfo>
#include <QtLogging>
#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <map>
#include <string_view>
#include <vector>

namespace
{
using AircraftType = TrackerAircraftExterior::Type;
struct AircraftAsset
{
    const char* directory;
    const char* stem;
    std::array<const char*, 2> liveries;
    Vector3F alignment;
    float diameter;
};

const AircraftAsset a320Asset{"TrackerA320", "a320", {"ba", "airfrance"}, {0, 0.05f, 0.72f}, 37.5f};
const AircraftAsset a380Asset{"TrackerA380", "a380", {"ba", "emirates"}, {0, 0.05f, -0.83f}, 81.75f};
constexpr std::array<double, 5> lodBoundaries{360, 240, 150, 85, 42};
constexpr int lodCount = static_cast<int>(lodBoundaries.size()) + 1;

QString resolveTexture(const QDir& root, const QString& livery, const QString& name)
{
    const auto file = QFileInfo(name).fileName();
    const auto stem = QFileInfo(file).completeBaseName();
    for (const auto& folder : {livery, QStringLiteral("."), QStringLiteral("../TrackerA320/shared")})
    {
        for (const auto& candidate : {file, stem + QStringLiteral(".png"), stem + QStringLiteral(".bmp")})
        {
            const auto path = root.filePath(folder + QLatin1Char('/') + candidate);
            if (QFileInfo(path).isFile())
                return QDir::cleanPath(path);
        }
    }
    return {};
}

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

std::unique_ptr<Geometry> importLod(const QDir& root, const AircraftAsset& asset, int livery, int lod)
{
    Assimp::Importer importer;
    importer.SetPropertyInteger(AI_CONFIG_PP_PTV_KEEP_HIERARCHY, 1);
    const auto stem = QString::fromLatin1(asset.stem);
    const auto filename = stem + (lod == 0 ? QStringLiteral(".obj") : QStringLiteral("_%1.obj").arg(lod));
    // The simulator texture loader already flips image rows for OpenGL.
    const auto* scene = importer.ReadFile(root.filePath(filename).toStdString(),
        aiProcess_Triangulate | aiProcess_GenSmoothNormals | aiProcess_PreTransformVertices |
        aiProcess_ValidateDataStructure);
    if (!scene || !scene->HasMeshes())
    {
        qWarning("Tracker %s LOD %d import failed: %s", asset.stem, lod, importer.GetErrorString());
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
        const auto& material = *scene->mMaterials[mesh.mMaterialIndex];
        Part part;
        part.name = names[index];
        if (part.name.compare(0, 6, "STROBE") == 0)
            continue; // Render the canonical LOD 0 emitter positions in the light pass.
        aiColor3D color;
        if (material.Get(AI_MATKEY_COLOR_DIFFUSE, color) == AI_SUCCESS)
            part.diffuse = Vector3F(color.r, color.g, color.b);
        if (material.Get(AI_MATKEY_COLOR_SPECULAR, color) == AI_SUCCESS)
            part.specular = Vector3F(color.r, color.g, color.b);
        material.Get(AI_MATKEY_SHININESS, part.shininess);

        aiString filename;
        if (material.GetTexture(aiTextureType_DIFFUSE, 0, &filename) == AI_SUCCESS)
        {
            part.texturePath = resolveTexture(root, QString::fromLatin1(asset.liveries[livery]),
                                              QString::fromUtf8(filename.C_Str()));
            if (part.texturePath.isEmpty())
            {
                qWarning("Tracker %s LOD %d material texture missing: %s", asset.stem, lod, filename.C_Str());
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
                    {v.x + asset.alignment.x, v.y + asset.alignment.y, v.z + asset.alignment.z});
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

using Textures = std::map<QString, std::unique_ptr<OpenGLTexture2D>>;

struct Model
{
    OpenGLVertexBuffer positions, normals, texCoords;
    std::vector<Part> parts;

    bool upload(Geometry& geometry, Textures& textures)
    {
        for (auto& part : geometry.parts)
        {
            if (part.texturePath.isEmpty())
                continue;
            auto& cached = textures[part.texturePath];
            if (!cached)
            {
                auto texture = std::make_unique<OpenGLTexture2D>();
                texture->setMinification(GL_LINEAR_MIPMAP_LINEAR);
                if (!texture->Load(part.texturePath.toStdString()))
                    return false;
                cached = std::move(texture);
            }
            part.texture = cached.get();
        }

        const auto uploadBuffer = [](OpenGLVertexBuffer& buffer, const std::vector<float>& values) {
            return buffer.generateArrayBuffer() &&
                buffer.bufferData(static_cast<int>(values.size() * sizeof(float)), values.data(), GL_STATIC_DRAW);
        };
        const bool ready = !geometry.parts.empty() && uploadBuffer(positions, geometry.vertices) &&
            uploadBuffer(normals, geometry.normals) && uploadBuffer(texCoords, geometry.uv);
        OpenGLVertexBuffer::unBindArray();
        OpenGLTexture2D::unBind();
        if (ready)
            parts = std::move(geometry.parts);
        return ready;
    }
};

struct LodKey
{
    int livery;
    int lod;
};

struct CacheEntry
{
    std::unique_ptr<Model> model;
    bool failed = false;
};

struct PartMotion
{
    Vector3F hinge;
    Vector3F rotation;
    Vector3F wheelCenter;
    Vector3F wheelRotation;
    float suspension = 0;
    bool hidden = false;
};

float smoothUnit(double value)
{
    const float t = static_cast<float>(std::clamp(value, 0.0, 1.0));
    return t * t * (3 - 2 * t);
}

PartMotion motionFor(const Part& part, AircraftType type, const AircraftExteriorPose& pose)
{
    const std::string_view name = part.name;
    const auto begins = [name](std::string_view prefix) { return name.substr(0, prefix.size()) == prefix; };
    const Vector3F center = (part.low + part.high) * 0.5f;
    const bool large = type == AircraftType::A380;
    const bool right = center.x > 0;
    const float side = right ? 1.0f : -1.0f;
    PartMotion motion{};
    if (begins("WHEEL"))
    {
        const bool nose = large ? begins("WHEEL_nose_") : begins("WHEELFront") || begins("WHEELN");
        const bool body = large && begins("WHEEL_body_");
        const bool tyre = large ? name.find("_LG_") != name.npos || name == "WHEEL_nose_wheels"
                                : name.find("Tire") != name.npos;
        const auto wheel = nose ? 0 : (body ? 3 : 1) + static_cast<int>(right);
        const float fold = 1 - smoothUnit((pose.gear - 0.14) / 0.86);
        motion.hidden = pose.gear <= 0.14;
        // Hinge points and fold directions from Tracker View3D::gearLayout.
        if (nose)
            motion.hinge = large ? Vector3F(0, 3.03f, -30.04f) : Vector3F(0, 1.92f, -13.0f);
        else if (body)
            motion.hinge = Vector3F(side * 2.22f, 2.87f, 0.68f);
        else
            motion.hinge = large ? Vector3F(side * 5.81f, 4.04f, -4.03f)
                                 : Vector3F(side * 3.68f, 3.03f, -0.39f);
        motion.rotation = nose || body ? Vector3F(-90 * fold, 0, 0) : Vector3F(0, 0, side * 90 * fold);
        if (tyre)
        {
            motion.wheelCenter = center;
            motion.wheelRotation = Vector3F(-pose.wheelAngle[wheel], nose ? pose.steering : 0, 0);
            motion.suspension = -pose.suspension[wheel] * (1 - fold);
        }
    }
    else if (large && name.find("_door_") != name.npos)
    {
        // Tracker does not define Airbus door hinges. Approximate them at the outer mesh edge.
        motion.hinge = Vector3F(right ? part.high.x : part.low.x, center.y, center.z);
        motion.rotation.z = -side * 75 * (1 - smoothUnit(pose.gear / 0.30));
    }
    else
    {
        motion.hinge = Vector3F(center.x, center.y, part.low.z);
        if (begins("aileron"))
            motion.rotation.x = right ? pose.aileronRight : pose.aileronLeft;
        else if (begins("elevator") || (!large && name.find("Stabilizer") != name.npos))
            motion.rotation.x = right ? pose.elevatorRight : pose.elevatorLeft;
        else if (begins("rudder") || begins("Rudder"))
        {
            motion.hinge.x = 0;
            motion.rotation.y = pose.rudder;
        }
        else if (begins("flap_in_") || begins("flap_out_"))
            motion.rotation.x = right ? pose.flapRight : pose.flapLeft;
    }
    return motion;
}

void applyMotion(OpenGLMatrixStack& stack, const PartMotion& motion, const Vector3F& alignment)
{
    const auto hinge = motion.hinge + alignment;
    stack.Translate(hinge);
    stack.Top().RotateModel(motion.rotation);
    stack.Translate(-hinge);
    const auto center = motion.wheelCenter + alignment;
    stack.Translate(center + Vector3F(0, motion.suspension, 0));
    stack.Top().RotateModel(motion.wheelRotation);
    stack.Translate(-center);
}
}

struct TrackerAircraftExterior::State
{
    explicit State(AircraftType type) : type(type), asset(type == AircraftType::A380 ? a380Asset : a320Asset) {}
    AircraftType type;
    const AircraftAsset& asset;
    Textures textures;
    std::array<std::array<CacheEntry, lodCount>, 2> cache;
    std::future<std::unique_ptr<Geometry>> pending;
    LodKey pendingKey{};
    LodKey activeKey{};
    Model* active = nullptr;
    int selection = 0;
    int automaticLod = -1;
    int forcedLod = -1;
    bool diagnostics = false;
};

TrackerAircraftExterior::TrackerAircraftExterior(Type type) : _state(std::make_unique<State>(type)) {}
TrackerAircraftExterior::~TrackerAircraftExterior() = default;

void TrackerAircraftExterior::cycleLivery()
{
    auto& state = *_state;
    state.selection = (state.selection + 1) % static_cast<int>(state.asset.liveries.size());
    for (auto& entry : state.cache[state.selection])
        entry.failed = false;
}

void TrackerAircraftExterior::cycleForcedLod()
{
    auto& state = *_state;
    state.diagnostics = true;
    state.forcedLod = state.forcedLod == lodCount - 1 ? -1 : state.forcedLod + 1;
    if (state.forcedLod >= 0)
        state.cache[state.selection][state.forcedLod].failed = false;
}

void TrackerAircraftExterior::prepare(double projectedPixels)
{
    auto& state = *_state;
    if (state.automaticLod < 0)
    {
        state.automaticLod = 0;
        while (state.automaticLod < lodCount - 1 && projectedPixels < lodBoundaries[state.automaticLod])
            ++state.automaticLod;
    }
    else
    {
        while (state.automaticLod < lodCount - 1 && projectedPixels < lodBoundaries[state.automaticLod] * 0.85)
            ++state.automaticLod;
        while (state.automaticLod > 0 && projectedPixels > lodBoundaries[state.automaticLod - 1] * 1.15)
            --state.automaticLod;
    }

    if (state.pending.valid() && state.pending.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
    {
        const auto [livery, lod] = state.pendingKey;
        auto& entry = state.cache[livery][lod];
        try
        {
            auto geometry = state.pending.get();
            if (geometry)
            {
                auto model = std::make_unique<Model>();
                if (model->upload(*geometry, state.textures))
                {
                    qInfo("Tracker %s %s LOD %d ready: %zu triangles", state.asset.stem, state.asset.liveries[livery], lod,
                          geometry->vertices.size() / 9);
                    entry.model = std::move(model);
                    if (!state.active)
                    {
                        state.active = entry.model.get();
                        state.activeKey = {livery, lod};
                    }
                }
            }
        }
        catch (const std::exception& error)
        {
            qWarning("Tracker %s LOD %d load failed: %s", state.asset.stem, lod, error.what());
        }
        entry.failed = !entry.model;
    }

    const int requestedLod = state.forcedLod >= 0 ? state.forcedLod : state.automaticLod;
    auto& livery = state.cache[state.selection];
    // If the first mesh cannot load, try a different LOD of the same exterior.
    const int lod = !state.active && livery[requestedLod].failed
        ? (requestedLod == lodCount - 1 ? 0 : lodCount - 1) : requestedLod;
    auto& desired = livery[lod];
    if (desired.model)
    {
        state.active = desired.model.get();
        state.activeKey = {state.selection, lod};
    }
    else if (!desired.failed && !state.pending.valid())
    {
        state.pendingKey = {state.selection, lod};
        try
        {
            const QDir root(QDir::current().absoluteFilePath(QStringLiteral("Models/") +
                                                            QString::fromLatin1(state.asset.directory)));
            state.pending = std::async(std::launch::async, importLod, root, std::cref(state.asset), state.selection, lod);
        }
        catch (const std::exception& error)
        {
            desired.failed = true;
            qWarning("Tracker %s LOD %d worker failed: %s", state.asset.stem, lod, error.what());
        }
    }
}

bool TrackerAircraftExterior::render(Renderer& renderer, const AircraftExteriorPose& pose, unsigned int shadowMaps)
{
    auto* model = _state->active;
    if (!model)
        return false;

    renderer.bindVertex(Renderer::Vertex, 3, &model->positions);
    renderer.bindVertex(Renderer::Normal, 3, &model->normals);
    renderer.bindVertex(Renderer::TexCoord, 2, &model->texCoords);
    renderer.setUseIndex(false);
    renderer.setPrimitiveType(GL_TRIANGLES);
    auto& pipeline = OpenGLPipeline::Get(renderer.camID);
    auto& modelMatrix = pipeline.GetModel();
    for (auto& part : model->parts)
    {
        const auto motion = motionFor(part, _state->type, pose);
        if (motion.hidden)
            continue;
        const bool moving = !(motion.rotation == Vector3F::Null()) ||
            !(motion.wheelRotation == Vector3F::Null()) || motion.suspension != 0;
        if (moving)
        {
            modelMatrix.Push();
            applyMotion(modelMatrix, motion, _state->asset.alignment);
            pipeline.bindMatrices(renderer.progId());
            for (unsigned int offset = 1; offset <= shadowMaps; ++offset)
            {
                auto& shadow = OpenGLPipeline::Get(renderer.camID + offset);
                shadow.GetModel().Push();
                applyMotion(shadow.GetModel(), motion, _state->asset.alignment);
                shadow.ApplyLightBPMV(renderer.progId());
            }
        }
        renderer.bindMaterial(part.diffuse, part.specular, part.shininess);
        renderer.bindTexture(part.texture);
        const int textured = part.texture ? 1 : 0;
        renderer.progId().sendUniform("useTex", textured);
        renderer.progId().sendUniform("useTexID", textured);
        renderer.setVertexCountOffset(part.count, part.first);
        renderer.Render();
        if (moving)
        {
            modelMatrix.Pop();
            pipeline.bindMatrices(renderer.progId());
            for (unsigned int offset = 1; offset <= shadowMaps; ++offset)
            {
                auto& shadow = OpenGLPipeline::Get(renderer.camID + offset);
                shadow.GetModel().Pop();
                shadow.ApplyLightBPMV(renderer.progId());
            }
        }
    }
    renderer.unBindBuffers();
    renderer.unBindTexture();
    return true;
}

bool TrackerAircraftExterior::isLoading() const
{
    return _state->pending.valid();
}

std::string TrackerAircraftExterior::diagnosticLabel() const
{
    const auto& state = *_state;
    if (!state.diagnostics)
        return {};

    std::string label = state.active
        ? std::string(state.asset.stem) + " " + state.asset.liveries[state.activeKey.livery] + " LOD " + std::to_string(state.activeKey.lod)
        : std::string(state.asset.stem);
    const int lod = state.forcedLod >= 0 ? state.forcedLod : state.automaticLod;
    label += state.forcedLod >= 0 ? "  FORCED" : "  AUTO";
    if (lod >= 0 && (!state.active || state.activeKey.livery != state.selection || state.activeKey.lod != lod))
    {
        const bool failed = state.cache[state.selection][lod].failed;
        label += std::string(failed ? "  UNAVAILABLE " : "  LOADING ") + state.asset.liveries[state.selection] +
            " LOD " + std::to_string(lod);
    }
    return label;
}

double TrackerAircraftExterior::projectionDiameter() const
{
    return _state->asset.diameter;
}

void TrackerAircraftExterior::renderLights(Renderer& renderer, OpenGLShaderProgram& shader,
    const AircraftExteriorPose& pose, int width, int height, float daylight,
    double heightAboveGround, const Vector3D& groundUp) const
{
    if (!_state->active)
        return;

    // Canonical anchors from bounds of Tracker's LOD 0 STROBE meshes.
    const bool large = _state->type == AircraftType::A380;
    const Vector3F left = large ? Vector3F(-40.004f, 8.431f, 8.398f) : Vector3F(-16.715f, 3.855f, 2.991f);
    const Vector3F right = large ? Vector3F(40.028f, 8.568f, 8.398f) : Vector3F(16.719f, 3.855f, 2.991f);
    const Vector3F beacon = large ? Vector3F(0.004f, 11.053f, -17.002f) : Vector3F(0, 5.741f, -6.269f);
    const Vector3F red(1, 0.04f, 0.02f), green(0.08f, 1, 0.20f), white(1, 1, 1);
    const Vector3F warm(1, 0.96f, 0.86f);

    auto& pipeline = OpenGLPipeline::Get(renderer.camID);
    const auto mvp = pipeline.GetMVP();
    const auto eye = pipeline.GetModelView().Inverse() * Vector4D(0, 0, 0, 1);
    const Vector3D eyePosition(eye.x, eye.y, eye.z);
    const float distance = static_cast<float>(eyePosition.Magnitude());
    if (distance >= 40 * 1852.0f)
        return;

    std::vector<Vector4F> positions, colors;
    std::vector<float> uv;
    constexpr int corners[][2] = {{-1,-1}, {1,-1}, {1,1}, {-1,-1}, {1,1}, {-1,1}};
    const auto project = [&](const Vector3D& point) {
        return mvp * Vector4D(point.x, point.y, point.z, 1);
    };
    const auto addGlow = [&](const Vector3F& position, const Vector3F& tint, float strength,
                             float radius, bool core = false) {
        const auto center = project((position + _state->asset.alignment).toDouble());
        if (strength <= 0 || center.w <= 0 || std::abs(center.z) > center.w)
            return;
        radius *= core ? 1.0f : (daylight > 0.5f ? 0.8f : 1.5f);
        const double dx = 2 * radius * center.w / width, dy = 2 * radius * center.w / height;
        if (std::abs(center.x) > center.w + dx || std::abs(center.y) > center.w + dy)
            return;
        for (const auto& corner : corners)
        {
            positions.emplace_back(center.x + dx * corner[0], center.y + dy * corner[1], center.z, center.w);
            colors.emplace_back(tint.x, tint.y, tint.z, strength);
            uv.insert(uv.end(), {float(corner[0]), float(corner[1]) - (core ? 3.0f : 0.0f)});
        }
    };

    const float night = 1.0f - daylight;
    const float visibility = std::clamp(1.0f - distance / (40 * 1852.0f), 0.0f, 1.0f);
    addGlow(left + Vector3F(-0.22f, 0, 0), red, visibility * (0.45f + 0.35f * night), 2.4f, true);
    addGlow(right + Vector3F(0.22f, 0, 0), green, visibility * (0.45f + 0.35f * night), 2.4f, true);
    addGlow(large ? Vector3F(0, 9.4f, 35.9f) : Vector3F(0, 4.6f, 18.9f), white,
            visibility * (0.4f + 0.32f * night), 2.2f, true);

    const float period = large ? 1.62f : 1.45f;
    const float phase = static_cast<float>(std::fmod(pose.time + (large ? 0.23 : 0.0), period));
    const float wingPhase = std::fmod(phase + 0.5f, period); // Tracker STROBEWO offset.
    const auto pulse = [](float age) { return age >= 0 && age < 0.15f ? 1 - age / 0.15f : 0.0f; };
    const float flash = std::max(pulse(wingPhase), pulse(wingPhase - 0.22f));
    const float ground = heightAboveGround >= 0 && heightAboveGround < 0.35 ? 0.55f : 1.0f;
    const float radius = std::clamp(16.0f - distance / 2500.0f, 7.0f, 16.0f) *
        (distance >= 20 * 1852.0f ? 0.5f : 1.0f);
    addGlow(left, white, flash * ground * visibility, radius);
    addGlow(right, white, flash * ground * visibility, radius);
    const float redFlash = pulse(phase - 0.65f) * ground * visibility;
    addGlow(beacon, red, redFlash, radius * 0.75f);
    if (!large)
        addGlow(Vector3F(0.08f, 1.55f, -1.356f), red, redFlash, radius * 0.75f);

    const float fadeStart = (daylight > 0.5f ? 2.0f : 3.0f) * 1852;
    const float fadeEnd = (daylight > 0.5f ? 5.0f : 7.0f) * 1852;
    const float landing = pose.gear >= 0.98 ? smoothUnit((fadeEnd - distance) / (fadeEnd - fadeStart)) : 0;
    const Vector3D beam(0, -0.16 / 1.5, -1);
    const Vector3F mount = large ? Vector3F(5.20f, 4.20f, -17.85f) : Vector3F(2.45f, 2.98f, -4.40f);
    const float lampForward = std::clamp(static_cast<float>(_state->asset.diameter * 0.02), 0.4f, 1.2f);
    if (landing > 0)
    {
        for (float side : {-1.0f, 1.0f})
        {
            const Vector3F lamp(side * mount.x, mount.y, mount.z - lampForward);
            const auto origin = (lamp + _state->asset.alignment).toDouble();
            const auto toEye = eyePosition - origin;
            const float facing = std::clamp(float(-toEye.z / std::max(toEye.Magnitude(), 0.001) / 0.55), 0.0f, 1.0f);
            addGlow(lamp + Vector3F(0, 0, -0.25f), white, landing * facing, 2.1f, true);
            addGlow(lamp, warm, 0.55f * landing * facing, 6.0f);

            const double drop = -(beam * groundUp);
            const double sourceHeight = heightAboveGround + origin * groundUp;
            if (heightAboveGround < 0 || drop < 0.015 || sourceHeight <= 0)
                continue;
            const double range = sourceHeight / drop;
            if (range >= 1600)
                continue;
            const auto center = origin + beam * range + groundUp * 0.18;
            const auto along = (beam + groundUp * drop).Unit();
            const auto across = (along ^ groundUp).Unit();
            const double spread = std::clamp(range * 0.12, 5.0, 65.0);
            const double reach = std::clamp(range * 0.45, 12.0, 250.0);
            const float strength = 0.52f * landing * smoothUnit(1 - range / 1600) * (0.6f + 0.4f * night);
            for (const auto& corner : corners)
            {
                const auto clip = project(center + across * (spread * corner[0]) + along * (reach * corner[1]));
                positions.emplace_back(clip.x, clip.y, clip.z, clip.w);
                colors.emplace_back(warm.x, warm.y, warm.z, strength);
                uv.insert(uv.end(), {float(corner[0]), 5.0f + corner[1]});
            }
        }
    }

    if (positions.empty())
        return;
    renderer.useProgram(shader);
    renderer.bindVertex(Renderer::Vertex, 4, &positions.front().x);
    renderer.bindVertex(Renderer::Color, 4, &colors.front().x);
    renderer.bindVertex(Renderer::TexCoord, 2, uv.data());
    renderer.setUseIndex(false);
    renderer.setPrimitiveType(GL_TRIANGLES);
    renderer.setVertexCountOffset(static_cast<int>(positions.size()));
    renderer.Render();
    renderer.unBindBuffers();
}

void TrackerAircraftExterior::release()
{
    auto& state = *_state;
    state.active = nullptr;
    state.cache = {};
    state.textures.clear();
    state.pending = {};
}
