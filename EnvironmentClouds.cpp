#include "stdafx.h"
#include "EnvironmentClouds.h"
#include "ShaderFiles.h"
#include "OpenGLPipeline.h"
#include "OpenGLRenderer.h"

#include <algorithm>
#include <limits>
#include <cmath>
#include <cstdint>
#include <QtLogging>

namespace
{
constexpr int cellsPerDegree = 24;
constexpr int longitudeCells = 360 * cellsPerDegree;
constexpr int latitudeCells = 180 * cellsPerDegree;
constexpr int searchRadius = 8;
constexpr float maxRange = 36000;

float cloudRandom(std::uint32_t value)
{
    value ^= value >> 16;
    value *= 0x7feb352du;
    value ^= value >> 15;
    value *= 0x846ca68bu;
    value ^= value >> 16;
    return float(value >> 8) / 16777216.0f;
}
}

bool EnvironmentClouds::initialise()
{
    _shader = loadShaderProgram("shaders/aircraftLightGlow.vert", "shaders/weatherClouds.frag");
    if (!_shader)
        return false;
    _buffer.setUsagePattern(QOpenGLBuffer::DynamicDraw);
    return _buffer.create();
}

void EnvironmentClouds::release()
{
    _buffer.destroy();
    _shader.reset();
}

WeatherVisibility EnvironmentClouds::prepare(OpenGLPipeline& pipeline, const GPSLocation& camera,
                                             const GPSLocation& aircraft, const WeatherConditions& weather,
                                             const SkyConditions& sky, float opacity, double dt)
{
    _vertices.clear();
    const float elapsed = float(std::clamp(dt, 0.0, 0.5));
    const float toward = DegreesToRadians(weather.windFrom + 180.0f);
    const float speed = weather.variableWind ? 0 : weather.windKnots * 0.514444f;
    const Vector3F target(speed * std::sin(toward), 0, speed * std::cos(toward));
    // Tracker's 12-second wind response and geographically anchored drift.
    _wind += (target - _wind) * -std::expm1(-elapsed / 12);
    constexpr double metresPerDegree = 111195;
    const auto longitudeScale = std::max(0.1, std::cos(DegreesToRadians(aircraft._lat)));
    _latitudeOffset += _wind.z * elapsed / metresPerDegree;
    _longitudeOffset = std::remainder(_longitudeOffset + _wind.x * elapsed / (metresPerDegree * longitudeScale), 360);

    const auto mist = Vector3F(0.15f, 0.18f, 0.23f) + Vector3F(0.61f, 0.63f, 0.61f) * sky.daylight;
    const float surfaceFog = std::clamp((5000 - weather.visibilityMetres) / 4500, 0.0f, 1.0f);
    const float surfaceWeight = std::clamp(float((2500 - camera._height) / 2200), 0.0f, 1.0f);
    constexpr float seasonalHaze[] = {0.32f, 0.23f, 0.56f, 0.43f, 0.35f};
    WeatherVisibility visibility{weather.visibilityMetres / std::max(0.08f, surfaceWeight),
                                 surfaceFog * surfaceWeight, seasonalHaze[sky.season] * sky.daylight, mist};
    if (weather.layers.empty() || opacity <= 0)
        return visibility;

    const Vector3F tint(0.35f + 0.52f * sky.daylight + 0.10f * sky.twilight,
                        0.40f + 0.50f * sky.daylight + 0.01f * sky.twilight,
                        0.53f + 0.40f * sky.daylight - 0.08f * sky.twilight);

    Matrix4x4D geographicToCamera;
    geographicToCamera.LoadIdentity();
    geographicToCamera.ApplyViewMatrix(camera);
    const auto& rotation = pipeline.GetView().Top();
    const auto projection = pipeline.GetProjection().Top();
    const auto viewProjection = projection * rotation;
    const auto inverse = rotation.Inverse();
    const auto rightAxis = inverse * Vector4D(1, 0, 0, 0);
    const auto upAxis = inverse * Vector4D(0, 1, 0, 0);
    const Vector3F right = Vector3F(rightAxis.x, rightAxis.y, rightAxis.z).Unit();
    const Vector3F up = Vector3F(upAxis.x, upAxis.y, upAxis.z).Unit();
    const float aspect = 1.0f - 0.38f * std::abs(up.y);
    const auto offset = [&geographicToCamera](const GPSLocation& location) {
        Matrix4x4D point = geographicToCamera;
        point.ApplyModelMatrix(location);
        const auto local = point * Vector4D(0, 0, 0, 1);
        return Vector3F(local.x, local.y, local.z);
    };
    const auto clip = [&viewProjection](const Vector3F& point) {
        const auto p = viewProjection * Vector4D(point.x,point.y,point.z,1);
        return Vector4F(p.x,p.y,p.z,p.w);
    };

    const double cloudLat = camera._lat - _latitudeOffset;
    const double cloudLon = std::remainder(camera._lng - _longitudeOffset, 360.0);
    const int cameraX = int(std::floor((cloudLon + 180) * cellsPerDegree));
    const int cameraY = int(std::floor((std::clamp(cloudLat, -90.0, 90.0) + 90) * cellsPerDegree));
    struct Puff { Vector3F center; float size, distance, alpha, shape; };
    std::vector<Puff> puffs;
    puffs.reserve(240);
    float inside = 0;
    uint32_t layerSeed = 0;
    const auto append = [this](Vertex a, Vertex b, Vertex c, Vertex d) {
        _vertices.insert(_vertices.end(), {a,b,c,a,c,d});
    };

    // Tracker's geographic cell hashing, three-puff clusters and procedural deck.
    for (const auto& layer : weather.layers)
    {
        layerSeed += 0x9e3779b9u;
        const float deckCentre = layer.baseMetres + layer.thickness * 0.5f;
        const float deckWeight = std::clamp((layer.coverage - 0.75f) / 0.25f, 0.0f, 1.0f);
        const float vertical = float(camera._height - deckCentre);
        const float belowDeck = std::clamp((0.5f * layer.thickness + 180 - vertical)
                                           / (0.5f * layer.thickness + 180), 0.0f, 1.0f);
        visibility.overcast = std::max(visibility.overcast, deckWeight * opacity * belowDeck);
        const float deckAlpha = opacity * deckWeight * 0.94f
            * std::clamp(std::abs(vertical) / 400, 0.0f, 1.0f);
        if (deckAlpha > 0)
        {
            // Put the visible surface at the cloud base or top. The in-layer mist
            // replaces the sheet smoothly during crossings.
            const auto deck = offset({std::clamp(std::round(cloudLat * 4) / 4 + _latitudeOffset, -90.0, 90.0),
                                      std::remainder(std::round(cloudLon * 4) / 4 + _longitudeOffset, 360.0),
                                      deckCentre + std::clamp(vertical, -layer.thickness / 2, layer.thickness / 2)});
            const auto deckTint = tint * (vertical >= 0 ? 1.0f : 0.72f);
            const auto vertex = [&](float u, float v) -> Vertex {
                return {clip(deck + Vector3F(u * 55000, 0, v * 55000)),
                        {deckTint.x,deckTint.y,deckTint.z,deckAlpha}, u, 16 + v};
            };
            append(vertex(-1,-1),vertex(1,-1),vertex(1,1),vertex(-1,1));
        }
        const float deckInside = std::clamp(1 - std::abs(vertical) / (layer.thickness * 0.5f + 180), 0.0f, 1.0f);
        inside = std::max(inside, deckInside * deckWeight);

        for (int y = std::max(0, cameraY - searchRadius); y <= std::min(latitudeCells - 1, cameraY + searchRadius); ++y)
        {
            for (int dx = -searchRadius; dx <= searchRadius; ++dx)
            {
                const int x = (cameraX + dx + longitudeCells) % longitudeCells;
                const auto seed = std::uint32_t(y * longitudeCells + x) * 11u + layerSeed;
                if (cloudRandom(seed) >= layer.coverage)
                    continue;
                const double latitude = (y + 0.2 + 0.6 * cloudRandom(seed + 1)) / cellsPerDegree - 90 + _latitudeOffset;
                if (std::abs(latitude) > 90)
                    continue;
                const double longitude = (x + 0.2 + 0.6 * cloudRandom(seed + 2)) / cellsPerDegree - 180 + _longitudeOffset;
                const auto base = offset({latitude, std::remainder(longitude,360.0),
                                          layer.baseMetres + layer.thickness * cloudRandom(seed + 3)});
                const float radius = 530.0f + 770.0f * cloudRandom(seed + 4);
                for (int part = 0; part < 3; ++part)
                {
                    const auto center = base + Vector3F((part - 1) * radius * 0.70f,
                        (cloudRandom(seed + 5 + part) - 0.5f) * radius * 0.45f,
                        (cloudRandom(seed + 8 + part) - 0.5f) * radius);
                    const float size = radius * (part == 1 ? 1.0f : 0.76f);
                    const auto distance = center.Magnitude();
                    if (distance < size)
                        inside = std::max(inside, 1 - distance / size);
                    if (distance <= size || distance >= maxRange)
                        continue;
                    const auto projected = clip(center);
                    if (projected.w <= 0 || std::abs(projected.z) > projected.w
                        || std::abs(projected.x) > projected.w + std::abs(projection.m11) * size
                        || std::abs(projected.y) > projected.w + std::abs(projection.m22) * size)
                        continue;
                    const float nearFade = std::clamp((distance - size) / size, 0.0f, 1.0f);
                    const float farFade = std::clamp((maxRange - distance) / 6000, 0.0f, 1.0f);
                    puffs.push_back({center,size,distance,0.36f * nearFade * farFade * opacity,
                                     std::floor(8 * cloudRandom(seed + 12 + part))});
                }
            }
        }
    }
    const float cloudFog = std::clamp(inside * opacity, 0.0f, 1.0f);
    std::sort(puffs.begin(), puffs.end(), [](const Puff& a, const Puff& b) { return a.distance > b.distance; });
    for (auto it = puffs.begin() + std::max<std::ptrdiff_t>(0, static_cast<std::ptrdiff_t>(puffs.size()) - 108); it != puffs.end(); ++it)
    {
        const auto& puff = *it;
        const float transmission = std::exp(-3 * puff.distance / visibility.rangeMetres);
        const Vector3F colour = mist + (tint - mist) * transmission;
        const auto vertex = [&](float u, float v) -> Vertex {
            return {clip(puff.center + puff.size * (right * u + up * (v * aspect))),
                    {colour.x,colour.y,colour.z,puff.alpha * (1.0f - 0.85f * cloudFog)}, u + 4 * puff.shape, 12 + v};
        };
        append(vertex(-1,-1),vertex(1,-1),vertex(1,1),vertex(-1,1));
    }
    visibility.cloudMist = cloudFog;
    visibility.fog = std::max(visibility.fog, cloudFog);
    visibility.rangeMetres = std::min(visibility.rangeMetres, 100000 * std::exp(-6.0f * cloudFog));
    visibility.tint += (tint - visibility.tint) * cloudFog;
    return visibility;
}

void EnvironmentClouds::render(Renderer& renderer)
{
    if (_vertices.empty() || _vertices.size() > std::numeric_limits<int>::max() / sizeof(Vertex) ||
        !_buffer.bind())
        return;

    _buffer.allocate(_vertices.data(), static_cast<int>(_vertices.size() * sizeof(Vertex)));
    if (glGetError() != GL_NO_ERROR)
    {
        _buffer.release();
        return;
    }
    renderer.useProgram(*_shader);
    const auto bind = [&](const char* name, int count, size_t offset) {
        const auto attribute = _shader->attributeLocation(name);
        glFunctions().glEnableVertexAttribArray(attribute);
        glFunctions().glVertexAttribPointer(attribute, count, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<const void*>(offset));
        return attribute;
    };
    const auto position = bind("vertexIn", 4, offsetof(Vertex, clip));
    const auto colour = bind("colorIn", 4, offsetof(Vertex, colour));
    const auto uv = bind("textureIn", 2, offsetof(Vertex, u));
    glFunctions().glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
    glDrawArrays(GL_TRIANGLES, 0, int(_vertices.size()));
    renderer.countDraw(GL_TRIANGLES, static_cast<unsigned int>(_vertices.size()));
    glFunctions().glDisableVertexAttribArray(position);
    glFunctions().glDisableVertexAttribArray(colour);
    glFunctions().glDisableVertexAttribArray(uv);
    _buffer.release();
}
