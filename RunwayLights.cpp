#include "stdafx.h"
#include "RunwayLights.h"
#include "GibraltarLayout.h"
#include "MipMapTerrainMeshModel.h"
#include "OpenGLPipeline.h"
#include "OpenGLRenderer.h"
#include <QOpenGLShaderProgram>

#include <jibbs/gps/GPSModelTransform.h>
#include <algorithm>
#include <limits>
#include <cmath>
#include <cstddef>

namespace
{
constexpr float lampCorners[] = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};
const Vector3F white(0.97f, 0.98f, 1.0f);
const Vector3F green(0.22f, 1.0f, 0.37f);
const Vector3F endRed(1.0f, 0.12f, 0.08f);
const Vector3F approachRed(1.0f, 0.06f, 0.025f);
constexpr float nauticalMile = 1852.0f;
constexpr int strobeStepMs = 65;
constexpr int strobeCycleMs = 1900;
}

RunwayLights::RunwayLights(const MipMapTerrainMeshModel& terrain, const GPSLocation& eastEnd,
                           float heading, float length, float westThresholdDisplacement,
                           double glideSlopeDegrees, double eastDatumMetres, double westDatumMetres)
    : _origin(eastEnd), _glideSlopeDegrees(glideSlopeDegrees)
{
    const GPSModelTransform modelSpace(_origin);
    const auto rotation = MathSupport<float>::MakeQHeading(heading);
    const auto lamp = [&](float lateral, float along, float height)
    {
        const auto offset = QVRotate(rotation, Vector3F(lateral, 0, -along));
        const GPSLocation position = _origin + offset;
        return modelSpace.ToLocal(position + (terrain.surfaceElevation(position) + height));
    };

    for (float along = 15.0f; along < length; along += 60.0f)
    {
        add(lamp(-25.0f, along, 0.40f), white, 0.95f, 1.0f);
        add(lamp(25.0f, along, 0.40f), white, 0.95f, 1.0f);
    }
    for (float along = 15.0f; along < length; along += 15.0f)
        add(lamp(0, along, 0.23f), white, 0.62f, 0.80f);

    const auto addApproach = [&](Approach& approach, float threshold, float stopEnd, float direction,
                                 float ilsThreshold, double datumMetres)
    {
        const auto arrival = direction > 0 ? LampGate::EastApproach : LampGate::WestApproach;
        const auto departure = direction > 0 ? LampGate::EastEnd : LampGate::WestEnd;
        approach.threshold = lamp(0, threshold, 0.3f);
        approach.inward = QVRotate(rotation, Vector3F(0, 0, -direction));
        // Use the ILS reference datum for the visual beam and place the lamps beside its origin.
        approach.papiBeamOffset = static_cast<float>(datumMetres / std::tan(DegreesToRadians(glideSlopeDegrees)));
        const auto thresholdLocation = _origin + QVRotate(rotation, Vector3F(0, 0, -ilsThreshold));
        approach.papiThreshold = thresholdLocation + terrain.surfaceElevation(thresholdLocation);
        const auto farEnd = _origin + QVRotate(rotation, Vector3F(0, 0, direction > 0 ? -length : 0));
        const auto axis = approach.papiThreshold.offSetTo(farEnd);
        approach.papiInbound = Vector3F(axis.x, 0, axis.z).Unit();
        const float papiAlong = ilsThreshold + direction * approach.papiBeamOffset;
        for (int i = 0; i < 4; ++i)
        {
            // Outer unit first, so the two red lights on slope are nearest the runway.
            const float lateral = -direction * (61.0f - 7.0f * static_cast<float>(i));
            add(lamp(lateral, papiAlong, 0.55f), white, 0.94f, 1.0f, arrival, LampKind::Papi, i);
        }

        for (int i = 0; i < 18; ++i)
        {
            const float lateral = -25.0f + 50.0f * i / 17.0f;
            add(lamp(lateral, threshold, 0.30f), green, 0.85f, 1.0f, arrival);
            add(lamp(lateral, stopEnd, 0.30f), endRed, 0.85f, 1.0f, departure);
        }

        for (int distance = 30; distance <= 270; distance += 30)
        {
            const float along = threshold - direction * distance;
            for (float lateral : {8.0f, 10.0f, 12.0f})
            {
                add(lamp(-lateral, along, 0.55f), approachRed, 0.74f, 1.0f, arrival);
                add(lamp(lateral, along, 0.55f), approachRed, 0.74f, 1.0f, arrival);
            }
        }

        for (int distance = 60; distance <= 900; distance += 60)
        {
            const float along = threshold + direction * distance;
            for (float lateral : {9.0f, 11.0f, 13.0f})
            {
                add(lamp(-lateral, along, 0.23f), white, 0.62f, 0.75f, LampGate::Always, LampKind::Touchdown);
                add(lamp(lateral, along, 0.23f), white, 0.62f, 0.75f, LampGate::Always, LampKind::Touchdown);
            }
        }

        // Store the strobes in firing order, starting at the threshold.
        add(lamp(0, threshold, 0.36f), white, 1.65f, 1.0f, arrival, LampKind::Strobe, approach.strobeCount++);
        for (int distance = 30; distance <= 900; distance += 30)
        {
            const float along = threshold - direction * distance;
            const bool flashes = distance % 60 == 0 || distance == 30;
            // The dim lamp and the strobe share an approach station. Show one at a time.
            add(lamp(0, along, 0.85f), white, 0.62f, 0.16f, arrival, LampKind::ApproachCentreline,
                flashes ? approach.strobeCount : -1);
            if (flashes)
                add(lamp(0, along, 1.10f), white, 1.65f, 1.0f, arrival, LampKind::Strobe, approach.strobeCount++);
            if (distance % 150 == 0)
            {
                const int lampsPerSide = 3 + distance / 150;
                for (int index = 1; index <= lampsPerSide; ++index)
                {
                    const float lateral = 4.0f * index;
                    add(lamp(-lateral, along, 0.85f), white, 0.84f, 1.0f, arrival);
                    add(lamp(lateral, along, 0.85f), white, 0.84f, 1.0f, arrival);
                }
            }
        }
    };

    addApproach(_east, 23.0f, 1.0f, 1.0f, 0.0f, eastDatumMetres);
    const float westThreshold = length - westThresholdDisplacement;
    addApproach(_west, westThreshold, length - 1.0f, -1.0f, westThreshold, westDatumMetres);
}

RunwayLights::RunwayLights(const MipMapTerrainMeshModel& terrain, const GPSLocation& eastEnd)
    : _origin(eastEnd), _glideSlopeDegrees(GibraltarLayout::glideSlope)
{
    using namespace GibraltarLayout;
    const GPSModelTransform modelSpace(_origin);
    const auto rotation = MathSupport<float>::MakeQHeading(heading);
    const auto location = [&](float x, float s) {
        return _origin + QVRotate(rotation, Vector3F(x, 0, -s));
    };
    const auto lamp = [&](const Lamp& l) {
        const auto p = location(l.p.lateral, l.p.along);
        // SALS on raised fixtures over the sea, not on terrain bathymetry.
        const float base = l.overWater ? 3.3f : terrain.surfaceElevation(p);
        return modelSpace.ToLocal(p + (base + l.height));
    };
    const auto setup = [&](Approach& approach, float threshold, float dir) {
        const auto p = location(0, threshold);
        approach.papiThreshold = p + terrain.surfaceElevation(p);
        approach.threshold = modelSpace.ToLocal(approach.papiThreshold);
        approach.inward = QVRotate(rotation, Vector3F(0, 0, -dir));
        const auto farEnd = location(0, dir > 0 ? length : 0.f);
        const auto axis = approach.papiThreshold.offSetTo(farEnd);
        approach.papiInbound = Vector3F(axis.x, 0, axis.z).Unit();
        approach.papiBeamOffset = static_cast<float>(meht / std::tan(DegreesToRadians(glideSlope)));
    };
    setup(_east, eastThreshold, 1.f);
    setup(_west, westThreshold, -1.f);
    for (const auto& l : makeLamps()) {
        Vector3F colour = white;
        float size = .85f, intensity = 1.f;
        switch (l.colour) {
        case Colour::Green: colour = green; break;
        case Colour::Red: colour = endRed; break;
        case Colour::Blue: colour = Vector3F(.12f, .32f, 1.f); size = .52f; intensity = .7f; break;
        case Colour::White: break;
        }
        LampGate gate = LampGate::Always;
        switch (l.gate) {
        case Gate::EastApproach: gate = LampGate::EastApproach; break;
        case Gate::WestApproach: gate = LampGate::WestApproach; break;
        case Gate::EastEnd: gate = LampGate::EastEnd; break;
        case Gate::WestEnd: gate = LampGate::WestEnd; break;
        case Gate::Always: break;
        }
        add(lamp(l), colour, size, intensity, gate,
            l.kind == Kind::Papi ? LampKind::Papi : LampKind::Steady, l.index);
    }
}

void RunwayLights::add(const Vector3F& position, const Vector3F& colour, float size, float intensity,
                        LampGate gate, LampKind kind, int index)
{
    for (int vertex = 0; vertex < 6; ++vertex)
    {
        _vertices.push_back({position, {colour.x, colour.y, colour.z, intensity},
                             lampCorners[vertex * 2], lampCorners[vertex * 2 + 1],
                             size, static_cast<float>(gate), static_cast<float>(kind), static_cast<float>(index)});
    }
}

void RunwayLights::release()
{
    _buffer.reset();
}

void RunwayLights::render(Renderer& renderer, const GPSLocation& camera, std::int64_t elapsedMs,
                         float daylight) const
{
    const Vector3F cameraLocal = GPSModelTransform(_origin).ToLocal(camera);
    if (cameraLocal.Magnitude() > 13 * nauticalMile)
        return;

    if (!_buffer)
    {
        auto buffer = std::make_unique<QOpenGLBuffer>(QOpenGLBuffer::VertexBuffer);
        if (_vertices.size() > std::numeric_limits<int>::max() / sizeof(Vertex) ||
            !buffer->create() || !buffer->bind())
            return;

        buffer->setUsagePattern(QOpenGLBuffer::StaticDraw);
        buffer->allocate(_vertices.data(), static_cast<int>(_vertices.size() * sizeof(Vertex)));
        const bool uploaded = glGetError() == GL_NO_ERROR;
        buffer->release();
        if (!uploaded)
            return;
        _buffer = std::move(buffer);
    }
    if (!_buffer->bind())
        return;

    const auto visibleFromApproach = [&cameraLocal](const Approach& approach) {
        return (cameraLocal - approach.threshold) * approach.inward < 0.0f ? 1.0f : 0.0f;
    };
    const auto papiWhites = [&](const Approach& approach) -> float {
        const auto fromThreshold = approach.papiThreshold.offSetTo(camera);
        const double forward = approach.papiBeamOffset - (fromThreshold * approach.papiInbound);
        const double side = fromThreshold.x * approach.papiInbound.z - fromThreshold.z * approach.papiInbound.x;
        if (forward <= 0.0 || std::abs(side) > forward * std::tan(DegreesToRadians(10.0)))
            return -1.0f;

        constexpr std::array transitions{-0.5, -1.0 / 6.0, 1.0 / 6.0, 0.5};
        const double elevation = RadiansToDegrees(std::atan2(static_cast<double>(fromThreshold.y), forward));
        return static_cast<float>(std::count_if(transitions.begin(), transitions.end(), [&](double transition) {
            return elevation >= _glideSlopeDegrees + transition;
        }));
    };
    auto& pipeline = OpenGLPipeline::Get(renderer.camID);
    pipeline.GetModel().Push();
    pipeline.GetModel().TranslateLocation(_origin);
    auto& shader = renderer.progId();
    pipeline.bindMatrices(shader);
    shader.setUniformValue("cameraLocal", cameraLocal.x, cameraLocal.y, cameraLocal.z);
    shader.setUniformValue("daylight", std::clamp(daylight, 0.0f, 1.0f));
    shader.setUniformValue("approachVisible", visibleFromApproach(_east), visibleFromApproach(_west));
    shader.setUniformValue("papiWhites", papiWhites(_east), papiWhites(_west));

    const int phase = static_cast<int>(elapsedMs % strobeCycleMs);
    const int active = phase / strobeStepMs;
    const float remaining = 1.0f - (phase % strobeStepMs) / static_cast<float>(strobeStepMs);
    shader.setUniformValue("activeStrobe", active < _east.strobeCount ? static_cast<float>(active) : -2.0f,
                       active < _west.strobeCount ? static_cast<float>(active) : -2.0f);
    shader.setUniformValue("strobeIntensity", 0.28f + 0.72f * remaining * remaining);

    const auto bind = [&](const char* name, int count, std::size_t offset) {
        const auto location = shader.attributeLocation(name);
        glFunctions().glEnableVertexAttribArray(location);
        glFunctions().glVertexAttribPointer(location, count, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                              reinterpret_cast<const void*>(offset));
        return location;
    };
    const auto position = bind("vertexIn", 3, offsetof(Vertex, position));
    const auto colour = bind("colorIn", 4, offsetof(Vertex, colour));
    const auto corner = bind("textureIn", 2, offsetof(Vertex, u));
    const auto style = bind("lampSpec", 4, offsetof(Vertex, size));
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(_vertices.size()));
    renderer.countDraw(GL_TRIANGLES, static_cast<unsigned int>(_vertices.size()));
    glFunctions().glDisableVertexAttribArray(position);
    glFunctions().glDisableVertexAttribArray(colour);
    glFunctions().glDisableVertexAttribArray(corner);
    glFunctions().glDisableVertexAttribArray(style);
    _buffer->release();
    pipeline.GetModel().Pop();
}
