#pragma once

#include <jibbs/gps/GPSLocation.h>
#include <jibbs/vector/vector4.h>
#include <QOpenGLBuffer>
#include <array>
#include <cstdint>
#include <memory>
#include <vector>

class MipMapTerrainMeshModel;
class Renderer;

class RunwayLights
{
public:
    RunwayLights(const MipMapTerrainMeshModel& terrain, const GPSLocation& eastEnd,
                 float heading, float length, float westThresholdDisplacement,
                 double glideSlopeDegrees, double eastDatumMetres, double westDatumMetres);

    // Gibraltar-specific layout (separate from the Heathrow constructor).
    RunwayLights(const MipMapTerrainMeshModel& terrain, const GPSLocation& eastEnd);

    void render(Renderer& renderer, const GPSLocation& camera, std::int64_t elapsedMs,
                float daylight) const;
    void release();

private:
    enum class LampKind { Steady, Touchdown, ApproachCentreline, Strobe, Papi };
    enum class LampGate { Always, EastApproach, WestApproach, EastEnd, WestEnd };

    struct Vertex
    {
        Vector3F position;
        Vector4F colour;
        float u, v;
        float size, gate, kind, index;
    };

    void add(const Vector3F& position, const Vector3F& colour, float size, float intensity,
             LampGate gate = LampGate::Always, LampKind kind = LampKind::Steady, int index = -1);
    struct Approach
    {
        Vector3F threshold;
        Vector3F inward;
        GPSLocation papiThreshold;
        Vector3F papiInbound;
        float papiBeamOffset = 0;
        int strobeCount = 0;
    };

    GPSLocation _origin;
    double _glideSlopeDegrees;
    std::vector<Vertex> _vertices;
    mutable std::unique_ptr<QOpenGLBuffer> _buffer;
    Approach _east;
    Approach _west;
};
