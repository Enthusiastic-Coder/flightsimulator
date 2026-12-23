#pragma once

#include <QOpenGLBuffer>
#include <QOpenGLShaderProgram>
#include <jibbs/gps/GPSLocation.h>
#include <jibbs/matrix/Matrix4x4.h>
#include <jibbs/vector/vector4.h>
#include <array>
#include <deque>
#include <map>
#include <memory>
#include <vector>

class JSONRigidBody;
class Renderer;
class SpringModel;
class WorldSystem;
struct WeatherConditions;

struct FlightEffectSettings
{
    bool smoke = true, rubber = true, contrails = true;
    // Visual persistence proxy. METAR does not describe humidity at cruise altitude.
    float upperAirMoisture = 0.55f;
};

class FlightEffects
{
public:
    bool initialise();
    void release();
    void clear();
    void resetReplay();
    void updateLive(WorldSystem& world, double dt, const WeatherConditions& weather,
                    const FlightEffectSettings& settings);
    void updateReplay(WorldSystem& world, JSONRigidBody& body, const WeatherConditions& weather,
                      const FlightEffectSettings& settings, bool video);
    void render(Renderer& renderer, const GPSLocation& camera, const Matrix4x4D& view,
                const Matrix4x4D& projection, float daylight, float visibility,
                const FlightEffectSettings& settings, bool replay);

private:
    struct Smoke { Vector3D origin, wind; double time; float intensity; };
    struct Rubber { Vector3D start, end, side; double time; float intensity; };
    struct Trail { Vector3D origin, wind; double time; float intensity, lifetime; };
    struct WheelSample { double angle, time; };
    struct History
    {
        std::deque<Smoke> smoke;
        std::deque<Rubber> rubber;
        // A320 (2), A380 (4), and two Pegasus hot nozzles.
        std::array<std::deque<Trail>, 8> trails;
        std::map<const SpringModel*, WheelSample> wheelSamples;
        std::map<const SpringModel*, double> lastWheelEmission;
        double time = 0;
    };
    struct Vertex { Vector4F clip, colour; float u, v; };

    void sampleWheels(History& history, WorldSystem& world, JSONRigidBody& body, double now,
                      const Vector3D& wind, const FlightEffectSettings& settings, bool replay);
    void sampleExhaust(History& history, JSONRigidBody& body, double now, const Vector3D& wind,
                       const FlightEffectSettings& settings, bool replay);

    History _live, _replay;
    const JSONRigidBody* _replayBody = nullptr;
    Vector3D _replayWind;
    FlightEffectSettings _replaySettings;
    int _replayTick = -1;
    std::vector<Vertex> _vertices;
    std::unique_ptr<QOpenGLShaderProgram> _shader;
    QOpenGLBuffer _buffer;
};
