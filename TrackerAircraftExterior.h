#pragma once

#include <memory>
#include <optional>
#include <string>
#include <array>
#include <jibbs/vector/vector3.h>

class Renderer;
class QOpenGLShaderProgram;
class JSONRigidBody;

struct AircraftSpotlight
{
    Vector3F position;
    Vector3F direction;
    float innerDegrees;
    float outerDegrees;
    float intensity;
    float rangeMetres;
    float falloffMetres;
};

struct AircraftExteriorPose
{
    struct BogieSurface
    {
        float clearanceMetres = 1;
        float levelAngleDegrees = 0;
    };

    double gear = 1;
    double time = 0;
    // Nose, left wing, right wing, left body, right body.
    std::array<float, 5> suspension{};
    std::array<float, 5> wheelAngle{};
    // A380 only, in the same order as suspension, excluding the nose gear.
    std::array<BogieSurface, 4> mainBogieSurfaces{};
    float steering = 0;
    float nozzleAngle = 0;
    float propellerAngle = 0;
    float aileronLeft = 0, aileronRight = 0;
    std::array<float,6> a380Ailerons{};
    float elevatorLeft = 0, elevatorRight = 0;
    float stabiliserLeft = 0, stabiliserRight = 0;
    float rudder = 0;
    float flapLeft = 0, flapRight = 0;
    float slatLeft = 0, slatRight = 0;
    std::array<float, 8> spoiler{};
};

class TrackerAircraftExterior
{
public:
    enum class Type { A320, A380, SR22, Harrier };
    explicit TrackerAircraftExterior(Type type = Type::A320);
    ~TrackerAircraftExterior();

    void cycleLivery();
    void cycleForcedLod();
    void prepare(double projectedPixels);
    bool render(Renderer& renderer, const AircraftExteriorPose& pose = {}, unsigned int shadowMaps = 0);
    void renderLights(Renderer& renderer, QOpenGLShaderProgram& shader, const AircraftExteriorPose& pose,
                      int width, int height, float daylight, double heightAboveGround,
                      const Vector3D& groundUp, bool landingLightsOn) const;
    std::optional<std::array<AircraftSpotlight, 2>> landingSpotlights() const;
    bool isLoading() const;
    bool hasModel() const;
    bool loading() const;
    void release();
    std::string diagnosticLabel(bool includeWhenHidden = false) const;
    double projectionDiameter() const;

private:
    struct State;
    std::unique_ptr<State> _state;
};
