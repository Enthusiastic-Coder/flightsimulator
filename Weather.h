#pragma once

#include "Interfaces.h"

#include <array>
#include <cstdint>
#include <cmath>
#include <jibbs/gps/GPSLocation.h>

namespace Atmosphere
{
constexpr double metresPerSecondPerKnot = 1852.0 / 3600.0;

enum class Source { Calm, Manual, Metar };

// Geographic vectors are east, up, south, in m/s. Positive vertical is an updraught.
struct WindLayer
{
    double altitudeMsl = 0;
    Vector3D velocity;
};

struct Gust
{
    Vector3D peak;
    double startSeconds = 0;
    double durationSeconds = 8;
    // Positive values delay the event downwind along its horizontal direction.
    double propagationMps = 0;
};

struct Settings
{
    Source source = Source::Calm;
    std::array<WindLayer, 4> layers{};
    unsigned layerCount = 0;
    Gust gust;
    // Long-run ensemble RMS per horizontal axis. Vertical RMS is 0.65 times this.
    double turbulenceRms = 0;
    double turbulenceScaleM = 160;
    std::uint32_t seed = 12345;
    bool metarGusts = true;
    // For a local engineering test, hold the mean vector parallel in world
    // space using the origin tangent basis instead of following Earth curvature.
    bool parallelMean = false;
};

struct Sample
{
    Vector3D mean, gust, turbulence; // Earth-centred world axes, in m/s.
    Source source = Source::Calm;
    bool valid = true;
    Vector3D total() const { return mean + gust + turbulence; }
};

struct SurfaceReport
{
    double speedKnots = 0;
    double fromDegrees = 0;
    double peakKnots = 0;
    bool valid = false;
    bool variable = false;
};

Vector3D fromMeteorological(double degreesTrue, double knots, double verticalMps = 0);
Vector3D toGeographic(const Vector3D& worldPosition, const Vector3D& worldVelocity);
double crabHeading(const GPSLocation& position,double desiredTrack,double horizontalTas,const Vector3D& worldWind);

// Value-owned, allocation-free and query-order independent. The physics world alone
// advances time. Queries with an explicit timestamp never mutate the field.
class Field
{
public:
    void configure(Settings settings, const GPSLocation& origin, double seconds);
    void setSurfaceReport(SurfaceReport report, double seconds);
    Sample sample(const Vector3D& worldPosition, double seconds) const;
    Vector3D meanWindWorld(const Vector3D& worldPosition, double seconds) const;
    bool active() const { return _active; }
    const Settings& settings() const { return _settings; }

private:
    struct Mode
    {
        Vector3D wave, sine, cosine;
        double phase = 0, frequency = 0;
    };
    Vector3D meanAt(double altitudeMsl, double seconds) const;
    double peakExcessAt(double seconds) const;

    Settings _settings;
    std::array<Mode, 12> _modes{};
    Vector3D _origin, _previousSurface, _surface;
    QuarternionD _originFrame;
    double _epoch = 0, _surfaceEpoch = 0, _previousExcess = 0, _surfaceExcess = 0;
    bool _active = false;
};
}

class Weather final : public IWeather
{
public:
    bool hasWind() const override { return _field.active(); }
    Vector3D windVelocityWorld(const Vector3D& worldPosition) const override
    {
        return _field.active() ? _field.sample(worldPosition, _seconds).total() : Vector3D{};
    }
    const Atmosphere::Field& field() const { return _field; }
    Atmosphere::Field& field() { return _field; }
    double seconds() const { return _seconds; }
    void advance(double dt) { if (std::isfinite(dt) && dt > 0) _seconds += dt; }

private:
    Atmosphere::Field _field;
    double _seconds = 0;
};
