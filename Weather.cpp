#include "stdafx.h"
#include "Weather.h"

#include <algorithm>
#include <cmath>
#include <random>

namespace Atmosphere
{
namespace
{
constexpr double pi = 3.14159265358979323846;
constexpr double metarBlendSeconds = 12;

double bounded(double v, double low, double high, double fallback = 0)
{
    return std::isfinite(v) ? std::clamp(v, low, high) : fallback;
}

Vector3D boundedWind(const Vector3D& v)
{
    return {bounded(v.x, -150, 150), bounded(v.y, -50, 50), bounded(v.z, -150, 150)};
}

double smooth(double fraction)
{
    const double t = std::clamp(fraction, 0., 1.);
    return t*t*(3.-2.*t);
}

struct Basis
{
    Vector3D east, up, south;
    Vector3D toWorld(const Vector3D& v) const { return east*v.x + up*v.y + south*v.z; }
};

Basis geographicBasis(const Vector3D& p)
{
    const auto up = p.Unit();
    const double horizontal = std::hypot(p.x, p.z);
    const Vector3D east = horizontal > 1.e-8 ? Vector3D(p.z/horizontal, 0, -p.x/horizontal)
                                            : Vector3D(1, 0, 0);
    return {east, up, east ^ up};
}
}

Vector3D fromMeteorological(double degreesTrue, double knots, double verticalMps)
{
    const double angle = bounded(degreesTrue, 0, 360) * pi/180.;
    const double speed = bounded(knots, 0, 250) * metresPerSecondPerKnot;
    return {-speed*std::sin(angle), bounded(verticalMps, -50, 50), speed*std::cos(angle)};
}

Vector3D toGeographic(const Vector3D& worldPosition, const Vector3D& worldVelocity)
{
    const auto b = geographicBasis(worldPosition);
    return {worldVelocity*b.east, worldVelocity*b.up, worldVelocity*b.south};
}

double crabHeading(const GPSLocation& position,double desiredTrack,double horizontalTas,const Vector3D& worldWind)
{
    if (worldWind*worldWind == 0 || !(horizontalTas > 0))
        return desiredTrack;
    const double track = desiredTrack*pi/180.;
    const auto wind = toGeographic(position.position(),worldWind);
    const double crosswind = wind.x*std::cos(track) + wind.z*std::sin(track);
    // Leave a reachable along-track component. Extremely strong winds can
    // make the selected ground track unattainable at the requested TAS.
    return desiredTrack - std::asin(std::clamp(crosswind/horizontalTas,-.95,.95))*180./pi;
}

void Field::configure(Settings settings, const GPSLocation& origin, double seconds)
{
    settings.layerCount = std::min<unsigned>(settings.layerCount, settings.layers.size());
    for (unsigned i=0; i<settings.layerCount; ++i)
    {
        auto& layer = settings.layers[i];
        layer.altitudeMsl = bounded(layer.altitudeMsl, -1000, 30000);
        layer.velocity = boundedWind(layer.velocity);
    }
    std::stable_sort(settings.layers.begin(), settings.layers.begin()+settings.layerCount,
        [](const auto& a, const auto& b) { return a.altitudeMsl < b.altitudeMsl; });
    const auto last = std::unique(settings.layers.begin(), settings.layers.begin()+settings.layerCount,
        [](const auto& a, const auto& b) { return a.altitudeMsl == b.altitudeMsl; });
    settings.layerCount = static_cast<unsigned>(last-settings.layers.begin());
    settings.gust.peak = boundedWind(settings.gust.peak);
    settings.gust.startSeconds = bounded(settings.gust.startSeconds, 0, 1.e7);
    settings.gust.durationSeconds = bounded(settings.gust.durationSeconds, 0.1, 3600, 8);
    settings.gust.propagationMps = bounded(settings.gust.propagationMps, 0, 200);
    settings.turbulenceRms = bounded(settings.turbulenceRms, 0, 15);
    settings.turbulenceScaleM = bounded(settings.turbulenceScaleM, 20, 3000, 160);
    _settings = settings;
    _origin = origin.position();
    _originFrame = origin.makeQOrientation();
    _epoch = _surfaceEpoch = seconds;
    _surface = _previousSurface = {};
    _surfaceExcess = _previousExcess = 0;
    const bool layersHaveWind = std::any_of(settings.layers.begin(),settings.layers.begin()+settings.layerCount,
        [](const auto& layer) { return layer.velocity*layer.velocity > 0; });
    _active = settings.source == Source::Metar || (settings.source == Source::Manual &&
        (layersHaveWind || settings.turbulenceRms > 0 || settings.gust.peak*settings.gust.peak > 0));
    if (!_active || settings.turbulenceRms == 0)
        return;

    std::mt19937 random(settings.seed);
    const auto uniform = [&] { return double(random()) / 4294967296.; };
    const auto phase = [&] { return 2*pi*uniform(); };
    const double amplitude = settings.turbulenceRms * std::sqrt(2. / _modes.size());
    for (std::size_t i=0; i<_modes.size(); ++i)
    {
        const double azimuth = 2*pi*(i+uniform())/_modes.size();
        const double elevation = .65*(2*uniform()-1);
        const double band = std::pow(4., (i+.5)/_modes.size()-.5);
        const double wavenumber = band/settings.turbulenceScaleM;
        auto& m = _modes[i];
        m.wave = Vector3D(std::cos(azimuth)*std::cos(elevation), std::sin(elevation),
                          std::sin(azimuth)*std::cos(elevation))*wavenumber;
        m.frequency = (uniform() < .5 ? -1. : 1.) * (8.+6.*uniform())*wavenumber;
        const double px=phase(), py=phase(), pz=phase();
        m.sine = amplitude*Vector3D(std::cos(px),.65*std::cos(py),std::cos(pz));
        m.cosine = amplitude*Vector3D(std::sin(px),.65*std::sin(py),std::sin(pz));
        m.phase = phase();
    }
}

void Field::setSurfaceReport(SurfaceReport r, double seconds)
{
    if (_settings.source != Source::Metar)
        return;
    const double speed = bounded(r.speedKnots, 0, 250);
    // VRB reports omit the mean heading. Use the configured first-layer
    // direction as a fixed representative direction, or calm if none exists.
    const auto fallback = _settings.layerCount ? _settings.layers[0].velocity : Vector3D{};
    const auto horizontal = Vector3D(fallback.x,0,fallback.z);
    const auto target = !r.valid ? Vector3D{} : r.variable
        ? horizontal.Unit() * (speed*metresPerSecondPerKnot)
        : fromMeteorological(r.fromDegrees, speed);
    const double excess = r.valid && target.MagnitudeXZ() > 0
        ? std::max(0.,bounded(r.peakKnots,0,250)-speed)*metresPerSecondPerKnot : 0.;
    if ((target-_surface).Magnitude() < 1.e-9 && std::abs(excess-_surfaceExcess) < 1.e-9)
        return;
    _previousSurface += (_surface-_previousSurface)*smooth((seconds-_surfaceEpoch)/metarBlendSeconds);
    _previousExcess = peakExcessAt(seconds);
    _surface = target;
    _surfaceExcess = excess;
    _surfaceEpoch = seconds;
}

Vector3D Field::meanAt(double altitude, double seconds) const
{
    const auto& layers = _settings.layers;
    const auto effective = [&](unsigned i) {
        if (i == 0 && _settings.source == Source::Metar)
            return _previousSurface + (_surface-_previousSurface)*smooth((seconds-_surfaceEpoch)/metarBlendSeconds);
        return layers[i].velocity;
    };
    for (unsigned i=1; i<_settings.layerCount; ++i)
        if (altitude < layers[i].altitudeMsl)
        {
            const auto lower = effective(i-1);
            const double fraction = (altitude-layers[i-1].altitudeMsl)/(layers[i].altitudeMsl-layers[i-1].altitudeMsl);
            return lower + (effective(i)-lower)*smooth(fraction);
        }
    return effective(_settings.layerCount > 0 ? _settings.layerCount-1 : 0);
}

double Field::peakExcessAt(double seconds) const
{
    return std::clamp(_previousExcess + (_surfaceExcess-_previousExcess)*
        smooth((seconds-_surfaceEpoch)/metarBlendSeconds), 0., 130.);
}

Vector3D Field::meanWindWorld(const Vector3D& position, double seconds) const
{
    const double radius = position.Magnitude();
    if (!_active || !std::isfinite(radius) || radius < 1 || !std::isfinite(seconds))
        return {};
    const auto mean=meanAt(radius-GPSLocation::EarthRadius(),seconds);
    return _settings.parallelMean ? QVRotate(_originFrame,mean) : geographicBasis(position).toWorld(mean);
}

Sample Field::sample(const Vector3D& position, double seconds) const
{
    Sample result;
    result.source = _settings.source;
    if (!_active)
        return result;
    const double radius = position.Magnitude();
    if (!std::isfinite(radius) || radius < 1 || !std::isfinite(seconds))
    {
        result.valid = false;
        return result;
    }

    const auto basis = geographicBasis(position);
    const double altitude = radius-GPSLocation::EarthRadius();
    const auto mean = meanAt(altitude, seconds);
    result.mean = _settings.parallelMean ? QVRotate(_originFrame,mean) : basis.toWorld(mean);
    Vector3D disturbance;
    const double t = seconds-_epoch;
    const auto& gust = _settings.gust;
    const bool hasEvent = gust.peak*gust.peak > 0;
    const bool turbulent = _settings.turbulenceRms > 0;
    const auto local = (turbulent || (hasEvent && gust.propagationMps > 0))
        ? QVRotate(~_originFrame, position-_origin) : Vector3D{};
    if (hasEvent)
    {
        const auto direction = Vector3D(gust.peak.x,0,gust.peak.z).Unit();
        const double delay = gust.propagationMps > 0 ? (local*direction)/gust.propagationMps : 0.;
        const double phase = (t-gust.startSeconds-delay)/gust.durationSeconds;
        if (phase > 0 && phase < 1)
            disturbance = gust.peak*(.5-.5*std::cos(2*pi*phase));
    }
    if (_settings.source == Source::Metar && _settings.metarGusts && peakExcessAt(seconds) > 0)
    {
        const auto surface = _previousSurface + (_surface-_previousSurface)*smooth((seconds-_surfaceEpoch)/metarBlendSeconds);
        const double height = _settings.layerCount ? _settings.layers[0].altitudeMsl : 0.;
        const double taper = 1.-smooth((altitude-height)/1500.);
        const double phase = 2*pi*t/31. + .4*std::sin(2*pi*t/83.);
        disturbance += surface.Unit() * (peakExcessAt(seconds)*taper*(.5-.5*std::cos(phase)));
    }
    result.gust = basis.toWorld(disturbance);
    if (turbulent)
    {
        Vector3D value;
        const auto advection = _settings.layerCount ? _settings.layers[0].velocity : Vector3D{};
        const auto point = local-advection*t;
        for (const auto& mode : _modes)
        {
            const double phase = mode.wave*point + mode.frequency*t + mode.phase;
            value += mode.sine*std::sin(phase) + mode.cosine*std::cos(phase);
        }
        result.turbulence = basis.toWorld(value);
    }
    return result;
}
}
