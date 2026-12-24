#include "stdafx.h"
#include "FlightEffects.h"

#include "AirProperties.h"
#include "BA320RigidBody.h"
#include "BA380RigidBody.h"
#include "EnvironmentWeather.h"
#include "GibraltarLayout.h"
#include "HarrierRigidBody.h"
#include "OpenGLRenderer.h"
#include "ShaderFiles.h"
#include "WorldSystem.h"
#include <HeightData.h>
#include <QScopeGuard>
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace
{
constexpr double smokeLife = 3.8;
constexpr double rubberLife = 75.0;
constexpr double trailLife = 105.0;
constexpr double replayStep = 0.125;
constexpr double exhaustStep = 0.25;
constexpr double maximumReplayAge = trailLife + exhaustStep;

template<class T>
void pushBounded(std::deque<T>& queue, T item, std::size_t limit)
{
    if (queue.size() >= limit)
        queue.pop_front();
    queue.push_back(std::move(item));
}

Vector3D windVector(const WeatherConditions& weather, const GPSLocation& position)
{
    const double toward = DegreesToRadians(double(weather.windFrom) + 180.0);
    const double speed = weather.variableWind ? 0.0 : weather.windKnots * 0.514444;
    return QVRotate(position.makeQOrientation(), Vector3D(std::sin(toward), 0, -std::cos(toward)) * speed);
}

bool runwayContains(const WorldSystem& world, const GPSLocation& position)
{
    const auto& runways = world.runwayEndpoints();
    const double halfWidth = runways.size() == 1 ? GibraltarLayout::width / 2.0 : 25.0;
    for (const auto& runway : runways)
    {
        const auto path = runway.first.offSetTo(runway.second).toDouble();
        const auto offset = runway.first.offSetTo(position).toDouble();
        const double length = path.MagnitudeXZ();
        if (length <= 0)
            continue;
        const double along = (path.x * offset.x + path.z * offset.z) / length;
        const double cross = (path.x * offset.z - path.z * offset.x) / length;
        if (along > 1 && along < length - 1 && std::abs(cross) < halfWidth - 0.5)
            return true;
    }
    return false;
}
}

bool FlightEffects::initialise()
{
    _shader = loadShaderProgram("shaders/aircraftLightGlow.vert", "shaders/flightEffects.frag");
    _buffer.setUsagePattern(QOpenGLBuffer::StreamDraw);
    return _shader && _buffer.create();
}

void FlightEffects::release()
{
    clear();
    _buffer.destroy();
    _shader.reset();
}

void FlightEffects::clear()
{
    _live = {};
    resetReplay();
}

void FlightEffects::resetReplay()
{
    if (!_replayBody)
        return;
    _replay = {};
    _replayBody = nullptr;
    _replayTick = -1;
}

void FlightEffects::sampleWheels(History& history, WorldSystem& world, JSONRigidBody& body, double now,
                                const Vector3D& wind, const FlightEffectSettings& settings, bool replay)
{
    if (replay && !settings.smoke && !settings.rubber)
        return;
    if (auto* airbus = dynamic_cast<TrackerAirbusRigidBody*>(&body);
        airbus && !airbus->landingGearState().downLocked())
        return;

    for (const auto& entry : body.forceGeneratorMap())
    {
        auto* wheel = dynamic_cast<WheelSpringForceGenerator*>(entry.second);
        if (!wheel)
            continue;

        auto& spring = wheel->spring();
        auto telemetry = replay ? SpringModel::TyreContact{} : spring.takeTyreContact();
        const double radius = spring.getWheelRadius();
        if (!settings.smoke && !settings.rubber)
            continue;
        // These samples are collected at the physics contact patch, not around the visual tyre.
        const GPSLocation contact(body.toNonLocalTranslateFrame(
            spring.separatorPosition(wheel->getContactPoint())));
        HeightData surface;
        if (replay)
        {
            const WheelSample sample{spring.wheelAnglePosition(), now};
            const auto [it, first] = history.wheelSamples.try_emplace(&spring, sample);
            const auto previous = it->second;
            it->second = sample;
            if (first || sample.time <= previous.time)
                continue;
            // The saved phase is derived from a spring accumulator that wraps at 360 radians.
            const double wheelSpeed = std::remainder(DegreesToRadians(sample.angle - previous.angle), 360.0)
                * radius / (sample.time - previous.time);
            // Guard against airborne retracted wheels and discontinuities in older recordings.
            if (std::abs(wheelSpeed) > std::max(135.0, 3 * body.velocity().Magnitude() + 20))
                continue;
            if (!world.getHeightFromPosition(contact, surface) || std::abs(surface.Height()) > 0.22)
                continue;
            const auto heading = MathSupport<double>::MakeQHeading(spring.getSteeringAngle());
            const auto groundVelocity = QVRotate(~heading, body.getTotalBodyVelocity(wheel->getContactPoint()));
            telemetry = {std::abs(groundVelocity.z - wheelSpeed), std::abs(groundVelocity.z),
                         spring.staticCompressionLoad()};
        }
        else
        {
            if (telemetry.speed < 5 || telemetry.slip < 2.5 || telemetry.load <= 0 ||
                !world.getHeightFromPosition(contact, surface) || std::abs(surface.Height()) > 0.60)
                continue;
        }
        const double slip = telemetry.slip / std::max(5.0, telemetry.speed);
        const float strength = static_cast<float>(std::clamp((slip - 0.12) * 1.4, 0.0, 1.0) *
            std::clamp((telemetry.speed - 5.0) / 24.0, 0.0, 1.0) *
            std::clamp(std::sqrt(std::max(0.0, telemetry.load) / 25000.0), 0.0, 1.0));
        if (!(strength > 0.04f) || telemetry.slip < 2.5)
            continue;
        const auto [last, firstEmission] = history.lastWheelEmission.try_emplace(&spring, now);
        if (!firstEmission && now - last->second < 0.055)
            continue;
        last->second = now;

        const auto normal = QVRotate(contact.makeQOrientation() * surface.qNormal().toDouble(), Vector3D(0, 1, 0));
        // HeightData includes the collision bias. Restore it for visual placement.
        const auto point = contact.position() - normal * (surface.Height() + 0.15);
        if (settings.smoke)
            pushBounded(history.smoke, Smoke{point + normal * 0.24, wind, now, strength}, 480);
        if (settings.rubber && strength >= 0.12f && runwayContains(world, contact))
        {
            const auto velocity = body.velocity();
            const auto tangent = velocity - normal * (velocity * normal);
            if (tangent.Magnitude() < 1)
                continue;
            const auto direction = tangent.Unit();
            const auto footprint = direction ^ normal;
            const auto lifted = point + normal * 0.135; // runway mesh is raised by 0.10 m
            const auto length = std::clamp(telemetry.speed * (replay ? replayStep : 0.06), 0.35, 13.0);
            pushBounded(history.rubber, Rubber{lifted - direction * length, lifted,
                footprint * std::clamp(radius * 0.28, 0.045, 0.20), now, strength}, 1536);
        }
    }
}

void FlightEffects::sampleExhaust(History& history, JSONRigidBody& body, double now, const Vector3D& wind,
                                  const FlightEffectSettings& settings, bool replay)
{
    const double altitude = body.getGPSLocation()._height;
    if (!settings.contrails || altitude < 7300 || body.velocity().Magnitude() < 85)
        return;
    const double ambient = AirProperties::Temperature(altitude);
    const float moisture = settings.upperAirMoisture;
    const float cold = static_cast<float>(std::clamp((229.0 + 6.0 * moisture - ambient) / 9.0, 0.0, 1.0));
    if (cold <= 0)
        return;
    const double lifetime = 10.0 + (trailLife - 10.0) * moisture;
    const auto emitPoint = [&](std::size_t index, const Vector3D& exhaust, double n1, double thrust, double rating)
    {
        const float power = static_cast<float>(std::clamp(std::max((n1 - 40) / 55, thrust / rating), 0.0, 1.0));
        auto& trail = history.trails[index];
        if (power < 0.12f || (!trail.empty() && now - trail.back().time < exhaustStep - 1e-6))
            return;
        pushBounded(trail, Trail{body.toNonLocalTranslateFrame(exhaust), wind, now,
            cold * power, static_cast<float>(lifetime)}, 424);
    };

    if (const auto* a320 = dynamic_cast<const BAAirbus320JSONRigidBody*>(&body))
    {
        // Tracker View3D exhaust centres plus the existing simulator OBJ alignment.
        for (int i = 0; i < 2; ++i)
        {
            const auto state = a320->engineState(i == 0, replay);
            emitPoint(i, {i == 0 ? -5.70 : 5.70, 1.90, -1.42}, state.n1, state.thrustNewtons, 120100);
        }
    }
    else if (auto* a380 = dynamic_cast<BAAirbus380JSONRigidBody*>(&body))
    {
        const Vector3D exhausts[] = {{-25.97, 4.09, -0.54}, {-14.91, 2.61, -8.50},
                                      {14.91, 2.61, -8.50}, {25.97, 4.09, -0.54}};
        for (int i = 0; i < 4; ++i)
        {
            const auto state = a380->engineState(i, replay);
            const double n1 = replay && !state.recorded ? 20 + 0.76 * a380->getPowerOutput(i) : state.n1;
            emitPoint(i + 2, exhausts[i], n1, state.thrustNewtons, TurbofanDynamics::trent970.ratingNewtons);
        }
    }
    else if (auto* harrier = dynamic_cast<HarrierJSONRigidBody*>(&body);
             harrier && std::abs(harrier->nozzleDegrees(replay)) < 15)
    {
        const auto state = harrier->engineState(replay);
        const double n1 = replay && !state.recorded ? 30 + 0.70 * harrier->getPowerOutput(0) : state.n1;
        emitPoint(6, {-0.91, 1.75, 0.94}, n1, state.thrustNewtons, TurbofanDynamics::pegasus408.ratingNewtons);
        emitPoint(7, { 0.91, 1.75, 0.94}, n1, state.thrustNewtons, TurbofanDynamics::pegasus408.ratingNewtons);
    }
}

void FlightEffects::updateLive(WorldSystem& world, double dt, const WeatherConditions& weather,
                               const FlightEffectSettings& settings)
{
    if (!_shader || !_buffer.isCreated() || !(dt > 0))
        return;
    _live.time += dt;
    for (auto* body : world.replayVehicles())
    {
        if (!body->getShowState() || body->getState() == JSONRigidBody::STATE::PLAYBACK)
            continue;
        const auto wind = windVector(weather, body->getGPSLocation());
        sampleWheels(_live, world, *body, _live.time, wind, settings, false);
        sampleExhaust(_live, *body, _live.time, wind, settings, false);
    }
}

void FlightEffects::updateReplay(WorldSystem& world, JSONRigidBody& body, const WeatherConditions& weather,
                                 const FlightEffectSettings& settings, bool video)
{
    if (!_shader || !_buffer.isCreated())
        return;
    auto& recorder = body.getFlightRecorder();
    const double now = recorder.timeSoFar();
    const Vector3D wind(weather.windFrom, weather.variableWind ? 0.0 : weather.windKnots, 0);
    if (_replayBody != &body || now < _replay.time || !(_replayWind == wind) ||
        _replaySettings.smoke != settings.smoke || _replaySettings.rubber != settings.rubber ||
        _replaySettings.contrails != settings.contrails || _replaySettings.upperAirMoisture != settings.upperAirMoisture)
    {
        resetReplay();
        _replayBody = &body;
        _replayWind = wind;
        _replaySettings = settings;
    }
    _replay.time = now;
    const int last = static_cast<int>(std::floor(now / replayStep));
    const double window = settings.contrails ? maximumReplayAge
        : (settings.rubber ? rubberLife : smokeLife) + replayStep;
    const int first = std::max(_replayTick + 1, static_cast<int>(std::floor((now - window) / replayStep)));
    if (last < first || (!settings.smoke && !settings.rubber && !settings.contrails))
        return;

    // Sample existing channels on a fixed grid and restore the requested frame
    // before any rendering. This also works after a seek or export retry.
    const auto restore = qScopeGuard([&] { body.seekPlayback(now, video); });
    const double groundWindow = settings.rubber ? rubberLife : smokeLife;
    for (int tick = first; tick <= last; ++tick)
    {
        const double at = tick * replayStep;
        const bool ground = at >= now - groundWindow - replayStep && (settings.smoke || settings.rubber);
        const bool exhaust = settings.contrails && tick % 2 == 0;
        if (!(ground || exhaust) || !body.seekPlayback(at, true))
            continue;
        const auto air = windVector(weather, body.getGPSLocation());
        if (ground)
        {
            HeightData surface;
            if (world.getHeightFromPosition(body.getGPSLocation(), surface) && surface.Height() < 25)
                sampleWheels(_replay, world, body, at, air, settings, true);
            else
                _replay.wheelSamples.clear();
        }
        if (exhaust)
            sampleExhaust(_replay, body, at, air, settings, true);
    }
    _replayTick = last;
}

void FlightEffects::render(Renderer& renderer, const GPSLocation& camera, const Matrix4x4D& view,
                           const Matrix4x4D& projection, float daylight, float visibility,
                           const FlightEffectSettings& settings, bool replay)
{
    if (!_shader || !_buffer.isCreated())
        return;
    const auto& history = replay ? _replay : _live;
    const auto cameraPosition = camera.position();
    const auto tangent = ~camera.makeQOrientation();
    const auto viewProjection = projection * view;
    const auto inverse = view.Inverse();
    const auto inEarthFrame = [&](const Vector4D& axis) {
        return QVRotate(~tangent, Vector3D(axis.x, axis.y, axis.z).Unit());
    };
    const auto right = inEarthFrame(inverse * Vector4D(1, 0, 0, 0));
    const auto up = inEarthFrame(inverse * Vector4D(0, 1, 0, 0));
    const auto clip = [&](const Vector3D& point) {
        const auto relative = QVRotate(tangent, point - cameraPosition);
        const auto projected = viewProjection * Vector4D(relative.x, relative.y, relative.z, 1);
        return Vector4F(projected.x, projected.y, projected.z, projected.w);
    };
    const auto visible = [&](const Vector3D& point, double range) {
        return (point - cameraPosition).Magnitude() < range;
    };
    const auto transmission = [&](const Vector3D& point) {
        return static_cast<float>(std::exp(-(point - cameraPosition).Magnitude() / std::max(100.0f, visibility)));
    };
    const auto vertex = [&](const Vector3D& point, const Vector4F& tint, float u, float v) {
        return Vertex{clip(point), tint, u, v};
    };
    const auto quad = [&](Vertex a, Vertex b, Vertex c, Vertex d) {
        _vertices.insert(_vertices.end(), {a, b, c, a, c, d});
    };
    _vertices.clear();
    if (settings.rubber)
    {
        for (const auto& mark : history.rubber)
        {
            const double age = history.time - mark.time;
            if (age < 0 || age >= rubberLife || !visible(mark.end, 1300))
                continue;
            const float opacity = mark.intensity * transmission(mark.end) *
                static_cast<float>(0.26 * std::min(1.0, (rubberLife - age) / 18.0));
            const Vector4F tint(0.052f, 0.047f, 0.044f, opacity);
            quad(vertex(mark.start - mark.side, tint, -1, 3), vertex(mark.start + mark.side, tint, 1, 3),
                 vertex(mark.end + mark.side, tint, 1, 5), vertex(mark.end - mark.side, tint, -1, 5));
        }
    }
    if (settings.contrails)
    {
        const double maxRange = 42000;
        for (const auto& trail : history.trails)
        {
            // Tracker's soft-edged ribbon, with separate world-space samples per exhaust.
            for (std::size_t i = 1; i < trail.size(); ++i)
            {
                const auto& a = trail[i - 1];
                const auto& b = trail[i];
                const double ageA = history.time - a.time, ageB = history.time - b.time;
                if (ageA > a.lifetime || ageB < 0 || b.time - a.time > 0.60 ||
                    (b.origin - a.origin).Magnitude() > 210)
                    continue;
                const auto p = a.origin + a.wind * ageA;
                const auto q = b.origin + b.wind * ageB;
                if ((!visible(p, maxRange) && !visible(q, maxRange)) || clip(p).w <= 1 || clip(q).w <= 1)
                    continue;
                const auto widthAxis = (q - p) ^ (cameraPosition - (p + q) * 0.5);
                if (widthAxis.Magnitude() < 0.001)
                    continue;
                const auto edge = widthAxis.Unit();
                const auto colour = [&](const Trail& item, double age, const Vector3D& point) {
                    const float alpha = item.intensity * transmission(point) * static_cast<float>(
                        (0.18 + 0.52 * daylight) * std::clamp(1 - age / item.lifetime, 0.0, 1.0));
                    return Vector4F(0.66f + 0.29f * daylight, 0.73f + 0.24f * daylight,
                                    0.85f + 0.15f * daylight, alpha);
                };
                const auto wa = edge * (1.2 + 0.29 * ageA);
                const auto wb = edge * (1.2 + 0.29 * ageB);
                const auto ca = colour(a, ageA, p);
                const auto cb = colour(b, ageB, q);
                quad(vertex(p - wa, ca, -1, -4), vertex(p + wa, ca, 1, -4),
                     vertex(q + wb, cb, 1, -4), vertex(q - wb, cb, -1, -4));
            }
        }
    }
    if (settings.smoke)
    {
        for (const auto& puff : history.smoke)
        {
            const double age = history.time - puff.time;
            if (age < 0 || age >= smokeLife)
                continue;
            const auto rise = puff.origin.Unit() * (0.68 * age);
            const auto center = puff.origin + puff.wind * age + rise;
            if (!visible(center, 2200) || clip(center).w <= 0.15)
                continue;
            const double radius = 0.48 + (0.8 + puff.intensity) * age;
            const auto x = right * radius, y = up * (radius * 0.64);
            const float opacity = puff.intensity * transmission(center) * static_cast<float>(
                (0.26 + 0.40 * daylight) * std::pow(1 - age / smokeLife, 2));
            const auto tint = Vector4F(0.46f + 0.40f * daylight, 0.48f + 0.39f * daylight,
                                       0.54f + 0.35f * daylight, opacity);
            quad(vertex(center - x - y, tint, -1, -1), vertex(center + x - y, tint, 1, -1),
                 vertex(center + x + y, tint, 1, 1), vertex(center - x + y, tint, -1, 1));
        }
    }
    if (_vertices.empty() || !_buffer.bind())
        return;
    _buffer.allocate(_vertices.data(), static_cast<int>(_vertices.size() * sizeof(Vertex)));
    if (glGetError() != GL_NO_ERROR)
    {
        _buffer.release();
        return;
    }
    renderer.useProgram(*_shader);
    const auto bind = [&](const char* name, int count, std::size_t offset) {
        const auto attribute = _shader->attributeLocation(name);
        glFunctions().glEnableVertexAttribArray(attribute);
        glFunctions().glVertexAttribPointer(attribute, count, GL_FLOAT, GL_FALSE,
                                           sizeof(Vertex), reinterpret_cast<const void*>(offset));
        return attribute;
    };
    const auto position = bind("vertexIn", 4, offsetof(Vertex, clip));
    const auto colour = bind("colorIn", 4, offsetof(Vertex, colour));
    const auto uv = bind("textureIn", 2, offsetof(Vertex, u));
    const bool culling = glIsEnabled(GL_CULL_FACE);
    glDisable(GL_CULL_FACE);
    glFunctions().glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<int>(_vertices.size()));
    renderer.countDraw(GL_TRIANGLES, static_cast<unsigned int>(_vertices.size()));
    if (culling)
        glEnable(GL_CULL_FACE);
    glFunctions().glDisableVertexAttribArray(position);
    glFunctions().glDisableVertexAttribArray(colour);
    glFunctions().glDisableVertexAttribArray(uv);
    _buffer.release();
}
