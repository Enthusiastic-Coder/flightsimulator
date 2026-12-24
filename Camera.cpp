#include "stdafx.h"
#include "Camera.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include "FlightRecorder.h"
#include "TurnDirection.h"

namespace
{
// Visual tuning only. Angles are in degrees and position offsets in metres.
constexpr double bodySwayHz = 0.32;
constexpr double handMotionHz = 0.95;
constexpr double fineTremorHz = 3.0;
constexpr double trackingResponseSeconds = 0.55; // Approximately 90% step response.
constexpr double entrySeconds = 0.85;
constexpr int trackingTaps = 16;
constexpr double trackingHistorySeconds = 2.5 * trackingResponseSeconds;
constexpr double noisePeriod = 4294967296.0; // Size of the unsigned cell index space.
const Vector3D bodySwayDegrees(0.20, 0.25, 0.14);
const Vector3D handMotionDegrees(0.047, 0.062, 0.035);
const Vector3D fineTremorDegrees(0.005, 0.006, 0.003);
const Vector3D swayMetres(0.036, 0.024, 0.018);

double ease(double x)
{
    return x * x * x * (x * (x * 6 - 15) + 10);
}

double mix(double start, double end, double fraction)
{
    return start + (end - start) * fraction;
}

double noiseValue(std::uint32_t cell, std::uint32_t seed)
{
    std::uint32_t bits = cell + seed;
    bits = (bits ^ (bits >> 16)) * 0x7feb352du;
    bits = (bits ^ (bits >> 15)) * 0x846ca68bu;
    return (bits ^ (bits >> 16)) / 4294967295.0;
}

double smoothNoise(double seconds, double frequency, std::uint32_t seed)
{
    const double phase = seconds * frequency;
    const double whole = std::floor(phase);
    const auto cell = static_cast<std::uint32_t>(std::fmod(whole, noisePeriod));
    return 2 * mix(noiseValue(cell, seed), noiseValue(cell + 1, seed),
                   ease(phase - whole)) - 1;
}

double recentering(double seconds)
{
    constexpr double window = 7.5;
    const auto cell = static_cast<std::uint32_t>(std::fmod(std::floor(seconds / window), noisePeriod));
    const double start = 0.6 + 4.0 * noiseValue(cell, 0x6a31u);
    const double duration = 0.8 + 0.55 * noiseValue(cell, 0x45b7u);
    const double phase = (std::fmod(seconds, window) - start) / duration;
    return 0.42 * ease(std::clamp(1.0 - std::abs(2.0 * phase - 1.0), 0.0, 1.0));
}
}

Camera::Camera() : _remoteView(0)
{
}

void Camera::moveForwards(double units, double diffang )
{
    if( _remoteView == 0)
        return;

    Vector3D velocityBody(diffang / 90 * units, 0, fabs(diffang) > std::numeric_limits<double>::epsilon() ? 0 : -units);

    Vector3D dP = QVRotate(_remoteView->getPosition().makeQOrientation(_remoteView->getOrientation().toDouble()), velocityBody);
    Vector3D oldPosition = _remoteView->getPosition().position();
    _remoteView->setPosition( _remoteView->getPosition().position() + dP);

    if( _remoteView->getPosition().position().z <0 && oldPosition.z > 0)
        _remoteView->incrOrientation(0, 180, 0);
    else if (_remoteView->getPosition().position().z > 0 && oldPosition.z < 0)
        _remoteView->incrOrientation(0, -180, 0);

    fastForwardLocalView();
}

void Camera::moveUp(float fDist)
{
    if( _remoteView ==0)
        return;

    GPSLocation loc = _remoteView->getPosition();
    loc._height += fDist;
    _remoteView->setPosition(loc);
}

void Camera::incrOrientation(float x, float y, float z)
{
    if (!_remoteView)
        return;

    Vector3F orientation = _remoteView->getOrientation();

    // Prevent manual camera pitch from crossing the poles.
    if (x != 0.0f)
    {
        orientation.x = std::clamp(
            orientation.x + x, -85.0f, 85.0f);
    }

    // Normalize heading to 0–360 degrees.
    orientation.y = std::fmod(orientation.y + y, 360.0f);

    if (orientation.y < 0.0f)
        orientation.y += 360.0f;

    orientation.z += z;

    _remoteView->setOrientation(orientation);

    if (!_remoteView->getSmoothMode())
        fastForwardLocalView();
}

void Camera::incrZoom(float fZoom)
{
    if( _remoteView ==0)
        return;

    _remoteView->incrZoom( fZoom);

    if (_remoteView->getZoom() < 1.0)
        _remoteView->setZoom( 1.0);
}

void Camera::setZOrientation(float z)
{
    if( _remoteView ==0)
        return;

    _remoteView->setZOrientation(z);
}

void Camera::onUpdate(double dt, bool handheld)
{
    if( _remoteView == 0) //No remote destination so don't move local cameraview;
        return;

    if( !_remoteView->getSmoothMode())
    {
        fastForwardLocalView();
        return;
    }

    if (handheld)
    {
        // Tracking is evaluated from timestamped aircraft positions at render time.
        // Preserve the station's position and let zoom ease towards the new setting.
        const double zoom = _localView.getZoom();
        fastForwardLocalView();
        _localView.setZoom(mix(zoom, _remoteView->getZoom(), -std::expm1(-dt / 0.18)));
        _bInTraverse = false;
        return;
    }

    if (_remoteView->getFixedTrackingMode())
    {
        // A fixed tripod head pans and tilts towards the aircraft without rolling.
        const double elapsed = std::clamp(dt, 0.0, 0.1);
        const double blend = -std::expm1(-elapsed / 0.18);
        auto orientation = _localView.getOrientation();
        const auto target = _remoteView->getOrientation();
        const auto follow = [blend, elapsed](double error) {
            return std::clamp(error * blend, -100.0 * elapsed, 100.0 * elapsed);
        };
        // Hold the pan near zenith, where a small track change can flip the bearing.
        const double panWeight = std::clamp((89.0 - std::abs(target.x)) / 9.0, 0.0, 1.0);
        orientation.x += follow(target.x - orientation.x);
        orientation.y += follow(panWeight * TurnDirection::GetTurnDiff(orientation.y, target.y));
        orientation.z = 0;
        _localView.setOrientation(orientation);
        _localView.setPosition(_remoteView->getPosition());
        _localView.setZoom(_localView.getZoom() + blend * (_remoteView->getZoom() - _localView.getZoom()));
        _bInTraverse = false;
        return;
    }

    float dOr = 360.0f/4.0f;
    float distance = _localView.getPosition().distanceTo(_remoteView->getPosition());
    Vector3F localOrientation = localView()->getOrientation();

    Vector3F diffOrient;
    bool _bInTraverse = distance > 1.0F;

    if( _bInTraverse ) //Keep orientation in direction of travel
    {
        float bearing = _localView.getPosition().bearingTo( _remoteView->getPosition());
        diffOrient = Vector3F(0,bearing, 0) - localOrientation;
        diffOrient.y = TurnDirection::GetTurnDiff(localOrientation.y, bearing);
    }
    else
    {
        diffOrient = _remoteView->getOrientation() - localOrientation;
        diffOrient.y = TurnDirection::GetTurnDiff(localOrientation.y, _remoteView->getOrientation().y);
     }

    for( int i=0; i < 3; ++i)
    {
        float vX = *(&diffOrient.x +i);
        float orX = std::min( std::abs( vX)* 10*dt, dOr * dt);

        if( vX < 0)    orX = -orX;

        (&localOrientation.x)[i] += orX;
    }

    _localView.setOrientation(localOrientation);

    if( _bInTraverse )
    {
        float velocity = std::min(distance*dt, 1000*dt);

        QuarternionF qF = MathSupport<float>::MakeQOrientation(localOrientation);
        Vector3F person(0,0,-velocity);
        person= QVRotate( qF, person);

        GPSLocation gpsPerson = _localView.getPosition() + person;
        _localView.setPosition(gpsPerson);

        float verticalVelDiff = _remoteView->getPosition()._height - _localView.getPosition()._height;
        float verticalIncr = std::min( std::abs(verticalVelDiff)/2.0, 50 * dt);

        if( verticalVelDiff < 0)  verticalIncr = -verticalIncr;

        _localView.setPosition(_localView.getPosition() + Vector3F(0,verticalIncr,0));
    }
    else
        _localView.setPosition(_remoteView->getPosition());

    float zoomValue = _localView.getZoom();

    float diffZoom = 0;

    if( _bInTraverse )
        diffZoom = 1 - _localView.getZoom();
    else
        diffZoom = _remoteView->getZoom() - _localView.getZoom();

    float incrZoom = std::min( std::abs(diffZoom * dt), 2.0f * dt);
    if( diffZoom < 0)
        incrZoom = -incrZoom;

    zoomValue += incrZoom;
    _localView.setZoom(zoomValue);
}

void Camera::setRemoteViewPtr(CameraView *view)
{
    if (_remoteView != view)
        _handheldTargets.clear();
    if (!view)
    {
        _lastRenderedView.reset();
        _handheldEntryView.reset();
        _renderedHandheld = false;
    }
    _remoteView = view;
}

CameraView* Camera::localView()
{
    return &_localView;
}

void Camera::sampleHandheldTarget(double seconds, const Vector3D& position)
{
    if (!_handheldTargets.empty() && seconds <= _handheldTargets.back().seconds)
    {
        _handheldTargets.back().position = position;
        return;
    }
    _handheldTargets.push_back({seconds, position});
    while (_handheldTargets.size() > 2 && _handheldTargets[1].seconds < seconds - trackingHistorySeconds)
        _handheldTargets.pop_front();
}

std::optional<Vector3D> Camera::liveHandheldTargetAt(double seconds) const
{
    if (_handheldTargets.empty())
        return std::nullopt;
    const auto end = std::upper_bound(_handheldTargets.begin(), _handheldTargets.end(), seconds,
        [](double time, const HandheldTarget& target) { return time < target.seconds; });
    if (end == _handheldTargets.begin())
        return end->position;
    const auto start = std::prev(end);
    if (end == _handheldTargets.end())
        return start->position;
    const double fraction = (seconds - start->seconds) / (end->seconds - start->seconds);
    return start->position * (1.0 - fraction) + end->position * fraction;
}

CameraView Camera::handheldView(double seconds, const FlightRecorder* replay) const
{
    CameraView view = _localView;
    if (replay && _remoteView)
        view.setZoom(_remoteView->getZoom());
    const auto station = view.getPosition();
    const auto directionAt = [&](double time) {
        const auto position = replay ? replay->worldPositionAt(time) : liveHandheldTargetAt(time);
        if (!position)
            return Vector3D{};
        const auto offset = station.offSetTo(GPSLocation(*position)).toDouble();
        const auto distance = offset.Magnitude();
        return distance > 0.1 ? offset / distance : Vector3D{};
    };

    // Integrate the critically damped tracking kernel over fixed history bins.
    // Filtering unit sight lines also avoids taking the long way across north.
    const auto remainingResponse = [](double age) {
        const double t = age * 3.89 / trackingResponseSeconds;
        return (1.0 + t) * std::exp(-t);
    };
    static const auto weights = [remainingResponse] {
        std::array<double, trackingTaps> result{};
        constexpr double step = trackingHistorySeconds / trackingTaps;
        double remaining = 1.0;
        for (int i = 0; i < trackingTaps; ++i)
        {
            const double next = i == trackingTaps - 1 ? 0.0 : remainingResponse((i + 1) * step);
            result[i] = remaining - next;
            remaining = next;
        }
        return result;
    }();
    Vector3D aim{};
    for (int i = 0; i < trackingTaps; ++i)
    {
        const double age = (i + 0.5) * trackingHistorySeconds / trackingTaps;
        aim += directionAt(seconds - age) * weights[i];
    }
    const double correction = recentering(seconds);
    aim = aim * (1.0 - correction) + directionAt(seconds) * correction;
    const double horizontal = aim.MagnitudeXZ();
    if (aim.Magnitude() > 0.001)
    {
        const auto pitch = RadiansToDegrees(-std::atan2(aim.y, horizontal));
        const auto heading = horizontal > 0.001 ? RadiansToDegrees(std::atan2(aim.x, -aim.z))
                                                : (replay ? 0.0 : view.getOrientation().y);
        view.setOrientation(Vector3F(float(pitch), float(heading), 0));
    }

    const auto motion = [seconds](double body, double hand, double fine, std::uint32_t seed) {
        return body * smoothNoise(seconds, bodySwayHz, seed)
             + hand * smoothNoise(seconds, handMotionHz, seed + 0x57afu)
             + fine * smoothNoise(seconds, fineTremorHz, seed + 0xd917u);
    };
    // Projection already magnifies the view. Hold a little steadier on long lenses.
    const double scale = 1.0 / std::sqrt(std::max(view.getZoom(), 1.0));
    view.incrOrientation(float(scale * motion(bodySwayDegrees.x, handMotionDegrees.x, fineTremorDegrees.x, 0x4deu)),
                         float(scale * motion(bodySwayDegrees.y, handMotionDegrees.y, fineTremorDegrees.y, 0x851u)),
                         float(scale * motion(bodySwayDegrees.z, handMotionDegrees.z, fineTremorDegrees.z, 0xb57u)));
    view.setPosition(station + Vector3D(swayMetres.x * smoothNoise(seconds, bodySwayHz, 0x1a67u),
                                        swayMetres.y * smoothNoise(seconds, bodySwayHz, 0x61a8u),
                                        swayMetres.z * smoothNoise(seconds, bodySwayHz, 0xf2c1u)));
    return view;
}

CameraView Camera::renderView(bool handheld, double seconds, double presentationSeconds,
                              const FlightRecorder* replay, bool interactive)
{
    CameraView view = handheld ? handheldView(seconds, replay) : _localView;
    if (!interactive)
        return view;

    // A camera-mode change blends from exactly the previous on-screen pose.
    // This presentation transition is independent of recorded camera motion.
    if (handheld && !_renderedHandheld)
    {
        _handheldEntryView = _lastRenderedView;
        _handheldEntrySeconds = presentationSeconds;
    }
    const double progress = (presentationSeconds - _handheldEntrySeconds) / entrySeconds;
    if (!handheld || progress >= 1.0)
        _handheldEntryView.reset();
    if (_handheldEntryView)
    {
        const double blend = ease(std::clamp(progress, 0.0, 1.0));
        const auto from = _handheldEntryView->getOrientation();
        const auto to = view.getOrientation();
        const auto angle = [blend](double from, double to) {
            return float(from + blend * std::remainder(to - from, 360.0));
        };
        view.setOrientation(Vector3F(angle(from.x, to.x), angle(from.y, to.y), angle(from.z, to.z)));
        const auto origin = _handheldEntryView->getPosition();
        view.setPosition(origin + origin.offSetTo(view.getPosition()).toDouble() * blend);
        view.setZoom(mix(_handheldEntryView->getZoom(), view.getZoom(), blend));
    }
    _lastRenderedView = view;
    _renderedHandheld = handheld;
    return view;
}

CameraView *Camera::remoteView()
{
    return _remoteView;
}

void Camera::fastForwardLocalView()
{
    if( _remoteView != 0)
        _localView = *_remoteView;
}

bool Camera::inTraverseMode() const
{
    return _bInTraverse;
}

